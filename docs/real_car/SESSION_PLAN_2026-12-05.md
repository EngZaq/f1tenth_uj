# Car session 5 Dec 2026: plan (mapping lap, AMCL, autonomous 0.7 m/s)

Prepared on the laptop the night before (no car, no Jetson, no 3 Dec bags here). Branch `moatasem/real-car-tests`;
the code for this plan is in the commits from `61cb08e` on (list at the end). Every default is unchanged: nothing
below is active unless the command line asks for it.

## For Moatasem

**What today is for, in order:**
1. **A map made by the car driving itself.** One autonomous lap of today's track, from a tape mark back to it, then
   the map is rebuilt offline with loop closing.
2. **AMCL following the car on that map** during another autonomous lap.
3. **Autonomous driving at 0.7 m/s.**

The track stays the same all day. Once the mapping lap is done, nothing near the track moves until the AMCL laps
are finished.

**What changed in the code (all off unless you switch it on):**
- The mux's low-visibility speed cap (0.30) can now be raised at launch, up to 0.70 and never above:
  `auto_low_visibility_max_speed_mps:=0.5` or `:=0.7`. Without it, everything is as on 3 Dec.
- New VESC file for 0.7 m/s, `vesc_t3_erpm6480.yaml`. It is identical to the 0.3 file apart from the speed limit.
  The 0.5 m/s file `vesc_t3_erpm4630.yaml` already existed and has the same wide servo clip (0.40-0.98).
- The driver's 60° side-wall limit is now a parameter, `side_wall_max_angle_deg` (default 60).
- **The supervisor will not arm AUTO above 0.30 m/s** until the floor brake test at that speed is recorded:
  3 L1 stops, each from brake command to standstill in 0.50 m or less.
- New offline tools:
  - `driver_replay_grid.py`: driver settings on the 3 Dec bags. The old `--replay` counted 0 scans on every AUTO
    run; that is fixed.
  - `teleop_onset.py` now measures the stop from brake command to rest. Before, it stopped counting when the VESC
    read "stopped", 5-8 cm too early.
  - `map_measure.py`: map against tape.
  - `amcl_compare.py`: AMCL against the live SLAM.

**How the speed goes up.** 0.3, then 0.5, then 0.7. Each step needs:
- a brake test at that speed on the floor (PS4 teleop), and
- a clean autonomous lap at the step before.

If the 0.7 brake test needs more than 0.50 m to stop, 0.7 is not used today. The mapping lap then runs at the
fastest speed that was clean.

**What I expect for stopping** (brake command to rest, floor):

| Speed | Measured | Expected |
|---|---|---|
| 0.3 m/s | 4-9 cm | |
| 0.5 m/s | 11-15 cm (20 Nov) | 14-16 cm |
| 0.7 m/s | never measured | 27-31 cm |

The 0.50 m limit at 0.7 would only fail if the brake is about half as strong as at 0.5. The swept path starts a
stop about 0.88 m before the bumper, so roughly 0.5 m would be left.

**What can stop the session:** the abort list (below). The main ones:
- any contact;
- a stop that should have happened and did not;
- a failed brake test.

**Your decisions needed today** are collected at the end ("Decisions for Moatasem").

## Numbers behind the plan

### Stopping distance at 0.5 and 0.7 m/s (A4)

Model: `d = v × t_react + v² / (2 a)`.

**Reaction time `t_react`** (an obstacle stop in AUTO), worst case 0.13 s:
- scan age: the front beams are 17.5 ms old when the scan arrives;
- the object can appear up to one scan later: 33 ms;
- mux tick: up to 50 ms, plus 1-4 ms guard;
- converter: up to 20 ms;
- serial: about 5 ms.

Measured: PS4 KILL → brake command 47-67 ms (3 Dec).

**Deceleration `a`:**
- 0.9 m/s²: measured, floor, 0.5 m/s (T4 20-21 Nov, tile and carpet, 11 stops: 0.83-1.13 m/s²);
- 0.8 m/s²: cautious;
- 0.44 m/s²: the worst value derived from the 3 Dec AUTO stops (median 0.84; it includes a latency guess).

The 5 A brake delivers only ~1-3.8 A at low ERPM. At 0.7 m/s the VESC's speed estimate is better locked, so the
deceleration should be no worse than at 0.5, but that has not been measured.

| v | reaction 0.13 s | braking at 0.9 / 0.8 / 0.44 m/s² | total (command → rest + reaction) | measured so far | left of the 0.88 m swept path (straight) |
|---|---|---|---|---|---|
| 0.3 m/s | 0.04 m | 0.05 / 0.06 / 0.10 m | 0.09 / 0.10 / 0.14 m | 3 Dec AUTO: 0.06-0.09 m from the stop latch; hall teleop: 4-5 cm from the brake command | 0.79 / 0.78 / 0.74 m |
| 0.5 m/s | 0.07 m | 0.14 / 0.16 / 0.28 m | 0.20 / 0.22 / 0.35 m | T4 20-21 Nov: 0.11-0.15 m (brake command → rest, LiDAR) | 0.68 / 0.66 / 0.53 m |
| 0.7 m/s | 0.09 m | 0.27 / 0.31 / 0.56 m | 0.36 / 0.40 / 0.65 m | none | 0.52 / 0.48 / 0.23 m |

- **Swept path.** The guard sweeps the body plus an 8 cm margin along 0.8 m of the arc. A measured return first
  enters it at about 0.97 m from the LiDAR, which is about 0.88 m ahead of the bumper (all 9 stops of 3 Dec were at
  0.967-0.990 m). That holds on a steady arc. If the steering turns toward something, or an object without a return
  is only seen late, there is less room.
- **Pass rule at 0.7 m/s (your rule):** the measured stop, brake command to rest, must be **≤ 0.50 m**. Otherwise
  0.7 is not used. 0.50 m means a deceleration of at least 0.49 m/s². With the reaction it stays ≤ 0.59 m, so at
  least 0.29 m of the 0.88 m is left.
- **Rule at 0.5 m/s** (to go on to 0.7): each stop **≤ 0.25 m**. At the same deceleration this projects to ≤ 0.49 m
  at 0.7 (`teleop_onset.py` prints the projection).
- **Enforced in code:** `auto_supervisor.py` refuses to arm above 0.30 m/s without 3 analysed L1 stops from that
  speed (−0.05) that are all ≤ 0.50 m. Stops from a slower speed, unmeasured stops and disarmed runs do not count.
- R1 release or KILL at 0.7: about 0.07 s × 0.7 + 0.27 ≈ 0.32 m.

### VESC firmware limits on record (A2)

The ROS yaml `current_min/max ±2 A` limits only direct current commands (`/commands/motor/current`). It does not
limit speed mode, and it is not changed (the teleop yaml has the same ±2 A and drove 1.0 m/s on the floor).

| Firmware setting | Value on record | Source | For 0.7 m/s / the brake |
|---|---|---|---|
| `l_max_erpm` / `l_min_erpm` | **not recorded** | — | Indirectly fine: the stand ran 1.5 m/s = 12 620 ERPM (T1, 16 Nov) and the floor 1.0 m/s. 0.7 m/s needs 5890 ERPM. |
| `l_current_max` (motor) | ~42.85 A | Zaid's VESC Tool screenshots, 5 Nov; **not read back since** | Far above cruise (+2.5 A at 0.5 m/s on the stand). |
| `l_abs_current_max` | ~64.28 A | same screenshots, 5 Nov | — |
| `l_in_current_max` / `l_in_current_min` (battery) | ~99 A / ~−60 A | same screenshots, 5 Nov, unverified | Not limiting at 5 A of braking. |
| `l_current_min` (motor brake limit) | **−15 A** | set by you 23 Nov (was −60 A) | Above the 5 A brake: not the limiter. |
| `s_pid_ramp_erpms_s` | 25 000 ERPM/s = 2.97 m/s² | read 23 Nov | Speed changes in speed mode ≤ 2.97 m/s²; the driver ramps at 0.5 m/s² anyway. |
| `foc_openloop_rpm` | 1400 ERPM = 0.166 m/s | read 23 Nov | Below this the speed reading is not observer-based: the "stopped" ~0.3 s early. |
| `timeout_msec` / `timeout_brake_current` | 250 ms / 5 A | set 22 Nov, verified on the stand 22 Nov (onset 0.29 s, −2.44 A) | Unchanged. |
| `l_battery_cut_end` | 9.6 V (start not read) | set 23 Nov | — |
| Delivered brake current at 5 A | 1-3.8 A (floor, 20 Nov and 2 Dec); 10 A requested gave no more (stand, 14 Nov) | measured | The shortfall is the current regulation at low ERPM, not a firmware cap. |

**Verdict.**
- The firmware allows 0.7 m/s: the ERPM and current limits are far away.
- Whether the brake is strong enough at 0.7 is not decided by any firmware number. Floor braking has only been
  measured at 0.5 m/s (~0.9 m/s²). Step 3 decides.

**Unknown or unverified:**
- `l_max_erpm`, `l_current_max`, `l_in_current_min`, `s_pid_allow_braking`, `l_battery_cut_start`;
- the XML exports were never made (`config/real_car/vesc_backup/README.md`: both MISSING).

**Proposed:** a 10-minute VESC Tool read-only check in step 0b. Change nothing.

### Driver lookahead at 0.5 / 0.7 m/s (A3)

Closed-loop check on synthetic ovals: lanes 1.1 / 1.7 / 2.5 m, bends with centreline radius 1.2-2.0 m, steering
0.15 to 0.35 s late, ±0.02-0.03 rad play, 1 cm range noise.

| `lookahead_m` | Result at 0.3, 0.5 and 0.7 m/s |
|---|---|
| 0.8 (default) | Max off-centre 0.03-0.06 m, no weave, at all three speeds. |
| 1.0 | Cuts the bends by 0.12-0.22 m. The wall fits only reach 1.4 m ahead, so a longer target extrapolates them. |
| 0.6 | Starts to weave at 0.7 m/s with 0.35 s delay (steering change sd ×3). |

**Recommendation: keep 0.8 at 0.5 and 0.7.** Have 1.0 ready only if the car weaves on the straights at 0.7: the
steering swings by more than ±0.05 rad back and forth with the car centred. Its cost is about 0.1 m more corner
cutting.

The driver self-test now drives laps at 0.5 and 0.7 m/s with the steering 0.15 s late (max off-centre 0.053-0.057 m).
The guard does not depend on speed, so 0.5 / 0.7 need no guard change.

---

## Rules for every step

- **Every Jetson terminal starts with**
  `cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh`.
  This line is repeated in each block below.
- Only **one launch** (terminal A) and **one supervisor or runner** (terminal B) at a time. `preflight.sh clean`
  before each launch.
- **joy_node** (terminal C, for teleop and AUTO, start it after the launch):
  `ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0`
- Spotter at the track, your hand on the battery disconnect. Nobody inside the track while the car is armed.
- PS4 only for the brake tests and emergencies. **Never PS4-drive to make the map.**
- Never record or `echo` `/drive` or `/commands/*`.
- Write everything into the notes file (step 1).

## 0. Branch to the Jetson, evidence to the laptop (≈ 30 min)

**Laptop** (USB: `<JETSON_IP>` = 192.168.55.1; Wi-Fi: ftenth-desktop.local):

```bash
cd ~/Data/f1tenth_uj && git status --short && git log --oneline -1
git push ftenth@<JETSON_IP>:f1tenth_uj moatasem/real-car-tests:laptop-prep
```

**Jetson** (terminal A):

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
git status --short                              # modified tracked files? stop and look before merging
git branch --show-current                       # moatasem/real-car-tests
git merge --ff-only laptop-prep                 # refuses if the Jetson has its own commits: then STOP, do not force;
                                                # git log --oneline laptop-prep..HEAD shows them
colcon build --packages-select f1tenth_bringup && source install/setup.bash     # the launch runs the INSTALLED mux
python3 src/f1tenth_bringup/scripts/physical_drive_mux.py --self-test | tail -3
python3 tools/real_car_tests/real_car_test.launch.py --self-test | tail -3
for t in reactive_driver driver_replay_grid auto_supervisor teleop_onset t1b_stop_converter amcl_compare map_measure; do
  python3 tools/real_car_tests/$t.py --self-test > /tmp/st_$t.txt 2>&1 && echo "PASS $t" || echo "FAIL $t (see /tmp/st_$t.txt)"
done
python3 tools/real_car_tests/run_test.py --self-test > /tmp/st_run_test.txt 2>&1 && echo "PASS run_test" || echo "FAIL run_test"
```

Any FAIL: stop and send me the file.

**Laptop: copy all Jetson evidence** (without `--delete`, so nothing on the laptop is removed). Then start the
3 Dec odometry / map comparison in the background. It takes 30 to 45 min.

```bash
rsync -av ftenth@<JETSON_IP>:f1tenth_hw_evidence/ ~/Data/real_car_evidence/
cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1; unset CYCLONEDDS_URI
nohup /usr/bin/python3 tools/real_car_tests/odom_map_compare.py \
  20261203_135737 20261203_140146 20261203_140334 20261203_143421 20261203_143812 20261203_143942 20261203_144421 \
  20261202_171417 \
  --root ~/Data/real_car_evidence/real_car_tests --out ~/Data/real_car_evidence/odom_map_compare_20261203 --jobs 3 \
  --group straight=20261203_135737,20261203_140146,20261203_140334 \
  --group bend=20261203_143421,20261203_143942,20261203_144421 \
  > ~/Data/real_car_evidence/odom_map_compare_20261203.log 2>&1 &
```

- It runs its own ekf_node / slam_toolbox. While it runs, the laptop's `hall_loop_map.py` / `ekf_map_rebuild.py`
  refuse to start (step 5).
- Check that it is done: `tail -3 ~/Data/real_car_evidence/odom_map_compare_20261203.log`.
- Read first: `summary.md` (gain 8414, the gyro / RF2O heading scale in the bend, lane widths, and 171417 RF2O vs C1).

**0b. VESC Tool read-only check (recommended, ≈ 10 min, BEFORE any launch: `vesc_driver` holds the port).**
1. Connect VESC Tool and read: `l_max_erpm`, `l_min_erpm`, `l_current_max`, `l_current_min`, `l_in_current_max`,
   `l_in_current_min`, `l_abs_current_max`, `s_pid_allow_braking`, `l_battery_cut_start` / `_end`, `timeout_msec`,
   `timeout_brake_current`.
2. File → save the motor and app configuration XML as `config/real_car/vesc_backup/after_20261205_mcconf.xml` /
   `after_20261205_appconf.xml`.
3. **Change nothing.** Write the values in the notes.
4. Stop here only if `l_max_erpm` < 6500 or `l_current_min` is not −15 A.

## 1. Measurements, into the notes file (≈ 30 min)

Jetson, terminal B (the notes file lives with today's evidence):

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
mkdir -p ~/f1tenth_hw_evidence/session_20261205 && nano ~/f1tenth_hw_evidence/session_20261205/notes.txt
```

**Car, once:**
- **LiDAR height:**
  - floor → the middle of the LakiBeam window, at the **front** and at the **back** of the unit (the difference
    is the tilt);
  - floor → the bottom of the unit.
  Today `z = 0.150 m` is an old estimate (LIDAR review 5.3).
- **LiDAR yaw box test** (LIDAR review 5.2). Car still, only the LiDAR running (no VESC):
  1. Put a flat board or box face (≥ 0.5 m wide) square to the car: **1.00 m** from the LiDAR, the same tape
     distance from both rear wheel hubs (to ±3 mm; that gives about ±0.8°).
  2. Run the audit and the fit below.

  ```bash
  # terminal A (nothing else running; preflight.sh clean first)
  cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
  tools/real_car_tests/preflight.sh clean && ros2 launch f1tenth_bringup sensors.launch.py
  # terminal B
  cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
  python3 tools/diagnostics/lakibeam_reliability_audit.py --seconds 10 --front-wall-m 1.0 \
    --out ~/f1tenth_hw_evidence/session_20261205/yaw_board.json
  python3 - <<'EOF'
  import json, math, numpy as np
  d = json.load(open('/home/ftenth/f1tenth_hw_evidence/session_20261205/yaw_board.json'))
  a = [(math.radians(v['angle_deg']), v['mean_measured_m']) for v in d['angle_data']
       if abs(v['angle_deg']) <= 10 and v['mean_measured_m']]
  x = np.array([r * math.cos(t) for t, r in a]); y = np.array([r * math.sin(t) for t, r in a])
  b, c = np.polyfit(y, x, 1)
  print('board %.3f m ahead; LiDAR yaw %+.2f deg (+ = the LiDAR 0 deg points LEFT of the car axis); %d bins'
        % (c, math.degrees(math.atan(b)), len(a)))
  EOF
  # Ctrl-C terminal A afterwards
  ```

  - Hint from the bags: −0.75°.
  - **|yaw| < 1°: no change.** A TF change would be your decision, and a separate commit.

**Today's track (fixed all day):**
- **Lane widths**, wall to wall:
  - at the start mark, every ~2 m along the straights, and at the narrowest point;
  - at the floor and at ~0.17 m height (the scan plane);
  - call the narrowest straight width **W**.
- **Bend geometry, each bend:**
  - the **widest distance from the lane centre to a wall** (usually the outer wall at the apex). The largest over
    all bends is **OUT**.
  - the **inner wall's corner angle** (90° corner, or a curve with radius …);
  - which way it turns.
- **Distance from the lane centre to the nearest hall wall / furniture outside the track**, the smallest anywhere:
  **HALL**.
- **2-3 tape distances for the map scale:**
  - (a) one straight track wall, corner to corner (a wall ≥ 3 m long);
  - (b) the lane width at a marked spot (= one of the widths above);
  - (c) optional: corner to corner across the track.
  - Mark the spots with floor tape.
- **The start mark:** floor tape across the lane at the rear axle (or the bumper) and a short line along the car's
  side for the heading. Every lap starts from here, same heading.
- What is at the far end of each straight, and its colour (dark / shiny = possible no-return).

## 2. Driver settings from the replays (Jetson, ≈ 45 min; car stack DOWN)

`driver_replay_grid.py` reads each 3 Dec bag once and replays every parameter case. Per case and run it prints:

| Column | Meaning |
|---|---|
| `lost` | Scans where the driver would latch WALLS_LOST (or NO_GAP in gap mode) |
| `dead` | DEAD_END scans |
| `far` | Scans with a wall fitted farther than `--far-wall-m` (hall wall, person, chair taken as a lane wall) |
| `both` | Share of scans with both walls |
| `tgt95` | 95th percentile of the centring target |
| `mae` | Mean difference from the recorded AUTO steering (the `default` case should be ~0) |

All of it is over the recorded AUTO_ACTIVE scans, every 2nd scan (as in AUTO_DAY).

**What the 3 Dec bags can and cannot tell.** They are the 3 Dec lanes, not today's: the straight lane walls were
about 0.85 m each side, the bend's outer wall 2.3 m from the car. So they check that a parameter set does not
**break** on known geometry: no new WALLS_LOST, no hall wall taken as a lane wall. Today's geometry comes from 2b.

Set the measured values first (terminal B):

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
W=1.70; OUT=1.60; HALL=3.00            # <- today's measurements (m)
WD=$(python3 -c "print(round($W/2, 2))")                         # wall_distance_m = half the lane width
LW1=$(python3 -c "print(round(max(1.1, $OUT+0.2), 2))")          # lane_width_m candidates: widest wall + 0.2 ...
LW3=$(python3 -c "print(round(max(1.1, $HALL-0.3), 2))")         # ... up to the hall-wall distance - 0.3
LW2=$(python3 -c "print(round(($LW1+$LW3)/2, 2))")
echo "W=$W WD=$WD LW1=$LW1 LW2=$LW2 LW3=$LW3"                    # LW1 must be <= LW3; else tell me
CASES="--case default \
 --case wd wall_distance_m=$WD \
 --case lw1_60 lane_width_m=$LW1 wall_distance_m=$WD \
 --case lw1_70 lane_width_m=$LW1 wall_distance_m=$WD side_wall_max_angle_deg=70 \
 --case lw1_75 lane_width_m=$LW1 wall_distance_m=$WD side_wall_max_angle_deg=75 \
 --case lw2_70 lane_width_m=$LW2 wall_distance_m=$WD side_wall_max_angle_deg=70 \
 --case lw2_75 lane_width_m=$LW2 wall_distance_m=$WD side_wall_max_angle_deg=75 \
 --case lw3_75 lane_width_m=$LW3 wall_distance_m=$WD side_wall_max_angle_deg=75 \
 --case gap mode=gap"
G=~/f1tenth_hw_evidence/session_20261205/grid
# straight lane runs (walls ~0.85 m each side on 3 Dec: a fitted wall beyond 1.3 m is suspect)
python3 tools/real_car_tests/driver_replay_grid.py 20261203_135737 20261203_140146 20261203_140334 \
  --far-wall-m 1.3 --jobs 3 --out $G/straight $CASES
# bend runs (outer wall up to 2.3 m from the car on 3 Dec: beyond 2.6 m is suspect)
python3 tools/real_car_tests/driver_replay_grid.py 20261203_143421 20261203_143942 20261203_144421 \
  --far-wall-m 2.6 --jobs 3 --out $G/bend $CASES
```

- A case with `wall_distance_m` > `lane_width_m` is refused before any bag is read. Then drop that case.
- Expect from AUTO_DAY:
  - `default`: 117 / 2199 lost scans on 144421;
  - `lane 2.5 + 75°`: 3.
  - So a full 0 on 144421 may be out of reach.

**2b. Today's track (recommended, ≈ 10 min).**
1. One slow PS4 teleop lap of today's track at 0.3 m/s, starting and ending on the mark. It is a test recording,
   not the map. Commands as step 3 with `max_speed_mps:=0.3` and `--speed 0.3`; drive the lane centre.
2. Then (terminal B, launch stopped):

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
R=$(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_teleop_ps4_* | head -1)
python3 tools/real_car_tests/driver_replay_grid.py $R --far-wall-m $(python3 -c "print($OUT+0.3)") --jobs 3 \
  --out $G/today $CASES                         # same shell as above (W / OUT / HALL / CASES set)
```

**Pick:**
1. Take the **first case in the list** (= the smallest change) with `lost = 0`, `dead = 0` and `far = 0` on today's
   lap (2b) and on the straight runs. On the bend runs it must not be worse than `default` in `lost` and must have
   `far = 0`.
2. If no case reaches 0 on today's lap: the fewest `lost` with `far = 0`.
3. `gap` is only for comparison.
4. **You approve the case** before it goes on the car. Write it into the notes as
   `DRIVER: lane_width_m=… wall_distance_m=… side_wall_max_angle_deg=…`.
5. Without 2b: the smallest case that passes the straight and bend runs, plus the 0.3 m/s lap in step 4 as the real
   check.

**`adaptive_lane` (commit `46124f2`) is not used on the car today.** It is off by default. When on, it measures the lane
width while both walls are seen and, with one wall, steers half that width off it (instead of `wall_distance_m`).
It has only been tested on synthetic lanes. To see it on the bags, add a comparison case (only for comparison; it
cannot be the CANDIDATE unless you approve it):
`--case adapt lane_width_m=$LW1 wall_distance_m=$WD adaptive_lane=true`. The replay CSV shows `lane_sample` /
`lane_est`.

## 3. Brake tests, PS4 teleop on the floor (≈ 40 min)

**Set-up:**
- A straight, free run toward a **wall or a flat board** (the LiDAR measures the stop on it, ±3°).
- A tape mark **M at least 2.5 m before the wall**. Start **≥ 3 m before M** (the speed ramp takes ~0.5 m).
- Spotter at the side. Nobody between the car and the wall.

**Order: 0.5, then 0.7, 3 stops each.** The 0.7 test only if the 0.5 rule passed.

```bash
# terminal A: launch (teleop, the teleop VESC yaml covers both speeds; <V> = 0.5, later 0.7)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
tools/real_car_tests/preflight.sh clean
ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop \
  max_speed_mps:=<V> max_steer_rad:=0.28 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_teleop_erpm12620.yaml \
  converter:=t1b stop_method:=brake brake_current_a:=5.0 \
  converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml
# terminal C: joy_node
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0
# terminal B: runner
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
tools/real_car_tests/preflight.sh stack t1b
python3 tools/real_car_tests/run_test.py --test teleop_ps4 --speed <V> --fast
```

**Each stop:**
1. Car on the start spot, still.
2. options, R1 held, right stick up (fixed throttle = exactly `<V>`), straight at the wall.
3. **Press L1 when the front bumper passes M** and hold it until the car stands.
4. Stick to centre, release L1, R1.
5. Write in the notes: tape from M to the bumper (a cross-check only).
6. Back to the start, still 2 s, repeat. After 3 stops `q`.

Then:

```bash
python3 tools/real_car_tests/teleop_onset.py $(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_teleop_ps4_* | head -1)
```

Read the L1 rows:
- `speed m/s` should be ≈ `<V>`; a stop from ≤ V − 0.05 does not count.
- `brake -> rest LiDAR / RF2O m`: the larger one decides.
- `at 0.7 m/s m`: the projection.
- `gate`.

**Pass:**
- **0.5 m/s: all 3 stops ≤ 0.25 m.** Then the 0.7 brake test. If one is between 0.25 and 0.50 m: 0.5 AUTO is
  allowed (the supervisor allows ≤ 0.50), but **no 0.7 today**.
- **0.7 m/s: all 3 stops ≤ 0.50 m.** Otherwise 0.7 is not used. Any FAIL row from that speed keeps the
  supervisor refusing 0.7, also after later passing stops: a failed stop is not averaged away. Only moving that
  run's `teleop_onset.json` away lifts it, and that is your decision.
- `NO MEASUREMENT` (no wall in ±3° and RF2O lost): repeat that stop.
- Also note the `brake onset s` of each row (L1 → converter brake). Expect ≤ 0.06 s.

## 4. Autonomous laps: 0.3 → 0.5 → 0.7 m/s (≈ 1.5 h)

Each step only after a **clean lap** at the step before, and (0.5 / 0.7) a passed brake test at that speed.

**A clean lap:**
- start mark back to start mark in one AUTO_ACTIVE segment;
- no WALLS_LOST / DEAD_END latch;
- no stop on a measured return (other than a deliberate test);
- no KILL needed, no contact;
- `reactive_driver.py --replay` afterwards shows no surprises.

**Values per step** (the VESC yaml, the mux cap, the low-visibility cap, the driver speed and lookahead all match;
the supervisor refuses a mismatch):

| Step | `vesc_yaml` | `max_speed_mps` | `auto_low_visibility_max_speed_mps` | driver `speed_mps` | `lookahead_m` |
|---|---|---|---|---|---|
| 0.3 | `vesc_t3_erpm2780.yaml` | 0.3 | 0.3 | 0.3 | 0.8 |
| 0.5 | `vesc_t3_erpm4630.yaml` | 0.5 | 0.5 | 0.5 | 0.8 |
| 0.7 | `vesc_t3_erpm6480.yaml` | 0.7 | 0.7 | 0.7 | 0.8 (1.0 only if it weaves on the straights) |

```bash
# terminal A: AUTO stack (example 0.5; change the four speed values and the yaml per step)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
tools/real_car_tests/preflight.sh clean
ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true \
  enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=0.5 \
  auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=0.5 \
  max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 \
  vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm4630.yaml converter:=t1b stop_method:=brake \
  brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml \
  odom_source:=ekf
# terminal C: joy_node
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0
# terminal B: preflight BEFORE the driver (it wants 0 /exploration/drive publishers)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
tools/real_car_tests/preflight.sh stack t1b
# terminal D: driver with the APPROVED case from step 2 (floats: 75.0, not 75, is safest)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
python3 tools/real_car_tests/reactive_driver.py --ros-args -p mode:=wall -p speed_mps:=0.5 -p lookahead_m:=0.8 \
  -p lane_width_m:=<LW> -p wall_distance_m:=<WD> -p side_wall_max_angle_deg:=<ANG>
# terminal E: watch (disarmed, car on the start mark)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
ros2 topic echo /reactive_driver/status --field data      # selection / guard / info.reason WALL_BOTH, stop null
# terminal B: supervisor
python3 tools/real_car_tests/auto_supervisor.py --note "5 Dec AUTO <V> lap <n>"
```

**Check before arming** (first launch of the day, and after every change):
- Terminal A, mux start line: `auto_low_visibility_test=True auto_low_visibility_max_speed_mps=0.50` (the step's
  value), plus `TEST CAPS: max_speed_mps=0.50` and the `AUTO_LOW_VISIBILITY_TEST` WARN.
- Terminal D, driver start line: speed, lane, wall distance, lookahead and side-wall limit as approved.
- Supervisor `floor brake gate:` line:
  - 0.3: `no floor brake gate`;
  - 0.5 / 0.7: `3 L1 stops from >= …, worst … <= 0.50 m`.
  - If it REFUSES, do not work around it.
- **odom_source ekf is new in AUTO** (3 Dec ran rf2o). Before the first arm, in terminal E:
  - `ros2 topic hz /ekf/odom`: steady;
  - `ros2 run tf2_ros tf2_echo odom base_link`: values update, no error.
  - If either is wrong, relaunch with `odom_source:=rf2o` (as 3 Dec) and note it. The offline map rebuild redoes
    both odometries from the raw sensors anyway.
  - **Car still for the first 2 s after the launch:** the EKF takes the gyro bias then.

**Driving:**
1. options = arm, **R1 held = drive**, release R1 = brake.
2. Stop the lap by releasing R1 when the car passes the start mark.
3. `q` in terminal B when done.
4. After a WALLS_LOST latch, **move the car to a heading along the lane before re-arming** (AUTO_DAY a1: re-arming in
   place sees the same scan).

**After each lap:**

```bash
R=$(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_auto_reactive_* | head -1)
python3 tools/real_car_tests/reactive_driver.py --replay $R --set lane_width_m=<LW> --set wall_distance_m=<WD> \
  --set side_wall_max_angle_deg=<ANG> --set speed_mps=<V> --every 2
```

The output must show:
- `auto_active_scans` > 0;
- `walls_lost_while_moving` 0;
- `far_wall_scans` 0;
- `steer_mae_vs_recorded_auto_rad` ≈ 0 (the replay matches what the car did).

**Stop the speed steps at the first unclean lap.** Then decide:
- repeat once at the same speed, or
- stay at the speed below for the rest of the day.

**Time guard:** if the 0.7 step is not clean by about 3 h into the session, go to the mapping lap at the best clean
speed. Goal 1 comes before goal 3.

## 5. Autonomous mapping lap (≈ 45 min incl. the rebuild)

At the **fastest speed that passed step 4 cleanly**, with the approved driver case.

1. **Car on the start mark, same heading.** Stop and relaunch terminal A, so the live SLAM starts at the mark.
   Then C, B (preflight), D, then the supervisor.
   - Car still for 2 s after the launch (EKF gyro bias).
   - **Still 3 s after the supervisor says it records**, then options + R1.
2. **One full lap, better two**, back to the start mark. Release R1 when the car passes the mark. **Still 3 s.**
   Then `q`.
3. **Never carry the car while it records.** A stall (WALLS_LOST, a stop, anything): `q` (ends the recording),
   carry the car back to the mark, start the supervisor again. That is a new recording and a new lap from the mark.
4. Note in the notes: run folder, laps, any stops.

**Rebuild offline on the laptop** (faster). It refuses while `odom_map_compare.py` from step 0 still runs; check its
log. Alternatively, run it on the Jetson with the car stack stopped.

```bash
# laptop
R=<run folder name, e.g. 20261205_153012_auto_reactive_v0.50_brake5A_erpmmax4630_armed>
rsync -av ftenth@<JETSON_IP>:f1tenth_hw_evidence/real_car_tests/$R ~/Data/real_car_evidence/real_car_tests/
cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1; unset CYCLONEDDS_URI
M=~/Data/real_car_evidence/maps_20261205/$R
/usr/bin/python3 tools/real_car_tests/hall_loop_map.py ~/Data/real_car_evidence/real_car_tests/$R --out $M/rf2o
/usr/bin/python3 tools/real_car_tests/ekf_map_rebuild.py ~/Data/real_car_evidence/real_car_tests/$R --rf2o $M/rf2o --out $M/c1
```

**Pick the map:**
1. Look at `$M/c1/map_compare.png` (live, RF2O off / on, EKF off / on) and the printed lap closure table.
2. Take the **loop-closing-ON** map with:
   - single (not doubled) walls,
   - the smaller lap closure at the mark.
3. If they are equal, take the C1 EKF one (`$M/c1/ekf/map_lc_on.*`, MAPS_EKF rec. 2); else `$M/rf2o/map_lc_on.*`.

**Check the scale against the tape (step 1):**

```bash
CH=$M/c1/ekf                                    # or $M/rf2o: the chosen map's folder
/usr/bin/python3 tools/real_car_tests/map_measure.py $CH/map_lc_on.yaml --out $M/measure \
  --tape L0=<lane width at the marked spot> --tape W0=<straight wall, corner to corner>
```

1. First run it without `--tape` and look at `map_measure.png`: which `W#` is the taped wall, which `L#` the taped
   lane. Then run again with the right numbers.
2. If no fitted wall matches, measure between two points read off the 1 m grid: `--points x1,y1,x2,y2` and
   `--tape P0=<m>`.
3. **Rule: each |map − tape| ≤ max(0.10 m, 2 %).** Out of tolerance: note it, and use the other map if it passes.
   The resolution is 5 cm, so a single 5-10 cm error on a lane width is the limit of the method.

**Save the map** (pgm + yaml + png + the start pose) and copy it to the Jetson:

```bash
mkdir -p ~/Data/real_car_evidence/maps_20261205/final
cp $CH/map_lc_on.pgm $CH/map_lc_on.yaml $CH/map_lc_on_preview_x4.png $CH/hall_loop_map.json \
   ~/Data/real_car_evidence/maps_20261205/final/
cp $M/measure/map_measure.png $M/measure/map_measure.json ~/Data/real_car_evidence/maps_20261205/final/
scp -r ~/Data/real_car_evidence/maps_20261205/final ftenth@<JETSON_IP>:f1tenth_hw_evidence/maps_20261205
```

## 6. Rule after the mapping lap

- **Move nothing near the track until the AMCL laps are done:** no ducts, chairs, bags, boxes, no people standing at
  the walls. AMCL matches the scans against this map.
- Every lap starts from the same tape mark, same heading.

## 7. AMCL shadow on the new map, during another autonomous lap (≈ 30 min)

AMCL runs in its own frame (`amcl_map`), with no TF and no `/drive`. It only publishes `/amcl_shadow/pose`.

1. **Car on the start mark.** Relaunch terminal A as in step 4 (same speed as the mapping lap), so the live SLAM
   starts at the mark too.
2. Then C, B (preflight), D, and AMCL in terminal F:

```bash
# terminal F
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
MAP=~/f1tenth_hw_evidence/maps_20261205
SEED=$(python3 -c "import json; s = json.load(open('$MAP/hall_loop_map.json'))['lc_on']['closure']['start']; print('init_x:=%.3f init_y:=%.3f init_yaw:=%.4f' % tuple(s))")
echo $SEED
ros2 launch ~/f1tenth_uj/tools/real_car_tests/amcl_shadow.launch.py map_yaml:=$MAP/map_lc_on.yaml $SEED \
  record:=$HOME/f1tenth_hw_evidence/real_car_tests/$(date +%Y%m%d_%H%M%S)_amcl_shadow
# terminal E: live check before arming (car still on the mark)
ros2 topic echo /amcl_shadow/pose --field pose      # position ~ the seed; covariance x / y (index 0 / 7) ~0.06 -> shrinks
ros2 run tf2_ros tf2_echo map base_link             # live SLAM pose: ~0 at the mark
```

3. Then the supervisor as in step 4, one autonomous lap from the mark back to the mark.
4. Ctrl-C terminal F after `q` (that ends the AMCL recording).

**Judge it** (on the Jetson, stack stopped, or on the laptop after rsync):

```bash
A=$(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_amcl_shadow | head -1)
python3 tools/real_car_tests/amcl_compare.py $A
```

`amcl_compare.py` aligns the live SLAM track (and the EKF odom track) to AMCL with one rigid fit. Then:

| Item | What it is | Proposed pass |
|---|---|---|
| `offset` | Should be about the tape-mark placement error | — |
| residual RMS / max | AMCL against the live SLAM | ≤ 0.10 m / ≤ 0.25 m |
| yaw RMS | — | ≤ 3° |
| jumps | One update moving > 0.30 m or turning > 15° | none |
| convergence | Residual < 0.15 m held for 2 s | within 5 s of motion start |
| xy std | AMCL's own uncertainty | shows how sure it is |

- **A FAIL is not a safety issue** (AMCL is shadow only). It tells whether the map + AMCL are ready for the racing
  phase.
- If it fails on convergence only: repeat with the car placed more precisely on the mark.
- **Load:** AMCL (500-2000 particles) shares the Jetson with the mux. If `/control/status` ever shows
  `SWEEP_COMPUTE_DEADLINE_EXCEEDED`, or `/scan` falls below 25 Hz, stop AMCL first.

## 8. If time: short LiDAR target test (LIDAR review 4.4, ≈ 20 min; car stack DOWN, only the LiDAR)

This answers whether an object in the "unknown" wedge ahead is seen. It is the reason the waiver exists. Do it at
the start mark, in today's lane, after the AMCL laps (it puts objects in the lane).

```bash
# terminal A
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
tools/real_car_tests/preflight.sh clean && ros2 launch f1tenth_bringup sensors.launch.py
# terminal B (per target and distance; N = <target>_<distance>, e.g. T2_0.8)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh
D=~/f1tenth_hw_evidence/lidar_still_20261205; mkdir -p $D; N=empty
ros2 bag record -o $D/$N --compression-mode file --compression-format zstd /scan /tf_static     # 10 s, Ctrl-C
python3 tools/real_car_tests/scan_probe.py --bearings 0,3,-3,6,-6 --window 1 --scans 150 | tee $D/${N}_probe.txt
```

**Targets** (on the car axis; LiDAR-to-target 0.5 / 0.8 / 1.1 m), with an empty-lane bag first:
- T1: matte cardboard box (≥ 0.20 m wide, ≥ 0.30 m tall);
- T2: the same box in black fabric;
- if time, T3: foil or a duct piece.

**Offline afterwards:** `reactive_driver.py --replay <bag dir>` per bag. Its `driver_guard` column must read
`MEASURED_OBSTACLE_IN_SWEPT_PATH` for T1 and T2 at every distance. If T2 gives no return at ≤ 1.1 m, the waiver can
hide dark objects: no driving above 0.3 m/s next time until that is solved.

## Abort list (stop the session, or the step)

| Event | Action |
|---|---|
| Any contact with a wall, object or person | **Stop the session**; inspect the car; analyse before any more driving. |
| A stop that should have happened and did not (R1 release / KILL / measured return in the path without a brake) | **Stop the session.** |
| Brake onset > 0.3 s after R1 release or L1 | Stop the step; `teleop_onset.py`. |
| Brake test fails | 0.5 (any stop > 0.50 m): **no AUTO above 0.3 today**. 0.7 (> 0.50 m): **no 0.7 today**. |
| `ACTUATOR_GRAPH_OWNERSHIP_FAULT`, a second `/drive` / `/exploration/drive` publisher | Stop the step; `preflight.sh`; find the extra node. |
| `CONTROLLER_LOST` while driving more than once in a run | USB cable for the controller, or stop. |
| IMU frozen (F-18: `/imu/data_raw` values repeat) | Relaunch the stack (the EKF depends on it). |
| `SWEEP_COMPUTE_DEADLINE_EXCEEDED`, `/scan` < 25 Hz, mux `SCAN` stale | Stop the step (and AMCL). |
| VESC fault, smell, motor or VESC too hot to touch, battery < 11.1 V at rest (3S) | Stop; cool down / swap the battery. |
| The car steers toward a wall without stopping, or steering oscillates | Release R1. Repeat once at the lower speed; if again, stop the speed steps. |
| People entering the track, the layout changed (after mapping) | Stop; the map is no longer valid if the layout changed. |

## Goals in priority order, with success criteria

| # | Goal | Success |
|---|---|---|
| 1 | **Map from an autonomous lap** | One autonomous lap from the tape mark back to it, recorded without carrying the car. Offline loop-closing-ON map with single walls and a lap closure at the mark ≤ 0.20 m. `map_measure.py` tape checks OK (≤ max(0.10 m, 2 %)). Map saved (pgm + yaml + png + start pose). |
| 2 | **AMCL following the car on it** | `amcl_compare.py` on one autonomous lap: residual to the live SLAM RMS ≤ 0.10 m, max ≤ 0.25 m, yaw RMS ≤ 3°, no jump, converged within 5 s (proposed rule, your approval). |
| 3 | **Autonomous driving at 0.7 m/s** | Brake test at 0.7: 3 stops ≤ 0.50 m. Then one clean autonomous lap at 0.7 (VESC median speed ≈ 0.7 in AUTO_ACTIVE, no latch, no contact). |

## Bring

- Tape measure (≥ 5 m) and floor tape (two colours: start mark, brake mark M, measuring spots).
- **Charged batteries** (all 3S packs, the charger, the LiPo bag, a cell checker).
- PS4 controller, charged, plus its USB cable (fallback for the link).
- Laptop and charger; the USB cable for the Jetson (192.168.55.1).
- VESC Tool on the laptop and the VESC's USB cable (step 0b).
- A flat white board / box face ≥ 0.5 m wide (yaw test).
- A matte cardboard box (≥ 0.20 × 0.30 m) and black fabric (step 8).
- Marker pen; phone for video of the 0.7 runs.
- The spotter.

## Decisions for Moatasem

1. **Brake test mode.** I chose `safety_mode:=teleop` (the PS4 teleop that drove 1.0 m/s on the floor) and a wall
   ≥ 2.5 m beyond M, with the spotter. The handoff's 1.0 m/s check used `autonomy` as a 0.80 m backstop. In this
   hall that can also stop for front visibility (FRONT_UNKNOWN). Your call if you want the backstop.
2. **The driver case from step 2** (lane width, wall distance, side-wall limit): approve before it goes on the car.
3. **odom_source ekf in AUTO** is new on the car (3 Dec ran rf2o). The plan keeps ekf with rf2o as the fallback; the
   offline maps are the same either way.
4. **The 0.5 m/s rule to go on to 0.7** (≤ 0.25 m) is my derivation from your 0.50 m at 0.7: same deceleration,
   distance × (0.7 / 0.5)². Confirm or replace it.
5. **The AMCL pass rule** (0.10 / 0.25 m, 3°, 5 s) is my proposal.
6. **LiDAR target test before 0.7?** The plan keeps it last (step 8, as you ordered). At 0.7 an object that only
   returns at ≤ 0.5 m from the LiDAR leaves ~0.41 m to the bumper against a ~0.36-0.40 m stop. If you want the
   waiver checked before 0.7, run step 8 with T1 + T2 at 0.8 m only (10 min) before the 0.7 AUTO step.
7. **Swept path length at 0.7.** `LOOKAHEAD_TRAVEL_M` stays 0.8 m (Zaid's file, not touched). With a passed brake
   test (≤ 0.50 m) at least ~0.29 m is left on a straight approach. Lengthening it would be a separate proposal
   for Zaid.
8. **LiDAR yaw.** If the box test shows |yaw| ≥ 1°, a TF change is yours to decide (separate commit, not today).

## Code for this session (commits from `61cb08e`)

| Commit | File(s) | What |
|---|---|---|
| `61cb08e` | `physical_drive_mux.py` (**Zaid's, for his review**) | `auto_low_visibility_max_speed_mps` start-up parameter: default 0.30, ceiling 0.70, refused outside (0, 0.70] |
| `ea5c035` | `real_car_test.launch.py` | Launch argument of the same name; empty = 0.30 as before |
| `6da6c3a` | `vesc_t3_erpm6480.yaml`, `run_test.py` (self-test only) | 0.7 m/s VESC step file; self-test checks the 4630 / 6480 files = the 2780 file except the speed limits |
| `ad77fb7` | `reactive_driver.py` | `side_wall_max_angle_deg` (default 60); float parameters accept integers |
| `94def8f` | `reactive_driver.py`, `driver_replay_grid.py` (new) | Replay counts AUTO_ACTIVE scans; grid tool for step 2 |
| `15be755` | `reactive_driver.py` | Self-test: ramp to 0.7, laps at 0.5 / 0.7 with 0.15 s steering delay |
| `628deb6` | `teleop_stub_test.py` | Harness waits for the throttle axis of `ps4_teleop.yaml` (5), was hard-coded 4 |
| `c478475` | `teleop_onset.py` | L1 stop from brake command to rest (LiDAR + RF2O), 0.50 m gate, projection to 0.7 |
| `a3995cd` | `auto_supervisor.py` | AUTO above 0.30 m/s only after the floor brake test at that speed |
| `e844bf9` | `amcl_compare.py` (new) | AMCL vs live SLAM / odom from the AMCL record bag |
| `d6b0d6f` | `map_measure.py` (new) | Map vs tape |
| `3dad3fe` | this plan | |
| `46124f2` | `reactive_driver.py` | `adaptive_lane` (default false): one wall -> offset by half the live lane width. Not used today |
