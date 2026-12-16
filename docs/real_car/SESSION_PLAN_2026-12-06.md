# Car session 6 Dec 2026: plan (brakes to 1.5 m/s, grip, AMCL on the clean map, pure pursuit 0.3 → 1.5)

Written overnight on the laptop from the 5 Dec data, for the same track as 5 Dec (bigger track Thursday).
- Branch `moatasem/real-car-tests`; the code for this plan is in the commits after `28d1db1` (list in
  `OVERNIGHT_REPORT_2026-12-06.md`).
- **Every default is unchanged.** Nothing below is active unless its command line asks for it.
- Analysis behind every number: `DAY_ANALYSIS_2026-12-05.md`, `OVERNIGHT_REPORT_2026-12-06.md`,
  `BRAKE_TABLE_TEST_PLAN.md`.

## What today is for, in order

1. **Brake tests at 1.0 and 1.5 m/s, 5 → 15 A** (abort at the first wheel lock). They decide whether 1.0 / 1.5
   AUTO is allowed at all.
2. **Grip:** μ = tan(slide angle), 3 times. It sets how fast the path profile may take the corners.
3. **AMCL on the clean map** with the tuned parameters and the new seeding procedure, checked on one slow
   wall-driver lap.
4. **Pure pursuit on the map path:** 0.3 → 0.5 → 0.7, then 1.0 if the brake gate allows. Then the speed profile at
   v_max 1.0 → 1.5, the last only if the 1.5 brake test passed.

## Rules for every step

- Every Jetson command below is one complete line. It starts with
  `cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && …`.
- Laptop commands (repo at `~/Data/f1tenth_uj`, isolated ROS domain 43) start with
  `cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 && unset CYCLONEDDS_URI && …`.
- `<JETSON_IP>`: 192.168.55.1 over USB; ftenth-desktop.local over Wi-Fi.
- Only **one launch** (terminal A) and **one supervisor or runner** (terminal B) at a time. `preflight.sh clean`
  before every launch.
- joy_node in terminal C for teleop and AUTO, after the launch:
  `ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0`.
- Spotter at the track, hand on the battery disconnect. Nobody inside the track while the car is armed.
- Never record or `echo` `/drive` or `/commands/*`.
- **Terminal G: odometry consistency monitor. Watch it whenever a launch runs and the car drives** (steps 1, 3, 4).
  Start it once after the first launch; it keeps working across relaunches of A.
  - `WARN odom_consistency: …` means RF2O disagrees with the VESC by > 0.3 m/s for > 1 s while the car drives
    faster than 0.3 m/s, or RF2O is silent. That is 5 Dec 134341, where RF2O was stuck for the whole mapping lap.
  - Action: see the abort list.
  - WARN only: nothing reads it. The mux, guard, EKF and supervisor behave exactly as before.
  - Teleop stops, carrying the car and slow driving (≤ 0.3 m/s) never WARN. On all 12 runs of 5 Dec it warned
    only in 134341; the longest mismatch on the healthy runs was 0.24 s.
  - `$(date …)` makes one log per day; every WARN / CLEAR is appended there. Ctrl-C prints the day's WARN count.
  - Command:
    `cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && mkdir -p ~/f1tenth_hw_evidence/odom_consistency && python3 tools/real_car_tests/odom_consistency_monitor.py --log ~/f1tenth_hw_evidence/odom_consistency/$(date +%Y%m%d).jsonl`
- **The car is never carried while a launch is running** if AMCL or a lap matters. Carried = relaunch A (and F).

---

## 0. Code to the Jetson, maps to the Jetson, self-tests, preflight, LiDAR (≈ 30 min)

**Laptop:** push the branch to the Jetson, then the 5 Dec maps (final, clean map, path) to the Jetson.

```bash
cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 && unset CYCLONEDDS_URI && git status --short && git log --oneline -1 && git push ftenth@<JETSON_IP>:f1tenth_uj moatasem/real-car-tests:laptop-prep
cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 && unset CYCLONEDDS_URI && rsync -av ~/Data/real_car_evidence/maps_20261205/final/ ftenth@<JETSON_IP>:f1tenth_hw_evidence/maps_20261205/final/
```

`git status --short` may list `Claude outputs/` only.

**Jetson, terminal A:** merge fast-forward only, then build the mux package. The launch runs the installed mux and
guard.

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && git status --short && git branch --show-current && git merge --ff-only laptop-prep && colcon build --packages-select f1tenth_bringup && source install/setup.bash && git log --oneline -1
```

- `git status` shows modified tracked files → stop and look.
- The merge refuses → **stop, do not force**. `git log --oneline laptop-prep..HEAD` shows the Jetson's own
  commits.

**Self-tests** (Jetson). Any FAIL: stop and send me the `/tmp/st_*.txt` file.

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 src/f1tenth_bringup/scripts/physical_drive_mux.py --self-test | tail -2 && python3 tools/real_car_tests/real_car_test.launch.py --self-test | tail -2 && python3 tools/real_car_tests/amcl_shadow.launch.py --self-test | tail -1
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && for t in reactive_driver pure_pursuit_driver auto_supervisor teleop_onset t1b_stop_converter amcl_compare ekf_shadow_inputs scan_degeneracy odom_consistency_monitor driver_replay_grid map_measure run_test; do python3 tools/real_car_tests/$t.py --self-test > /tmp/st_$t.txt 2>&1 && echo "PASS $t" || echo "FAIL $t (see /tmp/st_$t.txt)"; done
```

**Maps on the Jetson:**

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ls ~/f1tenth_hw_evidence/maps_20261205/final/clean/map_clean.yaml ~/f1tenth_hw_evidence/maps_20261205/final/clean/map_clean.pgm ~/f1tenth_hw_evidence/maps_20261205/final/path/path_20261205.csv && head -2 ~/f1tenth_hw_evidence/maps_20261205/final/path/path_20261205.csv
```

**Preflight + LiDAR check** (terminal A sensors only, terminal B probe; car on the start mark, a wall or board
ahead):

```bash
# terminal A
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh clean && ros2 launch f1tenth_bringup sensors.launch.py
# terminal B
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && timeout 6 ros2 topic hz /scan ; python3 tools/real_car_tests/scan_probe.py
```

Pass:
- `/scan` ≥ 25 Hz (5 Dec 30.6 Hz);
- `scan_probe` 0 / ±45 / ±90° ranges match the tape within 3 cm;
- no NaN block in front.

Then Ctrl-C terminal A.

---

## 1. Brake tests: 1.0 then 1.5 m/s, 5 / 8 / 10 / 12 / 15 A × 3 (≈ 60 min)

Full procedure, files and abort rules: **`docs/real_car/BRAKE_TABLE_TEST_PLAN.md`**. In short:
- straight run ≥ 6.5 m for 1.5 m/s; M ≥ 2.0 m (1.0) / 2.5 m (1.5) before the wall;
- L1 at M, 3 stops per current;
- **abort the series at the first wheel lock**;
- 15 A is the firmware ceiling;
- the launch keeps `brake_current_a:=5.0`; the current comes from the converter file.

Speeds and files:

| speed | 5 / 8 / 10 A VESC yaml | 12 / 15 A VESC yaml |
|---|---|---|
| 1.0 m/s | `vesc_teleop_erpm12620.yaml` | `vesc_teleop_erpm13880_brake15.yaml` |
| 1.5 m/s | `vesc_teleop_erpm13880.yaml` (10 % margin above 1.5 m/s) | `vesc_teleop_erpm13880_brake15.yaml` |

Example: 1.0 m/s, 12 A.

```bash
# terminal A
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh clean && ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop max_speed_mps:=1.0 max_steer_rad:=0.28 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_teleop_erpm13880_brake15.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec_brake12A.yaml
# terminal C
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0
# terminal B
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh stack t1b && (ros2 param get /t1b_stop_converter brake_table; ros2 param get /vesc_driver brake_max; true) && python3 tools/real_car_tests/run_test.py --test teleop_ps4 --speed 1.0 --fast
```

After each series:
- 5 A: `teleop_onset.py <run>` into the run folder (feeds the AUTO gate), plus `--brake-detail --out`.
- 8–15 A: **only** `--brake-detail --out ~/f1tenth_hw_evidence/brake_table_6dec/<run>_<A>A`.

The commands are in the test plan.

**What the brake test must show for AUTO** (the supervisor enforces it with the 5 A stops):

| AUTO speed | gate: 3 L1 stops from ≥ v − 0.05 with brake → rest ≤ | status before today |
|---|---|---|
| 1.0 m/s | **0.65 m** (speed-dependent guard travel 0.80 − 0.15) | 132103: 0.438 / 0.451 / 0.439 m from 0.97–1.04 → **already passes** |
| 1.5 m/s | **1.275 m** (travel 1.425 − 0.15) | none; expected ~1.0–1.1 m at 5 A |

---

## 2. Grip: μ = tan(slide angle), 3 times (≈ 15 min)

What it gives: the lateral acceleration the tyres can hold on this floor. The speed profile corners at
`a_lat_mps2` (default 1.5 m/s²), so it needs μ·g with margin (decision D-G1).

1. A stiff board ≥ 0.8 m long, covered with the **track floor** (a loose tile or a cut piece of the same mat,
   taped flat). One end on the floor.
2. Car powered **off**, placed **sideways** on the board (wheels across the slope: lateral grip, which is what
   cornering uses; lengthwise it would roll).
3. Raise the free end slowly, ~1 cm/s, until the car starts to slide. Hold the height there: `h`, and the board
   length from the floor contact to the lifting point: `L`.
4. 3 times, re-placing the car each time. Write `h` and `L` in the notes.

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 -c "import math; L=0.80; hs=[0.30, 0.31, 0.29]; mus=[math.tan(math.asin(h/L)) for h in hs]; print('angle deg', [round(math.degrees(math.asin(h/L)),1) for h in hs], 'mu', [round(m,3) for m in mus], 'min mu %.3f -> a_lat max %.2f m/s^2 (half: %.2f)' % (min(mus), 9.81*min(mus), 0.5*9.81*min(mus)))"
```

Replace `L` and `hs` with the measured values. Use the **smallest** μ.

---

## 3. AMCL on the clean map: tuned parameters, seeding, one slow wall-driver lap (≈ 30 min)

**Why:**
- On 5 Dec the live AMCL was seeded 0.59 m / 175° off: closure start of the final map instead of the car's real
  pose.
- The final map is also distorted: the live RF2O failed during the mapping lap.
- Today: the **clean map** (`final/clean/map_clean.yaml`, C1 EKF rebuild of the 5 Dec mapping lap), whose
  origin **is the 5 Dec start mark**. Plus the tuned AMCL `config:=tuned_20261205`. Offline on 143551 that passes
  from the true seed in 0.47 s (RMS 0.045 m, max 0.077 m, yaw 0.78°). With seed errors of 0.3 m / 20° it passes
  11 of 12.

**Seeding procedure (exactly in this order):**
1. **Car on the 5 Dec start mark, same heading** as the 5 Dec mapping lap. That pose is (0, 0, 0) in the clean
   map: +x = the direction the car drove off.
   - Mark the four wheel contact points with tape the first time.
   - Every later lap: wheels on those marks, within ~5 cm and ~3°.
   - The tolerance is tested offline: 0.11 m / 5° off still passes.
2. **Then** launch terminal A (the live SLAM and the EKF start there, so `amcl_compare.py --same-mark` can check
   the frame). Car still 3 s after the launch (EKF gyro bias).
3. Start AMCL (terminal F) with seed (0, 0, 0) and a **small seed std, 0.10 m / 5°**.
   - Why small: pure pursuit refuses to drive while AMCL's xy std > 0.20 m or yaw std > 10°.
   - With the old 0.25 m / 10° that lasts the first ~1.7 s of motion, so PP would never start (AMCL only shrinks
     its covariance after motion).
   - With 0.10 / 5° no pose of the offline replays was above the limit.
4. Check in terminal E **before arming**: position within 0.05 m of (0, 0); covariance[0] ≈ 0.01.
5. **Never carry the car after step 2.** If you must, Ctrl-C F and A, back to step 1.

```bash
# terminal A: AUTO stack 0.3 m/s, odom_source ekf (as 5 Dec). Car ON THE MARK before this line.
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh clean && ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=0.3 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=0.3 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm2780.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf
# terminal C
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0
# terminal B: preflight BEFORE the driver
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh stack t1b
# terminal G: odometry consistency monitor (once; leave it running, watch it while driving)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && mkdir -p ~/f1tenth_hw_evidence/odom_consistency && python3 tools/real_car_tests/odom_consistency_monitor.py --log ~/f1tenth_hw_evidence/odom_consistency/$(date +%Y%m%d).jsonl
# terminal F: AMCL shadow, tuned, clean map, seed (0, 0, 0), std 0.10 m / 5 deg, recorded
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 launch ~/f1tenth_uj/tools/real_car_tests/amcl_shadow.launch.py config:=tuned_20261205 map_yaml:=$HOME/f1tenth_hw_evidence/maps_20261205/final/clean/map_clean.yaml init_x:=0.0 init_y:=0.0 init_yaw:=0.0 init_xy_std:=0.10 init_yaw_std_deg:=5.0 record:=$HOME/f1tenth_hw_evidence/real_car_tests/$(date +%Y%m%d_%H%M%S)_amcl_shadow
# terminal D: the 5 Dec wall driver at 0.3 m/s (the 5 Dec case; side 75.0, see D-R1)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/reactive_driver.py --ros-args -p mode:=wall -p speed_mps:=0.3 -p lookahead_m:=0.8 -p lane_width_m:=1.7 -p wall_distance_m:=1.0 -p side_wall_max_angle_deg:=75.0
# terminal E: check before arming (car still on the mark)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && timeout 3 ros2 topic echo /amcl_shadow/pose --field pose --once && timeout 5 ros2 topic hz /ekf/odom
# terminal B: supervisor (reactive driver, default)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/auto_supervisor.py --note "6 Dec AMCL check lap, reactive 0.3"
```

Drive one lap from the mark back to the mark (stops are fine: re-arm in place). `q` in B, then Ctrl-C F (ends the
AMCL recording).

**Judge it** (Jetson):

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/amcl_compare.py $(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_amcl_shadow | head -1) --same-mark | tail -25
```

Pass:
- `frame_check` OK;
- residual RMS ≤ 0.10 m, max ≤ 0.25 m, yaw RMS ≤ 3°;
- no jumps;
- converged.

What to do otherwise:
- `FRAME MISMATCH`: the car was not on the mark or not at the mark's heading when A started. Place it again;
  relaunch A and F.
- Any other FAIL: **no pure pursuit today**. Stay with the wall driver; send me the folders.

---

## 4. Pure pursuit on the map path: 0.3 → 0.5 → 0.7 → (1.0); profile v_max 1.0 → (1.5) (≈ 1.5 h)

**What it is:**
- `pure_pursuit_driver.py` follows `final/path/path_20261205.csv` (clean-map frame, 23.0 m, clearance ≥ 0.33 m)
  with the AMCL pose.
- It publishes **only `/exploration/drive`**, exactly like the reactive driver. The mux keeps every gate.
- It stops publishing (the mux then latches STOP within 0.22 s) when the pose is stale, AMCL is uncertain (xy
  std > 0.20 m, yaw std > 10°), XTE > 0.4 m or the heading is off > 35°.
- The supervisor needs `--driver pure_pursuit` (new; default reactive).

**Steps** (each only after a clean lap at the step before; the four speed values must match, the supervisor refuses
a mismatch):

| step | PP params | `max_speed_mps` = `auto_low_visibility_max_speed_mps` | `vesc_yaml` | `guard_speed_dependent` | brake gate |
|---|---|---|---|---|---|
| 0.3 | `speed_mps:=0.3` | 0.3 | `vesc_t3_erpm2780.yaml` | false | none |
| 0.5 | `speed_mps:=0.5` | 0.5 | `vesc_t3_erpm4630.yaml` | false | 0.50 m (5 Dec: passes) |
| 0.7 | `speed_mps:=0.7` | 0.7 | `vesc_t3_erpm6480.yaml` | false | 0.50 m (5 Dec: passes) |
| 1.0 | `speed_mps:=1.0` | 1.0 | `vesc_t3_erpm9250.yaml` | true | 0.65 m (132103: passes) |
| profile 1.0 | `speed_profile:=true v_max_mps:=1.0` | 1.0 | `vesc_t3_erpm9250.yaml` | true | 0.65 m |
| profile 1.5 | `speed_profile:=true v_max_mps:=1.5` | 1.5 | `vesc_t3_erpm13880.yaml` | true | 1.275 m (**today's 1.5 test, 5 A**) |

- Offline, all six steps pass on the kinematic sim. XTE max 0.018–0.033 m; no steering clamp; lap 76.9 s at 0.3,
  23.1 s at 1.0, 15.9 s with the 1.5 profile.
- Replayed on the 5 Dec 143551 scans with the tuned AMCL: PP steers like the car did (correlation 0.77). At the
  upper-right corner it commands the right turn the reactive driver gave too late.

Example: the 0.5 step.

```bash
# terminal A: car ON THE MARK first (seeding procedure, step 3)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh clean && ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=0.5 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=0.5 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm4630.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=false
# terminal C
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0
# terminal B: preflight BEFORE the driver
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh stack t1b
# terminal G: odometry consistency monitor, still running from step 3 (start it if not)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && mkdir -p ~/f1tenth_hw_evidence/odom_consistency && python3 tools/real_car_tests/odom_consistency_monitor.py --log ~/f1tenth_hw_evidence/odom_consistency/$(date +%Y%m%d).jsonl
# terminal F: AMCL exactly as in step 3 (relaunched with A)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 launch ~/f1tenth_uj/tools/real_car_tests/amcl_shadow.launch.py config:=tuned_20261205 map_yaml:=$HOME/f1tenth_hw_evidence/maps_20261205/final/clean/map_clean.yaml init_x:=0.0 init_y:=0.0 init_yaw:=0.0 init_xy_std:=0.10 init_yaw_std_deg:=5.0 record:=$HOME/f1tenth_hw_evidence/real_car_tests/$(date +%Y%m%d_%H%M%S)_amcl_shadow
# terminal D: pure pursuit (the ONLY /exploration/drive publisher: no reactive_driver now)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/pure_pursuit_driver.py --ros-args -p path_csv:=$HOME/f1tenth_hw_evidence/maps_20261205/final/path/path_20261205.csv -p speed_mps:=0.5
# terminal E: PP status before arming: source amcl+odom, reason null / not publishing only because not AUTO_ACTIVE
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && timeout 3 ros2 topic echo /pure_pursuit/status --field data --once
# terminal B: supervisor in PP mode
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/auto_supervisor.py --driver pure_pursuit --note "6 Dec PP 0.5 lap 1"
```

For the other steps change:
- `max_speed_mps`, `auto_low_visibility_max_speed_mps`, `vesc_yaml` and `guard_speed_dependent` in A;
- the PP params in D (profile: `-p speed_profile:=true -p v_max_mps:=1.5`).

All from the table.

**Check before arming:**
- Supervisor `floor brake gate:` line: the step's gate passes. **REFUSED: do not work around it.**
- PP start line: path 461 points, 23.0 m; limits left 0.349 / right 0.315; the step's speed.
- `/pure_pursuit/status`: `source` `amcl+odom`, `std_xy` ≤ 0.10.

**Driving:**
- options = arm; **R1 held = drive**; release R1 at the start mark after one lap; `q` in B; Ctrl-C F.
- **The first PP lap at each step: R1 ready to release at the upper-right and the west hairpin** (the
  hairpin needs 99 % of the right steering lock: decision D-P1).

**A clean PP lap:**
- mark to mark in one AUTO_ACTIVE segment;
- no mux stop;
- PP never stopped publishing after the start;
- `/pure_pursuit/xte` |max| ≤ 0.15 m;
- no KILL, no contact.

**After each lap** (Jetson):

```bash
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/amcl_compare.py $(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_amcl_shadow | head -1) --same-mark | grep -E 'judgement|frame_check|rms_m|max_m' && python3 tools/real_car_tests/pure_pursuit_driver.py --replay $(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_auto_pp_* | head -1) --amcl $(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_amcl_shadow | head -1) --path ~/f1tenth_hw_evidence/maps_20261205/final/path/path_20261205.csv --out /tmp/pp_replay_last | tail -5
```

**Stop the speed steps at the first unclean lap.** Repeat once at the same speed, or stay at the speed below.

**1.0 and 1.5 m/s: what must be true first** (all enforced or checked above):
- **1.0:** 132103's 5 A stops (≤ 0.45 m ≤ 0.65 m gate); a clean PP lap at 0.7; `vesc_t3_erpm9250.yaml`;
  `guard_speed_dependent:=true`.
  - At 1.0 m/s the speed-dependent travel is still 0.80 m (max(0.80, 0.75)), so the guard behaves exactly as
    at 0.7.
- **1.5 (profile):** today's 1.5 m/s 5 A brake series, all ≤ 1.275 m; a clean profile lap at v_max 1.0;
  `vesc_t3_erpm13880.yaml`; `guard_speed_dependent:=true`.
  - The guard then sweeps 1.43 m. Replaying 5 Dec's reactive commands, that adds 3–29 stop events per run at
    1.5 (D-S1).
  - Expect stops in the corners even on the path. The profile is at 1.5 only on the straights (≤ 1.10 m/s in
    the west hairpin at a_lat 1.5).

---

## 5. Evidence to the laptop (≈ 10 min, end of the day)

Without `--delete`. **Excluding 134341**: the laptop holds the repaired bag of that run. The Jetson copy is the
damaged original and must not overwrite it.

```bash
cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 && unset CYCLONEDDS_URI && rsync -av --exclude '20261205_134341_auto_reactive_v0.70_brake5A_erpmmax6480_armed/' ftenth@<JETSON_IP>:f1tenth_hw_evidence/ ~/Data/real_car_evidence/
cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 && unset CYCLONEDDS_URI && ls -d ~/Data/real_car_evidence/real_car_tests/20261206_* ~/Data/real_car_evidence/brake_table_6dec/* && md5sum ~/Data/real_car_evidence/real_car_tests/20261205_134341_auto_reactive_v0.70_brake5A_erpmmax6480_armed/bag/*.db3
```

The 134341 md5 must be the repaired bag's, unchanged.

---

## Abort list

| event | action |
|---|---|
| any contact with a wall, object or person | **stop the session**; inspect; analyse before more driving |
| a stop that should have happened and did not | **stop the session** |
| brake onset > 0.3 s; wheel lock in a brake series | stop that series (no higher current) |
| `ACTUATOR_GRAPH_OWNERSHIP_FAULT`, a second `/exploration/drive` publisher (reactive_driver AND PP) | stop the step; `preflight.sh`; kill the extra one |
| PP stops publishing on the straight while AMCL is fine | release R1; send the PP status log |
| `amcl_compare --same-mark` FRAME MISMATCH | re-place on the mark, relaunch A + F; no PP until it passes |
| **`WARN odom_consistency` in terminal G while driving** (RF2O stuck or silent, 5 Dec 134341) | **stop** (release R1 / end the run); **relaunch the stack** (`preflight.sh clean`, A, and F if AMCL runs); back on the mark if a lap or AMCL matters. A map or lap recorded under the WARN is not valid |
| `SWEEP_COMPUTE_DEADLINE_EXCEEDED`, `/scan` < 25 Hz | stop the step; stop AMCL first |
| VESC fault, smell, hot motor / VESC, battery < 11.1 V at rest | stop; cool down / swap the battery |
| people entering the track; anything moved near the track | stop; AMCL's map is invalid if the layout changed |

## Goals and success criteria

| # | goal | success |
|---|---|---|
| 1 | brake limits | 1.0 and 1.5 m/s series done up to the first lock or 15 A; the 5 A 1.5 m/s stops ≤ 1.275 m |
| 2 | grip | 3 slide angles on the track floor; min μ written down |
| 3 | AMCL | one slow lap: `amcl_compare --same-mark` frame OK + PASS |
| 4 | pure pursuit | a clean PP lap at 0.7 m/s; then 1.0; the 1.5 profile only with goal 1's 1.5 gate passed |

## Bring

- Tape measure, floor tape (start mark + wheel marks, M);
- the board for the brake stops and the **grip board** with a piece of the track floor;
- charged 3S batteries + charger + LiPo bag;
- PS4 + USB cable;
- laptop + USB cable to the Jetson;
- phone for video of the 1.0 / 1.5 runs;
- the spotter.

Decisions behind this plan (D-…): `OVERNIGHT_REPORT_2026-12-06.md`, "Decisions for Moatasem".
