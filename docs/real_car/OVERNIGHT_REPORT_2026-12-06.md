# Overnight report, 5 → 6 Dec 2026 (offline, laptop only)

Everything here was done offline on the 5 Dec recordings: no car, no Jetson, no actuation, `/drive` never recorded
or subscribed. Every replay ran with `use_sim_time:=true` and `ros2 bag play --clock` in an isolated ROS domain.

- **Branch:** `moatasem/real-car-tests`, 20+ small commits after `28d1db1` (item 9). Pushed fast-forward to
  origin.
- **Nothing you set was changed:**
  - steering 0.349 / 0.315 rad, servo clip 0.40–0.98, centre 0.685;
  - brake 5 A default, gain 8414;
  - every speed cap default and every existing VESC file.
- **New capability = new files or new parameters whose default is today's behaviour.**
- **Data:** `real_car_tests/` untouched (134341 read from its repaired `bag/`; `bag_damaged/` not touched).
  - New outputs only under `~/Data/real_car_evidence/maps_20261205/{final,amcl,analysis}/`.
  - Scratch work in the session scratchpad.

Documents:
- `DAY_ANALYSIS_2026-12-05.md`: Task 0, every run.
- `BRAKE_TABLE_TEST_PLAN.md`: Task 4.
- `SESSION_PLAN_2026-12-06.md`: Task 7, tomorrow's commands.

---

## Task 1: AMCL

### Cause

1. **Wrong seed, not wrong parameters.**
   - The live AMCL (143329 / 143551) was seeded at `map_lc_on`'s closure start (−0.003, 0, 0°).
   - The car really stood at (−0.589, −0.033, −175.5°): **0.59 m / 175° off**. AMCL never recovered: true RMS
     8.38 m, yaw RMS 157°.
   - `amcl_compare.py` fits the live SLAM track onto AMCL with a free rigid transform, and that hid it.
   - Re-checked tonight with the new frame check: FRAME MISMATCH, offset 1.21 m / 148° from the expected.
2. **The final map is distorted.** The live RF2O failed for the whole mapping lap 134341 (−0.12 m/s at 0.70 m/s;
   item 7).
   - slam_toolbox built `map_lc_on` on that odometry: a ghost arc near the start and a stretched start corridor.
   - Even from the true seed, AMCL slid up to 0.25 m along the start corridor on that map.
   - With seed errors, 3 of 6 replays converged too late (5.5–6.7 s).
3. Particle injection (recovery_alpha) made it worse in the corridor; the tuned file does not use it.

### Fix

- **Map:** `final/clean/map_clean.yaml`, the C1 EKF rebuild (VESC + gyro + RF2O, from the raw sensors) of the
  clean part of 134341.
  - Its origin **is the 5 Dec start mark** (0, 0, 0).
  - It differs from the final map locally by up to 0.16 m (reference vs reference: median 0.05, p95 0.15 m).
- **Parameters:** `config/real_car/amcl_tuned_20261205.yaml` (new; launch `config:=tuned_20261205`, default
  unchanged).
  - Particles 1000 / 4000 (was 500 / 2000);
  - max_beams 240 (120);
  - update_min_d / a 0.025 m / 0.03 rad (0.05 / 0.05);
  - laser range 0.35–15 m (full);
  - sigma_hit 0.08 (0.10);
  - z_hit / z_rand 0.9 / 0.1 (0.7 / 0.3).
  - Alphas and recovery as in the default file.
  - Its header says it needs a ghost-free map.
- **Seeding:** the tape mark, seed (0, 0, 0), std **0.10 m / 5°**. Procedure below.

### Results

143551 replayed. Error vs the scan-matched reference, no fit. PASS = converged ≤ 3 s (2 s hold < 0.15 m),
RMS ≤ 0.10 m, max ≤ 0.25 m, yaw RMS ≤ 3°.
- Data: `maps_20261205/amcl/amcl_replay_matrix.json`.
- Figure: `amcl_reference_live_tuned_143551.png` (reference vs live vs tuned).

| map | params | seed error | seed std | converged s | RMS m | max m | yaw RMS ° | |
|---|---|---|---|---|---|---|---|---|
| final | live 5 Dec | 0.59 m / 175° | 0.25 / 10 | never | 8.38 | 11.9 | 157 | **FAIL** |
| final | default | 0 | 0.25 / 10 | 0.57 | 0.058 | 0.114 | 1.08 | PASS |
| final | default | ±0.3 m, ±0.21 m + ±20°, ±30° (6 cases) | 0.4 / 20 | 0.57–6.71 | 0.05–0.06 | ≤ 0.15 | ≤ 1.6 | **3 / 6 FAIL** (late) |
| final | tuned | 0 / −0.3 x / +0.3 y / c− | 0.4 / 20 | 0.47 / 0.98 / 6.0 / 6.31 | ≤ 0.06 | ≤ 0.15 | ≤ 0.9 | 2 / 4 FAIL |
| **clean** | default | 0 | 0.25 / 10 | 0.57 | 0.046 | 0.080 | 0.86 | PASS |
| **clean** | **tuned** | 0 | 0.25 / 10 | **0.47** | **0.045** | **0.077** | **0.78** | **PASS** |
| clean | tuned | +0.3 y / −0.3 x / (−0.21, −0.21, −20°) | 0.4 / 20 | 0.47 / 1.48 / 2.36 | ≤ 0.051 | ≤ 0.142 | ≤ 0.78 | PASS 3 / 3 |
| clean | tuned | 0.3 m **and** 20° combined, 8 directions | 0.4 / 20 | 0.47–1.96, one 3.24 | 0.043–0.051 | ≤ 0.15 | ≤ 0.93 | **7 / 8** (−0.3 x, −20°: 3.24 s) |
| clean | default | same 8 | 0.4 / 20 | 0.57–5.1 | ≤ 0.058 | ≤ 0.146 | ≤ 1.23 | 5 / 8 |
| clean | tuned | (0.05, −0.05, 3°) / (−0.10, 0.05, −5°) / 0 | **0.10 / 5** | 0.47 / 0.47 / 0.47 | 0.045 | ≤ 0.075 | ≤ 0.77 | PASS 3 / 3 |

**Verdict:**
- **PASS** from the true seed and from 0.3 m or 20° alone (3 of 3).
- With **0.3 m and 20° at the same time**: 7 of 8 pass. The 8th (−0.3 m along the corridor and −20°) converges in
  3.24 s instead of ≤ 3 s; after that RMS 0.048 m, max 0.15 m.
- So the "≥ 0.3 m / 20°" requirement is met for each error alone and for 7 of 8 combined. Strictly, it is **not
  met in one combined case, by 0.24 s**.
- With the tape-mark procedure (≤ 0.11 m / 5°) and std 0.10 / 5°: converged at the first update, 0.47 s.
- The default parameters also pass from the true seed on the clean map. The map and the seed matter more than the
  tuning; the tuning adds the robustness to seed errors (5/8 → 7/8 combined).
- Nomotion updates (`request_nomotion_update`) did not change anything in the replays: the car stands for one
  AMCL update before it moves. Not used.

### Seeding procedure (in `SESSION_PLAN_2026-12-06.md`, step 3)

1. The car on the **5 Dec start mark, same heading** as the mapping lap. That is (0, 0, 0) of `map_clean.yaml`;
   +x is the direction it drove off. Tape the four wheel contact points.
2. **Then** launch the stack, so the live SLAM starts on the mark too. Car still 3 s.
3. `amcl_shadow.launch.py config:=tuned_20261205 map_yaml:=…/final/clean/map_clean.yaml init_x:=0.0 init_y:=0.0
   init_yaw:=0.0 init_xy_std:=0.10 init_yaw_std_deg:=5.0 record:=…`
4. Before arming: `/amcl_shadow/pose` within 0.05 m of (0, 0), covariance[0] ≈ 0.01.
5. **Never carry the car after step 2.** Carried = relaunch A and F.
6. After the lap: `amcl_compare.py <record> --same-mark`. `frame_check` must be OK.

Why std 0.10 / 5°: pure pursuit refuses to drive while AMCL's xy std > 0.20 m or yaw std > 10°.
- AMCL shrinks its covariance only with motion.
- With 0.25 m / 10°, PP would wait forever at standstill (the 143551 PP replay lost 35 ticks to this at the
  start).
- With 0.10 / 5° no replayed pose was above the limit.

---

## Task 2: Racing path, pure pursuit

- **Path:** `final/path/path_20261205.csv` (x, y, yaw, s, curvature; clean-map frame).
  - Plot `path_20261205.png`; tool `race_path.py` (one command: map + recorded lap → path).
  - 23.045 m, 461 points at 5 cm.
  - |κ| max left 0.238, right **1.242** 1/m (the west hairpin).
  - Clearance to the walls min 0.332 m, mean 1.005 m; 5 points < 0.35 m.
  - Max 0.18 m from the driven lap.
  - **`feasible: False` at the 85 % steering margin**: the hairpin needs κ 1.242 = 99 % of the right lock (1.2525)
    (D-P1).
- **Driver:** `pure_pursuit_driver.py` (new).
  - δ = atan(2 L sin α / Ld); Ld = clamp(0.3 + 0.5 v, 0.6, 1.6) m; clamped left 0.349 / right 0.315.
  - **Publishes only `AckermannDriveStamped` on `/exploration/drive`**, exactly like `reactive_driver.py`. Never
    `/drive`; the mux keeps every gate.
  - Pose = AMCL (`/amcl_shadow/pose`, frame `amcl_map`) composed with odom → base_link: C = P_amcl·O⁻¹ at the
    AMCL stamp, pose = C·O(now).
  - Speed: constant `speed_mps`, or `speed_profile` v = min(v_max, √(a_lat/|κ|)) with accel / brake passes.
  - It stops publishing (the mux then latches STOP in 0.22 s) on:
    - pose > 0.2 s old;
    - AMCL > 1 s old while moving;
    - xy std > 0.20 m or yaw std > 10°;
    - XTE > 0.4 m;
    - heading error > 35°;
    - not AUTO_ACTIVE (speed 0).
- **Mux / supervisor requirements:**
  - **The mux needs no change**: PP is one more `/exploration/drive` publisher; the gates, TTLs (command 0.22 s,
    odom 0.30 s, map 8 s) and `rf2o_publishers == 1` stay. slam_toolbox must keep running for the map TTL.
  - **The supervisor did refuse it** (no `/reactive_driver/status`). Fixed: `auto_supervisor.py --driver
    pure_pursuit` (default reactive, unchanged). PP's status now carries the same `speed_param` / `limits`, so
    the same checks apply. Evidence folders `*_auto_pp_*`.
- **Robustness (sim):**
  - Start 0.3 m left / +15° converges (XTE 0.01 m after 2 m; 1.4 s at the steering clamp at the start).
  - AMCL-like noise 3 cm / 1°: RMS 0.024 / 0.034 m, max 0.074 / 0.084 m at 0.5 / 1.0 m/s.
  - 0.5 s pose dropout: stops publishing after 0.25 s (POSE_STALE) and resumes.
- **Replay on 143551** (tuned AMCL on the clean map, the 5 Dec scans), `pp_replay_143551/pp_replay.png`:
  - PP's steering vs what the reactive driver commanded: correlation 0.77, RMS difference 0.092 rad;
  - the car's line vs the path: XTE RMS 0.064 m, max 0.157 m;
  - 35 ticks not published (AMCL covariance at the start: the old seed std, see above).
  - **At the upper-right corner PP commands the right turn** the reactive driver gave too late.

---

## Task 3: Corner stops

Figure `analysis/corner_stops.png`, data `corner_stops.json`.
- **Where:** 134115 t = 30.8 s, 134341 lap 2 t = 86.7 s, 143551 t = 49.9 s.
  - All three at the **upper-right corner**, all at 0.69–0.70 m/s.
  - Mux `LATCH_STOP_FRONT_SCAN_NOT_CLEAR`, guard `MEASURED_OBSTACLE_IN_SWEPT_PATH`, nearest return 0.95–0.96 m at
    +24…+41°.
- **What happens:**
  1. The island ends at that corner; the lane turns **right**, open space is to the right.
  2. ~1.5 s before the stop the right wall leaves the fit window, so the driver is WALL_LEFT. It holds the left
     wall at 1.0 m and steers **left** (+0.21).
  3. It swings right (−0.29) only ~0.3 s before the stop.
  4. At the stop a steep far wall segment (−64…−69°) is accepted as the right wall: the runs used
     `side_wall_max_angle_deg 75` (default 60) with lane 1.7 / wall distance 1.0. The case flips to WALL_BOTH and
     the target goes **left** again (+0.30). After the guard shift the commanded steering is still left, +0.10…+0.21.
  5. In the sweep at the stop, only right / straight steering passes (−0.315…+0.11): the mux stops.
- **Replay with side 60:** only the last tick changes. **75 is not the cause alone**; the WALL_LEFT phase before it
  is.
- **Fix:**
  1. **Pure pursuit on the map path** (Task 2): the replay commands the right turn there.
  2. For the reactive driver: `side_wall_max_angle_deg` back to 60 (D-R1). No code change made: the driver logic
     is the team's, and its fix (turn toward the open side when the near wall ends) needs a car test.
- **The other stops:** 133415 (t = 97.5 s) and 132806 (47.9 / 86.7 s) are on straights.
  - The driver steered −0.08…−0.10 while the swept path saw only the unknown corridor, then a measured return
    0.91–0.97 m ahead.
  - The third 132806 segment ended with `DISARMED_OR_READY` (operator).

---

## Task 4: Brakes

- `teleop_onset.py --brake-detail` (new option; default output unchanged) on 130058 / 130910 / 132103. Output:
  `analysis/brake/<run>/teleop_brake.md`; plot `analysis/day_brake.png`.

| speed m/s | commanded A | motor current peak / mean A | wheel lock | brake → rest m | v² / 2d → decel m/s² |
|---|---|---|---|---|---|
| 0.51–0.52 | 5 | 3.2–4.8 / 1.5–1.9 | no | 0.163–0.174 | 0.76–0.81 |
| 0.72–0.73 | 5 | 5.1–5.2 / 2.2–2.5 | no | 0.253–0.278 | 0.95–1.04 |
| 0.97–1.04 | 5 | 4.7–5.3 / 3.1–3.3 | no | 0.438–0.451 | 1.08–1.23 |

- **Real vs commanded:** the VESC reaches the commanded 5 A only as a peak. The mean over the stop is 1.5–3.3 A,
  rising with speed.
- Wheel lock: never. The test is "car still moving > 0.15 m/s while the wheel reads 0 for > 0.1 s"; sensorless
  dropout below 2000 ERPM is excluded.
- `BRAKE_TABLE_TEST_PLAN.md`:
  - 1.0 m/s at 5 / 8 / 10 / 12 / 15 A × 3, then 1.5 m/s the same; abort at the first lock.
  - 15 A firmware ceiling.
  - Test files `t1b_converter_teleop_t3_2dec_brake{8,10,12,15}A.yaml` (new).
  - Teleop VESC file for 1.5 m/s with 10 % margin: `vesc_teleop_erpm13880.yaml`; for 12 / 15 A
    `vesc_teleop_erpm13880_brake15.yaml` (brake_max 15).
- **Speed-scheduled brake table in the t1b converter:** parameter `brake_table` = [v, A, v, A, …].
  - Interpolated by the commanded speed before the stop, ≤ 15 A.
  - **Default unset = `brake_current_a` (5 A) at every stop, unchanged.**
  - The 5 A default is unchanged everywhere.
- **Found:** the PS4 runner refuses any `brake_current_a` other than 5.0 (`brake5A`). So 8 / 10 A cannot be tested
  with `brake_current_a:=8.0`: the test plan does every level through `brake_table`.

---

## Task 5: Speed limits for 1.0 / 1.5 m/s

### Limit inventory

| limit | value (default → new option) | file | owner |
|---|---|---|---|
| mux max speed | default 0.35, ceiling **1.5** | `physical_drive_mux.py` MAX_SPEED / MAX_SPEED_CEILING; vehicle_params caps | Zaid / Moatasem |
| mux low-visibility (test) cap | default 0.30; ceiling 0.70 → **1.50** (320f271) | `physical_drive_mux.py` AUTO_LOW_VISIBILITY_MAX_SPEED_CEILING | **Zaid** |
| launch low-visibility cap check | ceiling 0.70 → **1.50** (6b77548) | `real_car_test.launch.py` AUTO_LOW_VISIBILITY_CAP_CEILING | Moatasem |
| mux steering | default 0.10, ceiling 0.40; per side 0.349 / 0.315 at launch | mux + launch | Zaid / Moatasem |
| swept-path guard travel | 0.80 m fixed; option `guard_speed_dependent` = max(0.80, 0.1 v + v²/2 + 0.15) (f577bdf), default off | `physical_path_guard.py` + mux | **Zaid** |
| command / odom / map TTL | 0.22 / 0.30 / 8 s | mux | Zaid |
| supervisor brake gate | free ≤ 0.30; 0.50 m up to 0.70; above: guard travel − 0.15 m (0.65 m at 1.0, 1.275 m at 1.5) (2772601) | `auto_supervisor.py` | Moatasem |
| teleop ceiling | 1.5 (`speed_ceiling_mps`), default 0.3 | `ps4_teleop.yaml`, `run_test.py` TELEOP_SPEED_CEILING, launch | Moatasem |
| driver ceilings | 1.5 (= mux) | `reactive_driver.py`, `pure_pursuit_driver.py` SPEED_CEILING | Moatasem |
| VESC speed clip AUTO | 2780 / 4630 / 6480 ERPM (0.3 / 0.5 / 0.7); **new 9250 (1.0), 13880 (1.5)** | `vesc_t3_erpm*.yaml` | Moatasem |
| VESC speed clip teleop | 12620 (= 1.5 exactly); **new 13880** (1.5 + 10 %) | `vesc_teleop_erpm*.yaml` | Moatasem |
| VESC brake clip | brake_max 10 (all); **new 15** only in `…_brake15.yaml` | VESC yamls | Moatasem |
| converter brake | `brake_current_a` 5 A (≤ 10); `brake_table` ≤ 15, default unset | `t1b_stop_converter.py` | Moatasem |
| VESC firmware | `l_current_min` −15 A; timeout 250 ms / 5 A | VESC Tool (not in git) | Moatasem |
| stopping estimate (teleop log) | v·0.25 + v²/(2·0.9) | `ps4_teleop.yaml` | Moatasem |

### Changes made (all off by default)

- Mux test cap ceiling 0.70 → 1.50 (320f271, **own commit for Zaid**). Launch the same (6b77548).
- New VESC files: `vesc_t3_erpm9250.yaml`, `vesc_t3_erpm13880.yaml`, `vesc_teleop_erpm13880.yaml`,
  `vesc_teleop_erpm13880_brake15.yaml`. Each is a copy of an existing file with only the speed clip (or
  `brake_max`) changed:

```
vesc_t3_erpm6480.yaml -> vesc_t3_erpm9250.yaml:      speed_min -6480.0 -> -9250.0, speed_max 6480.0 -> 9250.0  (+ 3-line header)
vesc_t3_erpm6480.yaml -> vesc_t3_erpm13880.yaml:     speed_min -6480.0 -> -13880.0, speed_max 6480.0 -> 13880.0 (+ header)
vesc_teleop_erpm12620 -> vesc_teleop_erpm13880.yaml: speed_min -12620.0 -> -13880.0, speed_max 12620.0 -> 13880.0 (+ header)
vesc_teleop_erpm13880 -> ..._brake15.yaml:           brake_max 10.0 -> 15.0 (+ header)
```

- Speed-dependent guard option (f577bdf, **Zaid's commit**) and its launch argument (11329ce).
  - **Replayed on all 5 Dec AUTO runs** (extra stop events vs the fixed 0.80 m, same scans and commands):

| run | 1.0 m/s | 1.5 m/s |
|---|---|---|
| 123815 | 0 | 29 |
| 132806 | 0 | 9 |
| 133415 | 0 | 7 |
| 134115 | 0 | 3 |
| 134341 | 0 | 6 |
| 143551 | 0 | 3 |

  - At 1.0 m/s the travel is still 0.80 m (max(0.80, 0.75)): identical.
  - At 1.5 m/s it sweeps 1.43 m along the current steering arc: **57 extra stop events** in 6 runs. These come
    from the reactive driver's arcs into the corners (D-S1).
- Supervisor gate per speed (2772601): **≤ 0.70 m/s unchanged (0.50 m)**; above, the stop must fit in the guard's
  own travel minus 0.15 m.

### What tomorrow must show

- **1.0 m/s:** already met for 5 A by 132103 (0.438 / 0.451 / 0.439 m ≤ 0.65 m from 0.97–1.04 m/s). Plus a clean
  lap at 0.7 with the same driver.
- **1.5 m/s:** 3 L1 stops at 5 A from ≥ 1.45 m/s, each ≤ 1.275 m (expected ~1.0–1.1 m). Plus a clean profile lap at
  v_max 1.0, `guard_speed_dependent:=true`, `vesc_t3_erpm13880.yaml`.

### AUTO launch commands

Full terminal sets in the session plan, step 4.

```bash
# 1.0 m/s (PP constant 1.0, or profile v_max 1.0)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh clean && ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=1.0 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=1.0 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm9250.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=true
# 1.5 m/s (PP profile v_max 1.5 only)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh clean && ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true enable_autonomous_actuation:=true safety_mode:=autonomy max_speed_mps:=1.5 auto_low_visibility_test:=true auto_low_visibility_max_speed_mps:=1.5 max_steer_left_rad:=0.349 max_steer_right_rad:=0.315 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/vesc_t3_erpm13880.yaml converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/t1b_converter_teleop_t3_2dec.yaml odom_source:=ekf guard_speed_dependent:=true
```

---

## Task 6: Corridor degeneracy, slam_toolbox penalty

- **Detector** `scan_degeneracy.py` (new):
  - per scan, normals from 7-beam line fits → I = Σ n nᵀ (base_link);
  - eigenvalues and the weakest direction;
  - **forward-degenerate when fx = I_xx / trace < 0.06 and the weakest axis is within 30° of x**.
  - Report: flag share while moving, RMS of RF2O vs VESC split by the flag, and a plot along the track.
- **EKF input option** `ekf_shadow_inputs.py degeneracy_mode` (`-p degeneracy_mode:=true` or
  `--degeneracy-mode`; launch `ekf_degeneracy_mode:=true`). **Default OFF.**
  - RF2O vx variance × 100 while the latest scan is degenerate; the verdict ages out after 0.3 s.
  - Same in the offline replay (`ekf_map_rebuild.py --degeneracy-mode`).

| recording | moving scans flagged | fx while moving p5 / p50 / p95 | result |
|---|---|---|---|
| hall_loop_20261123_172534 (corridor) | **86 %** (1041 / 1208) | 0.012 / 0.028 / 0.088 | flagged: RF2O − VESC −0.17 m/s; RF2O reads ~0 at 0.25 m/s |
| 20261205_134341 (mapping lap) | **0 %** (0 / 1712; 0 of all 5524 scans) | 0.089 / 0.261 / 0.489 | never degenerate |

- **Corridor test (23 Nov), C1 EKF odometry over the drive:**
  - VESC 9.94 m (reference);
  - RF2O 4.23 m;
  - **C1 default 6.92 m (−30 %)**;
  - **C1 with degeneracy_mode 9.81 m (−1.3 %)**.
- **134341:** no scan was flagged, so the inputs with the option are **identical** to the default. A rebuild would
  reproduce `final/clean` exactly; the `odom_map_compare.py` comparison would compare a map with itself.
  - The day's real odometry failure, the live RF2O at −0.12 m/s through 134341, is **not** degeneracy.
  - Offline RF2O on the same scans reads 0.695 m/s. The live node was stuck after the car was carried at ~20 s.
  - The detector does not catch that; a RF2O-vs-VESC consistency check would (D-E1).
- Plots `analysis/degeneracy/degeneracy_{hall_20261123_172534,20261205_134341}.png`; numbers `summary.json`.

**slam_toolbox `distance_variance_penalty` sweep** (current 0.5 + 1.0, 2.0, 4.0) on the 134341 clean C1 bag:
| penalty | loop closing | lap 2 vs lap 1 median / p95 / max m | lap 1 heading closure deg | lap 1 position closure m | occupied m² | SLAM jumps > 5 cm |
|---|---|---|---|---|---|---|
| **0.5 (current)** | off | 0.048 / 0.121 / 0.149 | −1.27 | 0.040 | 5.43 | 29 |
| **0.5 (current)** | on | 0.021 / 0.106 / 0.136 | −1.27 | 0.040 | **4.24** | 29 |
| 1.0 | off | 0.028 / **0.081** / 0.176 | −1.86 | 0.054 | 4.93 | 31 |
| **1.0** | on | 0.029 / 0.101 / **0.131** | −1.86 | 0.054 | 4.43 | 30 |
| 2.0 | off | 0.044 / 0.118 / 0.159 | −1.34 | 0.040 | 5.41 | 30 |
| 2.0 | on | 0.027 / 0.128 / 0.151 | −1.34 | 0.040 | 4.29 | 32 |
| 4.0 | off | 0.044 / 0.116 / 0.155 | −1.34 | 0.040 | 5.40 | 30 |
| 4.0 | on | 0.028 / 0.127 / 0.146 | −1.34 | 0.040 | 4.34 | 30 |

- How it was measured:
  - Lap overlap: the lap 2 trajectory against lap 1, resampled every 5 cm. Lap 2 is a partial lap of 17.1 m.
  - Heading and position closure: lap 1, start mark against lap end.
  - Occupied m²: the map's occupied area; smaller means thinner walls, i.e. a crisper map.
- **The sweep is flat.** Every value lies within ~2 cm of lap overlap and ~0.6° of closure; the four maps look the
  same (`analysis/slam_dvp/slam_dvp_maps.png`). On this lap the penalty is not what limits the map; the odometry is.
  The clean C1 EKF odometry already fixes it.
- With loop closing on, 1.0 is marginally best on overlap (max 0.131 m, p95 0.101 m). But it has the worst heading
  closure (−1.86°), and 0.5 has the crispest map. 2.0 and 4.0 are identical to each other and no better than 0.5.
- New file `config/real_car/slam_toolbox_dvp1.0.yaml` (only the penalty differs). The default
  `src/f1tenth_bringup/config/slam_toolbox.yaml` stays at 0.5. Results:
  `maps_20261205/analysis/slam_dvp/` (`dvp_eval.json`, the maps and trajectories per value).

---

## Decisions for Moatasem

| id | decision | my recommendation |
|---|---|---|
| D-M1 | Which map for AMCL / PP from now on | `final/clean/map_clean.yaml`, not `final/map_lc_on.yaml` (distorted by the stuck RF2O). The path is already in its frame. |
| D-A1 | Adopt `amcl_tuned_20261205` | Yes for PP; it is 4000 particles × 240 beams. Watch Jetson CPU / `SWEEP_COMPUTE_DEADLINE_EXCEEDED`; if tight, the default params on the clean map also pass from the tape mark. |
| D-A2 | The ≥ 0.3 m **and** 20° combined case fails once (3.24 s vs 3.0 s) | Accept (the procedure keeps the seed within ~0.1 m / 5°), or ask for more tuning. |
| D-P1 | The path's west hairpin needs 99 % of the right lock (κ 1.242 vs 1.2525) | Accept for ≤ 1.0 m/s and watch the first laps; or widen that corner by moving the path (needs the walls further out than the map shows) or reduce the margin requirement. A real fix is a wider track there. |
| D-P2 | PP covariance limit 0.20 m / 10° vs seed std | Seed std 0.10 / 5° (tested). Do not raise the PP limit. |
| D-P3 | `a_lat_mps2` for the profile | Default 1.5 m/s² until the grip test; then ≤ 0.5·μ·g. |
| D-R1 | `side_wall_max_angle_deg` 75 (5 Dec runs) → 60 (default) for the reactive driver | 60; it does not fix the corner alone. |
| D-S1 | 1.5 m/s with the speed-dependent guard: 57 extra stop events on the 5 Dec reactive commands | Run 1.5 only with PP on the path. A path-following guard (sweep along the planned path, not the current arc) is the real fix: Zaid's file, his decision. |
| D-B1 | Brake tests above 5 A | Run the plan. Abort at the first lock. |
| D-B2 | If AUTO should brake with a table: its gate stops must be recorded with that same table | Today AUTO stays at 5 A; table runs are analysed with `--out` so they never feed the 5 A gate. |
| D-B3 | Supervisor gate tolerance 0.05 m/s (stops from ≥ v − 0.05 count) | Keep: 132103's 0.97 m/s stop counts for 1.0. |
| D-E1 | Live RF2O-vs-VESC monitor (5 Dec 134341: RF2O stuck at ~0 for 60 s) | Add a check to `ekf_shadow_inputs` / preflight: \|RF2O vx − VESC vx\| > 0.3 m/s for > 1 s while the VESC reads > 0.3 m/s → WARN + abort-list item. **Built 6 Dec (`6e21821`), WARN only:** `odom_consistency_monitor.py`, terminal G in the session plan. 134341: WARN at 31.2 s (driving from 30.2 s; the carry at 18–25 s has VESC 0, so no WARN there); 143551 and the other 10 runs: no WARN. |
| D-E2 | `degeneracy_mode` on the car | Only after a corridor test with the EKF in the loop; the 23 Nov replay says it fixes the −30 % corridor under-read. |
| D-L1 | Laser yaw: the 5 Dec walls suggest about +1.4° | Box test (5 Dec plan step 8) before changing `lidar.yaw_rad`. |
| D-G1 | Grip | μ from the 3 slides; then `a_lat_mps2` ≤ 0.5·μ·g. |
| D-Z1 | Zaid's review: 320f271 (cap ceiling 1.50), f577bdf (speed-dependent guard) | Send him both; neither is active by default. |
| D-SL1 | slam_toolbox `distance_variance_penalty` 0.5 → 1.0 (`config/real_car/slam_toolbox_dvp1.0.yaml`) | Keep 0.5. The sweep is flat (≤ 2 cm, ≤ 0.6°); 1.0 wins on lap overlap by 5 mm but loses 0.6° of heading closure. Re-test on Thursday's bigger track, where a long straight may matter more. |

---

## 3-minute summary

1. **Day findings:**
   - every AUTO segment ended in a guard stop; 3 of 4 at 0.7 m/s at the same upper-right corner;
   - ~50 % of AUTO needed the low-visibility waiver (gaps p95 ≤ 0.20 m);
   - 5 A brakes are fine to 1.0 m/s (0.45 m, no lock);
   - the live RF2O was stuck at −0.12 m/s through the whole mapping lap;
   - the live AMCL was seeded 0.59 m / 175° wrong.
2. **AMCL:**
   - Cause: wrong seed, plus a map distorted by the stuck RF2O.
   - Fix: clean C1 map + `amcl_tuned_20261205` + tape-mark seed (std 0.10 / 5°).
   - Result:

     | case | result |
     |---|---|
     | true seed | 0.47 s, RMS 0.045, max 0.077, yaw 0.78° **PASS** |
     | 0.3 m or 20° | 3 / 3 PASS |
     | 0.3 m + 20° | 7 / 8 (one 3.24 s) |
     | live 5 Dec | RMS 8.4 m **FAIL** |

   - Verdict: **PASS except one combined case by 0.24 s.**
3. **Pure pursuit:**

   | case | sim lap | XTE max | clamp |
   |---|---|---|---|
   | 0.3 | 76.9 s | 0.025 m | 0 s |
   | 0.5 | 46.2 s | 0.019 m | 0 s |
   | 0.7 | 33.0 s | 0.018 m | 0 s |
   | 1.0 | 23.1 s | 0.025 m | 0 s |
   | profile 1.0 | 23.1 s | 0.025 m | 0 s |
   | profile 1.5 | 15.9 s | 0.033 m | 0 s |

   All PASS. Robustness:
   - start 0.3 m / 15° OK;
   - noise 3 cm / 1°: max 0.084 m;
   - dropout → stops in 0.25 s.

   143551 replay: correlation 0.77, XTE RMS 0.064 m. It turns right at the corner.
4. **Corner stops:** the island ends and the lane turns right.
   - The reactive driver holds the left wall (WALL_LEFT, +0.21), turns right only 0.3 s before.
   - Then a steep far segment (accepted by side 75) flips it to BOTH, steering left.
   - Only right / straight passes → guard stop.
   - Fix: PP on the path; side 60 for the reactive driver.
5. **Brakes, real vs commanded:**
   - commanded 5 A; motor peak 3.2–5.3 A, mean 1.5–3.3 A; decel 0.76 → 1.23 m/s² from 0.5 → 1.0 m/s; no lock.
   - Brake table option in the converter (default off).
   - Test plan 5–15 A at 1.0 / 1.5 m/s.
6. **1.5 m/s:**
   - limits: mux 1.5, test cap ceiling now 1.50, VESC 13880, gate 1.275 m;
   - speed-dependent guard: 0 extra stops at 1.0, **57 extra stop events at 1.5** on the 5 Dec runs → 1.5 only
     with PP.
7. **Corridor detector:**
   - 86 % of moving scans flagged in the 23 Nov corridor, 0 % in 134341;
   - degeneracy_mode fixes the corridor EKF distance (6.92 → 9.81 m vs VESC 9.94);
   - SLAM penalty sweep: flat (0.5 / 1.0 / 2.0 / 4.0 all within ~2 cm lap overlap); 1.0 is marginally best on overlap and is in a new yaml, default 0.5 kept (D-SL1).
8. **For Zaid:** `320f271` (mux low-visibility cap ceiling 0.70 → 1.50) and `f577bdf` (speed-dependent guard
   travel option). Both off by default.
9. **Commits:** 24 on `moatasem/real-car-tests` after `28d1db1`, plus this report:
   - `8796d78` AMCL shadow: config/real_car/amcl_tuned_20261205.yaml + launch config:=tuned_20261205 (default A0 unchanged)
   - `3f8e704` teleop_onset.py --brake-detail: commanded vs motor current, wheel lock, deceleration (default output unchanged)
   - `077122f` race_path.py: racing path (x,y,yaw,s,curvature) from a saved map + a recorded lap, one command
   - `cb93662` pure_pursuit_driver.py: path follower -> /exploration/drive (offline-tested only)
   - `2c5e6b1` t1b_stop_converter: optional speed-scheduled brake_table (default unset = brake_current_a, unchanged)
   - `02a008f` VESC yamls for 1.0 / 1.5 m/s (t3 9250 / 13880, teleop 13880) and the brake-table test (brake_max 15); copies, only speed / brake_max changed
   - `320f271` physical_drive_mux: auto_low_visibility_max_speed_mps ceiling 0.70 -> 1.50 (default 0.30 unchanged) [FOR ZAID'S REVIEW] **[Zaid]**
   - `6b77548` real_car_test.launch.py: auto_low_visibility_max_speed_mps ceiling 0.70 -> 1.50 (= the mux; default empty = 0.30 unchanged)
   - `f577bdf` swept-path guard: optional speed-dependent travel (mux guard_speed_dependent, default false = 0.80 m unchanged) [FOR ZAID'S REVIEW] **[Zaid]**
   - `11329ce` real_car_test.launch.py: guard_speed_dependent:=false|true -> mux (default false = nothing passed, unchanged)
   - `2772601` auto_supervisor: brake gate above 0.70 m/s = speed-dependent guard travel - 0.15 m (0.65 m at 1.0, 1.28 m at 1.5); <= 0.70 unchanged
   - `4624318` scan_degeneracy.py: per-scan normal information matrix, forward-degenerate (corridor) flag + offline report
   - `038b921` ekf_shadow_inputs: degeneracy_mode (default OFF): RF2O vx variance x100 while /scan is forward-degenerate
   - `19b5f09` real_car_test.launch.py: ekf_degeneracy_mode:=false|true -> ekf_shadow_inputs --degeneracy-mode (default false = unchanged)
   - `ebe5c74` pure_pursuit_driver: status carries speed_param / limits / mode (the fields auto_supervisor checks)
   - `99f6313` auto_supervisor: --driver pure_pursuit (default reactive = unchanged)
   - `243a4d9` config: t1b converter test files brake 8/10/12/15 A (= the 2 Dec steering table + brake_table [0, A])
   - `8cb69b7` docs: BRAKE_TABLE_TEST_PLAN.md (1.0 then 1.5 m/s, 5/8/10/12/15 A x 3, abort at the first lock)
   - `c14b335` docs: DAY_ANALYSIS_2026-12-05.md (all 12 runs: AUTO stops, waiver, gaps, clearance, brakes, EKF health)
   - `b2b2499` amcl_compare: --same-mark / --expect-offset frame check (default off = unchanged)
   - `a2a4481` docs: SESSION_PLAN_2026-12-06.md (sync + self-tests, brakes 1.0/1.5, grip, AMCL clean map + seeding, PP 0.3 -> 1.5, evidence)
   - `ae355b0` README: race_path, pure_pursuit_driver, scan_degeneracy, amcl_compare frame check
   - `a00fcbd` slam_toolbox_dvp1.0.yaml: distance_variance_penalty 1.0 option from the 134341 sweep (default 0.5 unchanged)
   - `fd9306d` BRAKE_TABLE_TEST_PLAN: param checks may not block the runner (ros2 param get exits non-zero when brake_table is unset at 5 A)
10. **Decisions:**
    - D-M1 clean map;
    - D-A1/A2 tuned AMCL, one combined case 3.24 s;
    - D-P1 hairpin at 99 % lock;
    - D-P2 seed std 0.10;
    - D-P3/G1 a_lat from grip;
    - D-R1 side 60;
    - D-S1 1.5 only with PP / path guard;
    - D-B1–B3 brakes;
    - D-E1 RF2O monitor;
    - D-E2 degeneracy on the car;
    - D-L1 laser yaw;
    - D-Z1 Zaid review;
    - D-SL1 penalty.
11. **First 5 commands tomorrow** (laptop, then Jetson):
    1. `cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 && unset CYCLONEDDS_URI && git status --short && git log --oneline -1 && git push ftenth@<JETSON_IP>:f1tenth_uj moatasem/real-car-tests:laptop-prep`
    2. `cd ~/Data/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1 && unset CYCLONEDDS_URI && rsync -av ~/Data/real_car_evidence/maps_20261205/final/ ftenth@<JETSON_IP>:f1tenth_hw_evidence/maps_20261205/final/`
    3. `cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && git status --short && git branch --show-current && git merge --ff-only laptop-prep && colcon build --packages-select f1tenth_bringup && source install/setup.bash && git log --oneline -1`
    4. `cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 src/f1tenth_bringup/scripts/physical_drive_mux.py --self-test | tail -2 && python3 tools/real_car_tests/real_car_test.launch.py --self-test | tail -2 && python3 tools/real_car_tests/amcl_shadow.launch.py --self-test | tail -1`
    5. `cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && for t in reactive_driver pure_pursuit_driver auto_supervisor teleop_onset t1b_stop_converter amcl_compare ekf_shadow_inputs scan_degeneracy odom_consistency_monitor driver_replay_grid map_measure run_test; do python3 tools/real_car_tests/$t.py --self-test > /tmp/st_$t.txt 2>&1 && echo "PASS $t" || echo "FAIL $t (see /tmp/st_$t.txt)"; done`
