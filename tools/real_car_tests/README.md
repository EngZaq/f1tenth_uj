# Real-car tests (`tools/real_car_tests/`)

Test tools for the physical car. Owner: Moatasem. Standard values:
`docs/real_car/REAL_CAR_BASELINE_2026-11-14.md`; numbers live only in
`config/real_car/vehicle_params.yaml`; results go to
`~/f1tenth_hw_evidence/real_car_tests/<stamp>_<test>_v<speed>_erpmmax<N>_<armed|disarmed>/` (not committed).

| File | What it does |
|---|---|
| `real_car_test.launch.py` | The one test stack: observe_only (LiDAR, RF2O, SLAM), BMI160 + `base_link -> imu_link`, `vesc_driver` (test yaml), `vesc_to_odom`, one `ackermann_to_vesc` (0.320 / -0.50), mux. **Real VESC: the servo centres as soon as it starts.** |
| `run_test.py` | Keyboard runner over SSH (`teleop_ps4`: PS4 controller on the Jetson as the deadman, 23 Nov eve; stick layout + mux safety_mode teleop 28 Nov). Drives only through the mux inputs (`/manual/drive`, `/joy` button 5, `/control/request_mode`) at 50 Hz; records the bag; zero for >= 1 s after every stop. |
| `analyze.py` | Bag -> `summary.json`, CSVs, plots, `## Analysis` in the folder README. |
| `preflight.sh` | Read-only checks: `clean` before launching, `stack` before the runner. |
| `params.py` | Loads `vehicle_params.yaml`; checks `config/real_car/*.yaml` agree with it. |
| `hall_loop_record.sh` | Hand-push hall loop (23 Nov): checks `/scan` / `/imu/data_raw` / `/odom_rf2o` rates (refuses with the fix), records them + `/tf*` + the VESC / converter topics that exist (zstd) to `~/f1tenth_hw_evidence/hall_loop_<stamp>/`. |
| `teleop_onset.py` | Offline: PS4 teleop brake onset per stop event and L1 stop distance from a `teleop_ps4` run (28 Nov); 5 Dec: stop from the brake command to rest (LiDAR + RF2O), 0.50 m brake gate, projection to 0.7 m/s. 11 Dec: per moving stop (DEADMAN too) wheels from the brake command (`vesc_brake_m`), time to rest (`v x rest_s / 2`), EKF path; `gate_stop_m` = larger of wheels / time to rest when within `--agree-frac` 0.15, else the max of all, flagged (`auto_supervisor` gate uses it; old runs `brake_stop_m`); gate per speed (`brake_gate_limit_m`); `--tape CSV` (wall, tape_m) = error of every measure against the filmed stop. |
| `teleop_stub_test.py` | LAPTOP ONLY: end-to-end PS4 teleop test with a stub VESC (real mux, converter, runner). |
| `hall_loop_map.py` | Offline (laptop): slam_toolbox map from a hall-loop or teleop bag, loop closing off and on, both maps + lap-closure error at the start tape mark. |
| `map_render.py` | Offline: saved map (.yaml/.pgm) as a PNG with the driven path (map -> base_link from the bag /tf) on top, lap closure per runner segment, SLAM correction jumps (`map_render.png` / `.json`). |
| `amcl_shadow.launch.py` | Nav2 AMCL in SHADOW on a saved map (`config/real_car/amcl_shadow_real.yaml`, team model A0): no TF, own frame `amcl_map`, output `/amcl_shadow/pose`; seed pose with covariance; `bag:=` = offline replay (refused in domain 42 / with a car stack). 11 Dec: `record:=` also records `/ekf/odom`. |
| `ekf_map_rebuild.py` | Offline: the run's sensors through the C1 EKF (`ekf_real_shadow_c1`) as odom -> base_link, slam_toolbox loop closing off / on on that, plus `map_compare.png` (live, RF2O off / on from a `hall_loop_map.py --out` folder, EKF off / on) with the lap closure of each. |
| `odom_map_compare.py` | Offline (3 Dec): every odometry source of a run (wheel = VESC + steering table, VESC + gyro = EKF A, RF2O, C1 EKF) and slam_toolbox rebuilds (RF2O / C1 odom, loop closing off / on; reference = RF2O + LC on) compared: position / heading drift, distance and implied ERPM gain, gyro scale, braking, tight turns, C1 NIS, "map drawn by each sensor" (scans projected at each source's pose, same grid), wall thickness / doubled walls / lane width, overlays of runs of the same place (`--group`). Reads a copy of the bag; own ROS domains 60+; refuses while a car stack runs. `--self-test` = synthetic lap. Results: `docs/real_car/MAPS_EKF_ANALYSIS_2026-12-03.md`. |
| `reactive_driver.py` | AUTO driver (2 Dec): wall following (default) or follow-the-gap on `/scan` -> `/exploration/drive` only, 20 Hz, speed only in mux AUTO_ACTIVE (ramped), per-side steering limits, the mux's own swept-path check picks the steering, dead end / walls lost = latched stop. `--replay <run folder>` = what it would have commanded on a recorded run (counts recorded AUTO_ACTIVE scans too); `--self-test` = synthetic scans + closed-loop laps. 5 Dec: `side_wall_max_angle_deg` (default 60), `adaptive_lane` (default false: single-wall offset = half the live lane width). 11 Dec: `compute_on_scan` (13 Dec default false = the 20 Hz timer; true = decide + publish on every scan, the timer = watchdog), `steer_delay_s` (default 0: decide on the scan seen from v x delay ahead), `steer_damping` (default 0: first-order filter, lag = tau). |
| `driver_replay_grid.py` | Offline (5 Dec): reactive-driver parameter cases on recorded runs (each bag read once): walls lost / dead end / far walls per case and run, CANDIDATE = first case clean on every run (Moatasem approves). |
| `amcl_compare.py` | Offline (5 Dec): AMCL shadow pose vs live SLAM / odom from the `amcl_shadow` record bag: rigid fit residual RMS / p95 / max, yaw, jumps, convergence. 6 Dec: `--same-mark` / `--expect-offset` frame check (the rigid fit hid the 5 Dec seed error). 11 Dec: judgement without live SLAM: placement (last standing AMCL pose vs the taped start, 0.15 m / 5 deg), no jump, xy std <= 0.20; drift vs EKF anchored at the motion start (DRIFT CHECK > max(0.30 m, 2 %)), RF2O reported only; slam fits kept as info. 10 Dec 155159: 0.04 m / +3.3 deg, EKF end 0.27 m of 46.5 m, RF2O 2.09 m. |
| `map_measure.py` | Offline (5 Dec): a saved map vs the tape: wall lengths, lane widths between facing walls, point distances; `--tape W#/L#/P#=m`, rule max(0.10 m, 2 %). |
| `auto_supervisor.py` | AUTO deadman (2 Dec; 5 Dec: above 0.30 m/s only after a passed floor brake test at that speed): PS4 R1 held -> `/control/auto_hold` (50 Hz), options = request AUTO, release = brake, controller lost = brake, circle / any laptop key = KILL; refuses unless the mux, driver, converter, caps, ERPM, VESC timeout and PS4 checks pass; records the bag + evidence folder. |
| `ekf_r_nis.py` | Offline (23 Nov eve): measurement R from steady cruise (VESC / RF2O vx) and the NIS of the C1 shadow EKF replay. |
| `race_path.py` | Offline (6 Dec): racing path CSV (x, y, yaw, s, curvature) from a saved map + a recorded lap: periodic spline, clearance push, too-tight corners widened outward, steering-margin check (`feasible`). 11 Dec: `--method fit` (default; `push` = 6 Dec loop): smallest move from the driven lap inside the corridor (>= `--clear-m` 0.45 from walls, <= `--max-move-m` 0.6 from the lap), curvature held at 95 % of the 85 % limit; specks (<= `--speck-cells` 8) ignored and listed; CSV adds `wall_left_m`, `wall_right_m` (first five columns unchanged); summary `worst` (side, s, % of lock), `kappa_lap_smoothed`, `blocked_points`. 10 Dec line: 106 % -> 81 % right lock, move 0.08 m. |
| `pure_pursuit_driver.py` | AUTO driver (6 Dec, offline-tested only): follows a `race_path.py` CSV with the AMCL shadow pose x odom -> `/exploration/drive` only (like `reactive_driver.py`); constant speed or curvature speed profile; stops publishing on a stale / uncertain pose, XTE or heading error. `--sim` kinematic tests, `--replay` on a recorded run + AMCL record. Supervisor: `auto_supervisor.py --driver pure_pursuit`. 10 Dec: AMCL pose TRANSIENT_LOCAL, AMCL age from the motion start (`amcl_age_from_motion_start`, default true); replay `--no-refresh`, `--param k=v`. 11 Dec: `steer_delay_s` (default 0: steer from the pose projected v x delay ahead; XTE / heading checks stay on the measured pose). 11 Dec: `--replay` adds `xte_moving` (XTE from v >= 0.9 x the run's commanded speed: no standing start); `session.sh judge` judges on it and prints both. 16 Dec: `controller` (default `pp` = unchanged): `mpc` = the AI project's delay-aware MPC steers (`mpc_core.py`, vendored from the sim repo, sha in `MPC_CORE_SOURCE`), `mpc_shadow` = PP steers and the MPC only computes (`steer_mpc` in the status); speed, stop checks, mux and guard stay PP's. Car steps: see "MPC on the car" below. |
| `steer_delay.py` | Offline (11 Dec): steering delay of a run: cross-correlation of the servo command (T3 table -> curvature) and of `/exploration/drive` with the measured curvature (gyro / `/ekf/odom` yaw rate / v) while v > 0.3 m/s. Reads only those topics (sqlite); a zstd bag is unpacked as a temp copy. 10 Dec: drive -> yaw 0.19 s (151120 reactive), 0.26 s (155250 PP); gyro z axis is inverted in `/imu/data_raw`. |
| `session.sh` | Jetson (10 Dec): one command per phase: `clean`, `map <v>`, `race <v> [map_dir]`, `brake <v> <A> [ramp]`, `judge`, `run "<note>"` (the supervisor / runner, terminal 2), `logs`, `status`, `stop`; exact 6 Dec launch lines (`--self-test`), tmux windows or per-component logs, `print <phase>` shows the commands only. 11 Dec: `race` runs without live SLAM (`slam:=false`; `map_republisher.py` puts the saved map on `/map` for the mux's 8 s gate) and is refused unless `nvpmodel -q` = 25 W and jetson_clocks is applied (read-only; prints `sudo nvpmodel -m <id>` / `sudo jetson_clocks`); `race <v> --profile` = PP speed profile (v_max = v, a_lat 1.5), minimum speed printed; `ftg-shadow <v> [run]` = Ahmad's ftg as node `ftg_shadow` -> `/drive_shadow` + bag `<run>/ftg_shadow`, refused if `/exploration/drive` gains a publisher or the node lists foreign topics. `judge` waits for `metadata.yaml` and the recorder's exit before amcl_compare / the PP replay (skips with a message after 90 s). |
| `map_republisher.py` | Jetson (11 Dec): the saved map (`map_clean.yaml`, map_server trinary rules, sha256 stamp checked) on `/map` every 2 s, TRANSIENT_LOCAL, frame `amcl_map`: the race phase's map source instead of live SLAM (the mux only checks `/map` freshness, MAP_TTL 8 s). Refuses when `/map` already has a publisher. |
| `build_map.sh` | Laptop (10 Dec): mapping lap -> map + racing path on the Jetson: rsync (134341 excluded), offline C1 EKF + slam_toolbox loop closing on, `map_checks.py`, `race_path.py --start-pose 0 0 0` (flags clearance < 0.40 m, curvature > 85 % lock), copy to `maps_<tag>/final`; timing per step. 11 Dec: an infeasible line prints INFEASIBLE (side, s, % of lock), is renamed `INFEASIBLE_path_<tag>.csv` and exits 3 before any copy; `--self-test`. Specks (<= 8 cells) removed from `map_clean.pgm` before the checks / line (count + places printed), `map_clean.sha256` written, copied and checked on the Jetson (`sha256sum -c`); BatchMode ssh (missing key -> `ssh-keygen` / `ssh-copy-id` printed); `zstd -t` on every copied `.zstd`; rsync failures caught (PIPESTATUS). |
| `map_checks.py` | Offline (10 Dec): origin = start pose, lap closure, wall thickness / doubled-wall candidates (info), point-to-plane ICP against a reference map. 11 Dec: `--despeck N` (occupied blobs <= N cells set free in the PGM before the checks; list in the output), `--stamp` (`<pgm stem>.sha256`, sha256sum format). |
| `scan_degeneracy.py` | Offline (6 Dec): per-scan normal information matrix, forward-degenerate (corridor) flag, report along the track; used by `ekf_shadow_inputs.py degeneracy_mode` (default off). |
| `odom_consistency_monitor.py` | Live, **WARN only** (6 Dec, D-E1): \|RF2O vx − VESC vx\| > 0.3 m/s for > 1 s while VESC vx > 0.3 m/s (or RF2O silent) → one WARN per event; status `/odom_consistency/status` (JSON). Reads `/odom_rf2o`, `/odom_vesc_observe` only; nothing reads its status. `--log FILE.jsonl`, `--bag DIR` (offline, same logic), `--self-test` (also replays 134341 / 143551 when present). |

## MPC on the car (16 Dec, opt-in, `pure_pursuit_driver.py -p controller:=...`)
What it changes: only the steering. It plans 1.2 s ahead on this car's single-track model, accounts for the
steering delay (`mpc_delay_s` 0.25), the servo lag (`mpc_tau_s` 0.11, fitted on the 13 Dec bags), learns the
steering offset from the gyro (`yaw_rate_topic` `/ekf_shadow/in/imu`, status `mpc_offset_rad`) and predicts a late
pose forward. Everything else is Pure Pursuit's (speed / profile, ramp, every stop check, `/pure_pursuit/status`,
`auto_supervisor.py --driver pure_pursuit`). Offline: `python3 pure_pursuit_driver.py --self-test` (PASS 16 Dec
line); sim repo `python3 tools/ai_racing_line/mpc.py car` (PP vs MPC on the car model, 1.5-3.0 m/s).
Step-by-step commands and terminals: `MPC_CAR_TESTS.md`; after each run `mpc_analyze.py --latest` says GO / NO-GO
and prints the next command. Order on the car, one step at a time, same line and session as a PP run:
1. `-p controller:=mpc_shadow` at the last PP speed that passed: PP drives; bag the run. Check in the status:
   `steer_mpc` close to `steer_pp` on straights, `mpc_offset_rad` steady (it is the drift: 0.02-0.04 rad expected).
2. `-p controller:=mpc` at 1.0 m/s, then 1.5 and 2.0 (mux cap = the driver's speed as always).
3. Only if 2 passed cleanly: `max_xte_m` 0.5, then higher speeds (needs the mux ceiling raised; not in this change).
Before step 2 run `steer_delay.py --stages` on a PP bag: if the total command -> yaw delay is far from 0.25 s, set
`mpc_delay_s` to it (the MPC is robust for 0.10-0.30 s in the sim when set to 0.25).

## Rules

- The operator starts every launch and every runner. The battery disconnect / kill switch is
  the stop; the mux and the runner are not emergency stops.
- One stack at a time. `preflight.sh clean` before launching, `preflight.sh stack` before the runner.
- Nothing else may publish `/manual/drive`, `/joy`, `/control/request_mode` (the runner refuses),
  nor `/commands/motor/brake|current|duty_cycle|position`.
- Nothing here subscribes to `/drive`, `/drive_calibrated` or `/commands/*` either, not even the bag:
  the mux counts subscribers and latches `ACTUATOR_GRAPH_OWNERSHIP_FAULT` (dry run 14 Nov).
  The sent ERPM comes from the vesc_driver `VESC_SPEED_AUDIT` log (teammates' uncommitted audit
  build), which the runner copies to `vesc_speed_audit.log`; else from the mux output in `/control/status`.
- `preflight.sh stack` allows one duplicate node name: `/rf2o_laser_odometry` x2 from a single rf2o
  process (F-14, inner node inside rf2o). Any other duplicate fails.
- Caps are raised only by launch arguments (`max_speed_mps`, `max_steer_rad`, `vesc_yaml`), per approved step.
- Do not use `src/f1tenth_bringup/launch/vesc.launch.py`: it loads `config/vesc.yaml`
  (`brake_max 200000` A, `current_max 100` A) with no remapping.

## Keys (SSH terminal, no Enter)

`n` arm (SPACE released) · hold `SPACE` drive (teleop: `w` / `a` / `d` too) · `s` skip (idle) · `q` quit (idle) · `m` placement (ground).
**KILL** (20 Nov): while arming, armed, driving or stopping, ANY key but SPACE sends zero at once (same
path as a SPACE release: mux STOP -> converter brake), prints `*** KILL ***` and latches: nothing drives
until SPACE is released and `n` pressed. `q` there kills, then the runner ends. KILL stops never count.
Not faster than a SPACE release and not an emergency stop. SPACE is a deadman from
terminal auto-repeat: 0.7 s grace after the first press, then 0.25 s between repeats. If your
terminal's repeat delay is longer than 0.7 s the run stops at once: shorten it locally.

## Session

```bash
# terminal A
~/f1tenth_uj/tools/real_car_tests/preflight.sh clean
ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=false
# terminal B
~/f1tenth_uj/tools/real_car_tests/preflight.sh stack
python3 ~/f1tenth_uj/tools/real_car_tests/run_test.py --test dry_run
python3 ~/f1tenth_uj/tools/real_car_tests/analyze.py <results folder printed by the runner>
```

## 23 Nov: --fast, auto-live, zstd bags, teleop, hall loop

- **`--fast`** (any profile): no T3 clear-disk / visibility refusal at `n` (the clearance is not even computed; look
  at the disk yourself), no T3 0.3-before-0.5 gate, no `--t1-passed-confirmed`, hands-off 0.5 s (T3 gyro bias =
  mean of the last 0.5 s; T5b still reference 0.5 s). Kept: SPACE release = zero -> brake 5 A, the brake converter
  and stop-method check, mux / profile speed and steer caps, IMU freeze / stale refusal, VESC telemetry / fault,
  `vesc_driver` speed_max, the T1 step gate (0.5 -> 1.0 -> 1.5), the T3 geofence and turn check, the mux
  low-visibility T3-only rule. `run_info.json` has `"fast": true`.
- **Auto-live:** mux `real_actuation_enabled` true and no `--live` -> live mode on with one line. `--live` with a
  disarmed mux, and an armed mux with `dry_run`, still refuse.
- **Bags** are recorded with `--compression-mode file --compression-format zstd` (`bag_0.db3.zstd`).
  `analyze.read_bag` (all analysis scripts) picks the compression reader from `metadata.yaml` and removes the
  `.db3` Humble decompresses next to it; `ros2 bag play` reads them directly.
- **Converter parameters** (22 Nov bug): rclpy Humble answers a GetParameters batch with an EMPTY list when one
  name is declared but unset, so gain mode (no steering table) read as `{}`. The runner now asks per name after a
  short answer (unset tables = None = gain mode) and names any missing required parameter.
- **`teleop`** (hall-loop mapping drive): `run_test.py --test teleop --speed 0.3|0.5 --fast`, stack with the
  steering TABLE (`converter_params_file:=.../t1b_converter_t3_table.yaml`), `max_steer_rad:=0.28` (0.25 with the
  1 Dec table) and
  `vesc_t3_erpm<N>.yaml` (servo clip 0.10-0.68; the runner checks all three). Keys: HOLD `w` or SPACE = straight,
  `a` = left, `d` = right; change key by pressing the new one BEFORE releasing the old one (the terminal repeats
  only the last key; a key change restarts the 0.7 s first-press window); release all = zero -> mux STOP ->
  brake 5 A; `n` re-arms (one segment per arm); any other key = KILL; `q` (idle) ends. Steering moves at 0.7 rad/s
  to +/-0.28 rad and back to the centre. No runner brake point or straight-length fit: the mux 0.80 m front gate is
  the obstacle backstop. The runner bag is the hall-loop recording (`hall_loop_map.py <run folder>`).
- **Hall loop by hand** (fallback): `observe_only.launch.py enable_vesc:=true` + `f1tenth_imu imu.launch.py`
  (observe_only does not start the IMU), then `hall_loop_record.sh`.

## 23 Nov eve: PS4 teleop, IMU tilt, EKF noise check

- **`teleop_ps4`** (`run_test.py --test teleop_ps4 --speed 0.3 --fast`): same stack, limits and checks as `teleop`,
  but the deadman is **R1 on a PS4 controller connected to the JETSON** (`joy_node` remapped to `/ps4/joy`; no
  network in the deadman loop). The runner stays the only `/joy` + `/manual/drive` publisher to the mux (a joy_node
  left on `/joy` is refused: `/joy publishers [...]`). Refusals before the run folder: not exactly one `/ps4/joy`
  publisher, `sticky_buttons` not false, controller check failed. **Controller check** (each run, 3 steps, 30 s
  each): hands off 1.5 s (`/ps4/joy` max gap <= 0.10 s: `autorepeat_rate:=50.0`), push the LEFT stick fully left
  (the axis that moves >= 0.8 from rest becomes the steering axis, sign so that left = +; triggers ignored), press
  and release R1 (confirms `ps4.deadman_button`). Buttons (`vehicle_params.yaml ps4`): **options = arm**, **hold
  R1 = drive** at `--speed`, **left stick = steering** (proportional, deadzone 0.10, 0.7 rad/s, +/-0.28 rad table),
  **release R1 = zero -> mux STOP -> brake 5 A**, **cross / circle / square = KILL** (latched until options),
  triangle = `m` (idle). Laptop keys: `n` / `m` / `q`; while armed EVERY key (SPACE too) is a KILL. `/ps4/joy`
  older than 0.20 s (Bluetooth drop) = `PS4_STALE` -> zero, and arming is refused. Bag + `ps4_events.csv` +
  `ps4_msg_gaps` in `runner_summary.json`. Laptop test 23 Nov eve (real mux + t1b converter, stub VESC, synthetic
  `/ps4/joy`): release / circle KILL / joy silent 0.21 s / laptop SPACE -> brake 5 A at the stub 30-70 ms later,
  R1 held at arm refused, joy_node on `/joy` refused.
- **IMU yaw rate** (`ekf_shadow_inputs.YAW_MODE 'tilt'`): gyro (3-axis bias removed) projected on the still gravity
  direction; `-gz` alone reads 0.987 x the yaw rate on the 9.2 deg tilted mount. `ekf_shadow_replay.py --yaw gz`
  replays the old input. `R_IMU_WZ` 1.2e-3 (applied). Test-launch TF `base_link -> imu_link` from
  `vehicle_params.yaml`: roll 0.0497, pitch 3.2935 (pi + 8.7 deg), yaw 0.
- **`ekf_r_nis.py`**: `--r <run folders>` measurement noise from steady cruise (VESC vx, RF2O vx, their
  difference); `--nis <run folders>` C1 replay with the filter covariance -> NIS per input channel.

## 28 Nov: PS4 stick layout, mux safety_mode teleop, controller-loss protection

- **Mux `safety_mode`** (launch `safety_mode:=autonomy|teleop`, default autonomy = unchanged). Teleop (PS4 only, approved
  by Moatasem): MANUAL front-visibility and 0.80 m obstacle gates warn only (`/control/status` `teleop_warn`,
  `teleop_warn_front_unknown`, `teleop_warn_obstacle_near`; runner `WARN` / `WARN_CLEAR` events); kept: arming,
  ownership, caps, `/joy` deadman, mux-side `/ps4/joy` stale / stamp / R1 / 1-publisher check. Arms only on
  `MANUAL_PS4` (runner sends it when the mux reports teleop); a plain `MANUAL` and AUTO are refused. The launch refuses
  teleop together with `manual_min_front_valid` < 0.75 / `t3_low_visibility` (teleop replaces them for the PS4), and
  without `converter:=t1b stop_method:=brake`; empty `max_speed_mps` = 0.3 in teleop.
- **`teleop_ps4` layout** from `config/real_car/ps4_teleop.yaml` (no index in the code): R1 held = deadman, right stick Y
  = speed (`--throttle-mode fixed|proportional`, default fixed: > 20 % = `--speed`; proportional: 0.10..1.0 ->
  0..`--speed`, < 0.15 m/s = stop), centre / down = brake, left stick X = steer +/-0.28 rad, L1 held = brake (stays
  armed), no jump start (stick through the centre after arm, L1, any non-centre stop; flicks between ticks counted
  from every `/ps4/joy` message), circle = KILL. Controller check (4 steps) verifies the configured axes / signs and
  R1 / L1 / circle, and names the index it saw on a mismatch. Ramp 0.5 m/s^2 on increases, stops immediate.
- **Controller loss:** `/ps4/joy` > 0.20 s, header stamp > 0.25 s / zero / future, or the Bluetooth **link heartbeat**
  (`LinkWatch`, DS4 "Motion Sensors" evdev device, > 0.20 s or removed; on the Jetson's hid-generic the controller's
  hidraw, > 0.10 s: "PS4 hidraw heartbeat" below) = deadman released (`CONTROLLER_LOST`). Needed
  because joy_node's autorepeat re-publishes the last state (R1 held) with fresh stamps after a link drop. joy_node
  must run `autorepeat_rate 50`, `deadzone 0.0`, `sticky_buttons false` (precheck).
- **Speed:** `--speed` 0.15..1.5 (default 0.3; 1.6 refused), equal to the mux cap; vesc_driver `speed_max` must reach it
  (`config/real_car/vesc_teleop_erpm12620.yaml`); > 1.0 only after an analysed 1.0 m/s L1 stop (`teleop_brake_gate`).
  Start-up line: safety_mode, throttle_mode, speed, brake current, VESC yaml (matched by parameters), stopping
  estimate v*0.25 + v^2/(2*0.9) ("braking floor-verified only at 0.5 m/s").
- **Events** (`runner_events.csv`): START, ARMED, DEADMAN_RELEASED, BRAKE_BUTTON (pressed / released), STICK_STOP,
  NO_JUMP_START, KILL, CONTROLLER_LOST (with `last_joy_wall` / `last_link_wall`), CONTROLLER_OK, WARN, WARN_CLEAR.
- **`teleop_onset.py <run>`**: brake onset per stop event from the bag (converter STOP_BRAKE), CONTROLLER_LOST verdict
  (< 0.3 s PASS, >= 0.5 s use USB), L1 stop distance (VESC, LiDAR, estimate). hidraw heartbeat run (`run_info.json`):
  every CONTROLLER_LOST row is referenced to the last hidraw report (joy_node's autorepeat continues after the loss).
- **`teleop_stub_test.py --work <dir>`** (LAPTOP ONLY, refuses with a VESC device / domain 42 / no localhost-only):
  real mux + converter + runner (pty), stub VESC, fake joy_node / LiDAR / IMU; phase A teleop, phase B autonomy.
  `--converter-table <yaml>` picks the converter steering table (default the T3 table).
- **Provisional teleop steering table (28 Nov):** `config/real_car/t1b_converter_teleop_provisional.yaml`, linear, NOT
  ground-checked (linkage play ~2 deg, fix 29 Nov; T3 not redone): `servo_offset` override 0.36 (straight), left
  (0, 0.36) -> (0.28, 0.10), right (0, 0.36) -> (-0.28, 0.68) = the full driving clip; `vesc_teleop_erpm12620.yaml`
  clips at 0.10-0.68, so both ends pass. Teleop / mapping at <= 0.5 m/s only; replaced by a new T3 table after the fix.
- **1 Dec T2 steering table:** `config/real_car/t1b_converter_teleop_t2_1dec.yaml` (new linkage, servo 7.4 V; T2
  `20261201_162036_t2_servo_sweep`): `servo_offset` 0.34, left (0, 0.34) -> (0.25, 0.10), right (0, 0.34) ->
  (-0.28, 0.56); linear, not ground-checked, replaced by T3. Launch with **`max_steer_rad:=0.25`**. Steer cap rule
  (1 Dec, every converter table): the runner refuses a mux `max_steer_rad` above the table's smaller end (here the
  left end 0.25; the T3 table 0.28), and teleop / teleop_ps4 steer +/- min(0.28, that end) with the cap equal to it.

### PS4 hidraw heartbeat (28 Nov, Bluetooth on the Jetson)

The Jetson kernel has no `hid_sony` / `hid_playstation`: the DS4 (054C:09CC) runs on hid-generic = `js0` + one event
device + `/dev/hidrawN`, no "Motion Sensors" device. The runner then uses **hidraw as the link heartbeat** (Motion
Sensors stays first when it exists):

- The node is found via sysfs: the gamepad's `S: Sysfs=` (`/proc/bus/input/devices`) is
  `.../0005:054C:09CC.xxxx/input/inputN`; that HID device's `hidraw/` names its one `hidrawM`. Never a guessed hidraw0.
  More than one Sony gamepad = refused.
- Opened **read-only**, never written, no ioctl / feature report: the controller stays in reduced mode 0x01 (10-byte
  reports), joy_node (evdev) is unaffected. Report length / id counts go to `runner_summary.json` `ps4_link.reports`.
- No report for `hidraw_ttl_s` 0.20 s (0.10 s until 26 Dec) = `PS4_LINK_LOST` = `CONTROLLER_LOST` -> brake. Controller check 1/4 (hands off
  1.5 s) refuses < `hidraw_min_rate_hz` 50 reports/s (measured 28 Nov: 198/s).
- Source in the START line (`heartbeat=hidraw:/dev/hidrawM ttl=0.10s rate=198Hz`) and `run_info.json`
  (`teleop_ps4.heartbeat`, `ps4.link`).
- **Permissions:** install `config/real_car/udev/99-ds4-hidraw.rules` once (read-only for group ftenth, mode 0640):

  ```bash
  sudo install -m 0644 config/real_car/udev/99-ds4-hidraw.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules
  sudo udevadm trigger --action=add --subsystem-match=hidraw   # or reconnect the controller
  ls -l /dev/hidraw*                                           # crw-r----- 1 root ftenth
  ```

  Never make it writable: SDL 2.0.20 in joy_node opens hidraw read-write for HIDAPI and would take the controller over
  (other button order, report mode switched). The runner **refuses a hidraw the user can write**.
- **Stand test** (wheels in the air; launch, joy_node and runner exactly as SESSION_HANDOFF step b; ask first, car ON
  THE STAND): check 1/4 prints `hidraw heartbeat N reports/s at rest`; START line `heartbeat=hidraw:...`.
  (h1) options, R1 held, stick centred, controller still 30 s -> no `CONTROLLER_LOST`. (h2) options, R1, stick up
  (wheels spin at 0.3 m/s), switch the controller off (hold PS 10 s) -> `CONTROLLER_LOST` (`PS4_LINK_LOST`) -> brake.
  `q`, then `teleop_onset.py <run>`: the CONTROLLER_LOST row (reference "last hidraw report") PASS < 0.3 s.
  `runner_summary.json` `ps4_link`: `max_gap_s` (Bluetooth pauses; near 0.10 s = propose a new TTL with the numbers,
  never changed silently) and `reports` (expect only `10 bytes id 0x01`).

## T1: stop behaviour on the stand (F-01)

One run per speed step, each with its own caps: mux `max_speed_mps:=<step>` and
`vesc_yaml:=config/real_car/vesc_test_erpm<N>.yaml` (0.5 -> 4630, 1.0 -> 9255, 1.5 -> 13883 ERPM).
`run_test.py` refuses a run whose mux cap or `speed_max` does not match the step, and refuses step
N+1 until an analysed, armed run of step N has >= 5 stops, none rebounding > 300 ERPM, VESC fault 0
(`step_gate`). Run `analyze.py` on every T1 folder: the gate reads its `summary.json`.

T1b (stop-method comparison) uses `converter:=t1b stop_method:=speed0|brake|current0`
(`brake_current_a`, `brake_hold_s`) with `vesc_t1b_erpm4630.yaml` (brake_max 10 A) and
`run_test.py --test t1b_stop`. The step gate is per stop method.

Before T1b: fill in `docs/real_car/T1_VESC_TOOL_CHECKLIST.md`.

## T4: straight line on the ground (`t4_straight`, 20 Nov)

Steer 0 toward a wall, brake 5 A, 3 counted repeats (up to 2 extra attempts), step 0.5 m/s only.
Stack: `converter:=t1b stop_method:=brake brake_current_a:=5.0 max_speed_mps:=0.5`,
`vesc_t1b_erpm4630.yaml`, mux steer cap at its default 0.10 (the runner refuses another method or
steer cap). Runner: `run_test.py --test t4_straight --speed 0.5 --t1-passed-confirmed [--live]`.

- **Brake point** (LiDAR range from the laser, `vehicle_params.yaml t4`): max(mux gate 0.80 +
  guard 0.10, bumper 0.09 + v x reaction 0.20 s + v^2/(2 x 1.0) + margin 0.5) = **0.90 m at 0.5 m/s**.
  The runner sends zero there; the mux 0.80 m gate is only the backstop.
- **Brake trigger and arm window use the front median (+/-3 deg) only** (20 Nov, narrow floor): a side
  object never brakes the runner early. A side object closer than 0.80 m in the mux +/-20 deg sector
  makes the **mux** latch STOP -> zero on `/drive` -> converter brake 5 A (same brake; the repeat ends
  `MUX_LEFT_MANUAL_MODE` and does not count). Lane width: see the handoff (T4).
- **Arm** only with the front range in **2.15..3.90 m** (ramp 0.25 + steady 1.0 + brake point; max = brake
  point + 3.0 m), |ERPM| < 100 and nothing within 0.90 m in the mux sector (`MUX_SECTOR_OBJECT`).
  `m` prints the placement readout (front, window, mux nearest, side walls).
- Drives until the brake point (no fixed time); time limit = expected time + 1 s. `FRONT_RANGE_LOST`
  stops at once. Only `BRAKE_POINT` stops count; SPACE release still brakes but does not count.

**IMU guard (F-18, 20 Nov):** the runner refuses to arm on `IMU_FROZEN` (> 50 % identical consecutive
`/imu/data_raw` samples in the last 1 s) or `IMU_STALE`, and logs every IMU status change to
`runner_events.csv` (a freeze while driving does not stop the run: the IMU is not in the control loop).
`preflight.sh stack` checks 2 s with the same rule. Recovery: restart the stack. 0 publishers on
`/imu/data_raw` (21 Nov: the bmi160 node exits if the car moves during its start-up gyro calibration) ->
`IMU_STALE(IMU node not running: restart the stack and keep the car still for 10 s)`.

## T3: constant-steering circles on the ground (`t3_circle`, prepared 21 Nov)

Hall checklist, commands and decisions: `docs/real_car/T3_HALL_CHECKLIST.md`. Values: `vehicle_params.yaml t3`.
Stack: as T4 plus `max_steer_rad:=0.33`, `vesc_t3_erpm4630.yaml` (or `2780` for 0.3 m/s; servo clip 0.10-0.68)
and `converter_params_file:=config/real_car/t1b_converter_t3_t2gain.yaml` (T2 per-side gains -0.874 / -1.062,
centre 0.335; the converter now clamps its servo output to 0.10-0.68). Runner:
`run_test.py --test t3_circle --speed 0.5 (--steer <+/-rad> | --full-lock left|right) --t1-passed-confirmed [--live]`.

- **Commands (21 Nov evening):** `--steer` within the per-side limits +0.05..+0.27 / -0.05..-0.325 rad (the
  first angles that reach the servo clips 0.10 / 0.68); `--full-lock left|right` commands exactly that limit,
  so the converter clamp sends the clip itself (real minimum radius). Full lock geometry and turn check use the
  T2 angle at the clip (`steering.max_left_rad` / `max_right_rad`).
- **Pre-run refusals:** mux steer cap > `t3.mux_cap_max_rad` 0.33, converter gains not the T3 values, a
  `--steer` servo the converter would clamp (e.g. +0.27 -> 0.099: use `--full-lock`), a full lock that is
  not exactly at the clip, or a servo outside the vesc_driver clip (a T4 yaml).
- **VESC timeout fallback:** without a passed `vesc_timeout_check` (`timeout_check.json`, see below) the clear
  disk grows by `t3.fallback_extra_m` (1 m radius) and, live, 0.5 m/s needs a counted (`TURNS_DONE`) 0.3 m/s
  run of the same command (`--steer` value or `--full-lock` side) first.
- **Clear disk:** circles from the same start and heading are nested, so one disk around the largest plausible
  circle (1.25 x L / tan(steer); smallest 0.8 x) + body corner + 0.30 m covers them all: +/-0.18 rad 4.42 m,
  +0.26 3.31 m, -0.31 2.91 m, full lock 2.98 / 2.84 m diameter (fallback: +2 m each). Arm refused if any LiDAR return (car body excluded) is inside it.
- **Mux visibility:** arm refused if, for any heading of the circle, the +/-20 deg window has fewer finite returns
  than the mux `manual_min_front_valid` + 0.05. The mux gate itself is unchanged and stays the backstop.
  22 Nov: beams outside the LiDAR field of view (`lidar.fov_min/max_deg`, 270 deg, rear blind) and beams with a
  `lidar.self_mask` return are unknown; only headings whose whole window lies inside the fov are predicted
  (the `m` line shows how many). The clearance check ignores `self_mask` returns (own XT60 leads, < 0.30 m)
  and cannot see behind the car: the operator checks that part by eye.
- **Low-visibility mode (22 Nov, T3 ONLY):** launch `t3_low_visibility:=true` passes Zaid's mux option
  `manual_allow_reduced_visibility:=true` + `manual_min_front_valid` `t3.low_visibility_manual_min_front_valid`
  (0.35); AUTO and the 0.80 m gate unchanged. The runner follows the mux threshold from its status (+0.05),
  shows `LOW-VISIBILITY MODE ACTIVE` in the `m` line, refuses the mode for any test but `t3_circle` or without a
  passed `vesc_timeout_check`, and requires a counted 0.3 m/s run of the same command before 0.5 m/s.
- **Steering table (22 Nov):** the runner accepts a converter with `steer_table_left/right`
  (`t1b_converter_t3_table.yaml`) as well as the T3 gains, for `t3_circle` and `t4_straight` (validated with the
  converter's own `parse_steer_table`; recorded in `run_info.json`). With a table: `--steer` within the table end
  (+/-0.28), `--full-lock` = the table end point (also the expected angle for the clear disk). The `m` line ends
  with the converter's `steer_mode` from `/t1b_stop_converter/status`. `t3_analyze.py` then shows "delta table"
  (the table's angle at the servo sent; the table end for full lock) instead of "delta T2".
- `lidar_self_mask.py <folder>` (22 Nov): field of view and self-return sectors from a still recording, as a
  yaml snippet (writes nothing).
- **Drive stops:** `TURNS_DONE` (gyro heading = 2 turns, bias from the 1 s before the start; the only counted
  stop), `TURNS_RF2O_BACKUP`, `GEOFENCE` (RF2O base_link > 0.20 m outside the largest circle), `TURN_CHECK_FAILED`
  (after 2 s the 0.5 s mean yaw rate must have the commanded sign and >= 30 % of v tan(steer) / L),
  `CIRCLE_RF2O_STALE` (> 0.3 s), `CIRCLE_IMU_PROBLEM`, `HARD_TIME_LIMIT`, plus SPACE / KILL / mux as in T4.
  Brake 5 A (t1b converter). `m` prints the clear disk, clearance, visibility and RF2O state.

`t3_analyze.py <t3 folder> [...] [--shadow <ekf_shadow_live>] [--t2 <T2 folder>]`: per run yaw rate (gyro, gyro /
RF2O), v (C1 EKF / RF2O / VESC), R = v / yaw rate and Kasa circle fits (RF2O, EKF paths), real angle atan(L / R)
vs command and vs the T2 per-side fit at the servo actually sent, ground gain per side, slip angle / vy (RF2O
path vs yaw), IMU y sign (gravity-perpendicular +y vs v x yaw rate). Writes `t3.json`. Synthetic end-to-end
check 21 Nov (R 1.10 m, 2 deg slip, tilted IMU): R 1.100, angle 13.3 deg, slip -1.9 deg, IMU y +1.00.
Full-lock runs get their own table (minimum radius from fit and v / yaw rate, real wheel angle vs the T2 angle at
the clip, outer front corner radius) and never enter the gain; synthetic check (right lock R 0.80 m): R 0.800,
-18.0 deg, corner 0.949 m.

`local_env.sh` (22 Nov): `source` it in every terminal when SSH runs over Wi-Fi (phone hotspot). It sets
ROS_LOCALHOST_ONLY=1, unsets CYCLONEDDS_URI and turns on lo multicast (sudo, once per boot), because DDS on the
Wi-Fi link froze the SSH sessions. USB SSH: not needed.

## VESC timeout check and T5 (IMU noise), 21 Nov

- `run_test.py --test vesc_timeout_check --speed 0.5 --live` (stand, T1b stack, 20 s steady): during steady,
  `pkill -9 -f t1b_stop_converter.py` (vesc_driver keeps reporting). Then `vesc_timeout_check.py <folder>`
  (source the workspace: vesc_msgs): onset = first `/sensors/core` sample after the converter's last status with
  the drive current < 25 % (or ERPM < 90 %); PASS = onset <= 0.40 s and current <= -1.5 A right after it (brake 5
  A, not coasting). Writes `timeout_check.json`; INVALID if the converter was not in DRIVE or came back.
- `run_test.py --test t5b_stand_imu --speed 0.5 --live` (stand, T1b stack): 90 s steady, brake 5 A. Hands off
  >= 5 s before `n`.
- `t5_imu_analyze.py driving <T4 folders>` (T5a from existing bags), `stand <T5b folder>`, `static <T5a folder>`:
  exact duplicate samples dropped (>= 10 in a row = frozen; frozen bags skipped), white noise per sample from the
  second difference, gz vs RF2O yaw rate (best lag), Allan deviation (ARW, bias instability), 60 s block drift,
  integrated heading drift, vibration spectrum peaks vs wheel frequency. Writes `t5_<mode>.json`. The bmi160 node
  subtracts its own start-up bias, so every bias here is the residual.

`t4_yaw_plot.py <T4 folder> [...]` (20 Nov): yaw rate (BMI160 gz, bias from the 1 s before the
command, base_link = -gz; RF2O pose derivative) vs time and vs distance per counted repeat, curvature
yaw rate / VESC vx with a one / two-level / linear test (STEP, CONSTANT, OSCILLATING, GRADUAL),
turning points, motion / ramp-end / brake marks. A frozen IMU (identical samples) switches that repeat
to RF2O. Writes `t4_yaw.png` and `t4_yaw.json` into the folder; reads the bag only.

`ekf_shadow_inputs.py` (21 Nov, Phase F): live shadow EKF input node, observation only: subscribes `/sensors/core`,
`/imu/data_raw`, `/odom_rf2o`, `/t1b_stop_converter/status`; publishes only `/ekf_shadow/in/{vesc,vesc_dw,imu,rf2o}`
(base_link, no TF): VESC vx = ERPM / 8414 + vy = 0; `vesc_dw` de-weighted x100 while braking or 0 < |ERPM| < 2000;
yaw rate -(gz - bias) and gravity-free forward accel (IMU x points backward, mount tilted ~10 deg) from a start-up
still calibration (200 samples, retried with a log line until still); RF2O twist. The replay uses the same functions.
Not Zaid's `tools/shadow_covariance_adapter.py` (his `/shadow_inputs/*`, unchanged).

`ekf_shadow_replay.py [folder ...] [--variants A B C0 C1 C2] [--calib pre|startup]` (21 Nov, Phase F, offline only,
refuses if a car stack runs): builds the inputs from a T4 bag with `ekf_shadow_inputs.py`, runs `robot_localization`
`ekf_node` per repeat and variant (`config/real_car/ekf_real_shadow.yaml`) in isolated domain 88 with `use_sim_time`
+ `ros2 bag play --clock`, and compares `/ekf_shadow/odom` (laser point along the start wall normal) with the
`analyze.py --t4` LiDAR references: total, start-ramp and brake-phase error, heading vs RF2O, hold drift, ekf_node CPU,
latency-free cruise gain. `--live-check`: runs the live node on a bag and compares every message with the replay
inputs. `--rf2o-cpu`: rf2o CPU on this machine from a bag's /scan. `--live <shadow folder> <T4 folder>`: a recorded
LIVE `/ekf_shadow/odom` (`<stamp>_ekf_shadow_live/bag`) vs the T4 LiDAR, same metrics, plus RF2O max gap per repeat
(scan stamps; stale > 0.2 s = C1 had no fallback); reads bags only. The live inputs node logs RF2O freshness
(rate, max gap, latency) every 10 s and warns at once when `/odom_rf2o` is older than 0.2 s. Writes `ekf_shadow_replay[_startup].json`.

`analyze.py --t4 [folder ...]` (default: latest T4 folder; several = pooled summary as well), also
written to the folder README: per repeat stop distance (LiDAR at the converter's brake command vs at
standstill, VESC odom over the stop, and from the runner's zero), decel v^2/2d (LiDAR and VESC),
drive distance LiDAR / VESC / RF2O -> suggested `speed_to_erpm_gain` = gain x d_VESC / d_LiDAR,
start delay (converter DRIVE -> ERPM >= 150 / LiDAR -2 cm), side drift (wall fit, side walls, RF2O)
and heading change, F-01 ground rebound. LiDAR distance uses a line fit to the wall (+/-10 deg:
perpendicular distance + heading) when it fits on >= 90 % of scans, else the front median.
Flags: pre-start not still, standstill noisy, curved > 5 deg, no motion. Nothing is written to
`vehicle_params.yaml`: values change only through a results row.

## T2: servo sweep (servo-only stack)

Motor phase wires disconnected. **Servo power:** the servo is powered by the 6 A UBEC (fed from the
battery); only the signal comes from the VESC. So the battery must be connected for the servo to
move, and a binding servo draws its stall current from the UBEC (up to ~6 A), which the VESC does not
limit: answer "binding" at the first buzz. `t2_servo_only.launch.py servo_min:=.. servo_max:=..` starts only
`vesc_driver` with every motor limit 0 (`vesc_t2_servo_only.yaml`) and the servo clip just outside
the approved range. `t2_servo_sweep.py` (or `run_test.py --test t2_servo_sweep`) checks that, then
sweeps from the centre (`steering.servo_offset`, or `--centre`): 0.02 steps inside the approved range (`vehicle_params.yaml` `t2`, 0.10-0.60 since
19 Nov, so one launch with `servo_min:=0.10 servo_max:=0.60` covers it), 0.01 beyond, left side (servo down) first, then
right. Each new outward point is visited for <= 0.8 s, then you answer `y` (binding / end stop /
noise: the side ends at the previous point), `n` (confirmed, held for measuring) or `e` (no binding,
but end this side at the previous point). A point outside the clip asks: Enter = pause for a wider
clip, `e` = end this side there. Both sides run first; then one relaunch command covering both is
printed (the relaunch is your approval), then `--resume <folder>`. Results: `points.csv`, `fit.json`
(gain, offset, residual, per-side fits, max angles, backlash, binding points, sides ended by the
operator).

Short sweep with chosen points (1 Dec; new linkage, servo on 7.4 V, straight ahead ~0.36):

```
ros2 launch ~/f1tenth_uj/tools/real_car_tests/t2_servo_only.launch.py servo_min:=0.10 servo_max:=0.60
python3 ~/f1tenth_uj/tools/real_car_tests/t2_servo_sweep.py --centre 0.36 \
    --measure-at 0.30,0.22,0.12,0.36,0.42,0.50,0.60 --backlash-check
```

- `--centre V`: sweep from V instead of `steering.servo_offset` (must be inside the approved `t2`
  range and the driver clip; `vehicle_params.yaml` is not changed).
- `--measure-at LIST`: every 0.02 point is still visited with the y / n / e prompt; wheel angles are
  asked only at the grid point nearest each value (the mapping is printed at the start), plus each
  side's last free point (end of travel, approached outward from one step inside). In this mode the
  centre is not re-measured after each side; use `--backlash-check`.
- `--backlash-check`: after both sides (not while a relaunch is pending): centre-0.08, 0.02 steps up
  to the centre, measure (approach from the left); centre+0.08, steps down, measure (approach from the
  right). Never further out than that side's last free point.
- Every measure prompt prints the sign (+ = wheel LEFT) and an example (`12.5 9.8` both left,
  `-9.8 -12.5` both right). `points.csv` column `approach`: `from_left` = servo moving up into the
  point, `from_right` = moving down, `unknown` = start point. The options are stored in `run.json`
  (`--resume` / `--fit` reuse them).
- `fit.json` adds `per_side` (one backlash branch each: left = points approached `from_right`,
  right = `from_left`; offset, gain servo/rad and deg/servo), `centre_by_approach` (servo where the
  mean of the two wheel angles is 0 for each approach, `midpoint_servo`, `backlash_deg`,
  `backlash_servo`) and `measure_at` (requested -> grid, measured or not). The top-level
  `backlash_deg` / `backlash_servo` keep their old meaning (centre_from_<side> pair, equivalent angle).

Right-side limit extension (19 Nov): `t2_servo_sweep.py --extend-right <T2 folder>` continues the
right side of that run from its last free point in 0.02 steps (same 0.8 s visit and y / n / e prompt;
`s` at the measure prompt), up to the driver clip (launch `servo_max` up to 1.0; min stays 0.10) and
the VESC maximum 1.0. It never commands the left side. When the side ends it returns to the last free
point for its angles (unless measured), appends to that folder's `points.csv`, refits `fit.json`
(`max_right_*`, `right_last_free_servo`, `right_stop_servo`; old file kept as
`fit_before_extend_right.json`) and writes `extend_right.json` (proposed right driving clip = last
free point, one step before the stop).

Offline checks (no ROS graph, nothing published): `run_test.py --self-test` (its shutdown probe
uses an isolated domain 77, localhost only, no publishers), `analyze.py --self-test`,
`t1b_stop_converter.py --self-test`, `t2_servo_sweep.py --self-test`,
`python3 t2_servo_only.launch.py --self-test` (clip ceiling 0.10-0.60; starts no node).
Comparison of all analysed T1/T1b runs: `analyze.py --table`; one stop in detail: `analyze.py <folder> --stop-plot N`.
