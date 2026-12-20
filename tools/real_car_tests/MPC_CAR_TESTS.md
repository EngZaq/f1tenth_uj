# MPC car tests (16 Dec, updated 20 Dec): what to run, in which terminal, and what to send back

Branch `zaid/mpc-controller`. The MPC is an opt-in steering mode of `pure_pursuit_driver.py`
(`-p controller:=mpc_shadow | mpc`); without it the car runs exactly today's Pure Pursuit. Everything goes through
`session.sh race` as usual: the mux, guard, supervisor, brake gate, PS4 hold and KILL are unchanged.
`SESSION_PP_ARGS` (already in session.sh) adds the MPC parameters to the PP command line.

**20 Dec: rebased on `moatasem/real-car-tests` e11a7dc** (everything from 17-20 Dec is in: C++ PP port, `/pure_pursuit/plan`,
guard brake table / plan, race 2.5 / 3.0 ceilings, centerline race line, slam sweep, gyro scale) **+ Ahmad's
`SESSION_MAP_SOURCE=odom` map** (opt-in). What that means for the MPC runs:
- Leave `SESSION_PP_IMPL` unset (= python). The C++ port has no MPC: session.sh refuses `controller:=mpc*` with
  `SESSION_PP_IMPL=cpp`. Leave `SESSION_PP_HZ` unset (20 Hz: the MPC was tuned and benched there).
- The MPC uses the same path CSV, speed profile, stop checks, mux and guard as PP; `/pure_pursuit/plan` is still
  published, so `SESSION_GUARD_PATH=plan` works the same with the MPC.
- Pass the map folder to `session.sh race` (`<map_dir>` below = `~/f1tenth_hw_evidence/maps_<tag>/final`): with two
  maps on one day session.sh refuses without it (17 Dec K). Never race a map whose line is `INFEASIBLE_path_*`.
- The map: mapping lap at 0.5 m/s (wall follower), then on the laptop `SESSION_MAP_SOURCE=odom build_map.sh <run>`
  (or the default slam_toolbox build if Moatasem's sweep has a fixed yaml). The hairpin rule from the 17 Dec study
  (`f1tenth_uj_sim tools/ai_racing_line/hairpin_study.py`): every bend of the line at most 85 % of the lock
  (radius >= 0.85 m at the hairpins); 90 % still drives, 96 % and up fails with a 0.03 rad steering offset.

**20 Dec evening (analysis of the 20 Dec bags):** the MPC defaults are now `mpc_delay_s 0.10`, `mpc_tau_s 0.12`,
`mpc_r_du 30`, so the MPC runs need only `SESSION_PP_ARGS='-p controller:=mpc'` (and `mpc_analyze` prints exactly that
as NEXT). Why: `pure_pursuit_driver.py --sim`'s model on the real 20 Dec line reproduces PP-1, MPC-2 and MPC-2b, and
on it these values beat PP at every speed for both fitted steering chains; replaying the MPC on the real recorded
inputs, `r_du 30` cuts its steering jitter by ~40 %. The `steering chain` line of `mpc_analyze` is information only.

Rules: one step at a time, in this order. After every run: `session.sh judge`, then `mpc_analyze.py --latest`.
Go to the next step only when it prints `VERDICT: GO`; it also prints the exact command for the next step.
Spotter at the track, hand on R1 / KILL as always. Same track, same map / path as the PP runs.

## 0. Before the session (laptop or Jetson, no car moving)

Terminal on the **Jetson**, in the car repo (update it the way you always do, then):
```bash
git fetch origin && git checkout zaid/mpc-controller
python3 tools/real_car_tests/pure_pursuit_driver.py --self-test     # must print "PASS 16 Dec controller mpc" and "PASS: pure_pursuit_driver"
python3 tools/real_car_tests/mpc_analyze.py --self-test             # PASS
python3 tools/real_car_tests/mpc_analyze.py --bench                 # Jetson speed: must say PASS (MPC < 10 ms per tick)
```
Or all of that in one go: `tools/real_car_tests/mpc_ready.sh` (must end with READY).
Also: put the car (with battery) on a kitchen scale, write the mass in the session notes.

## 1. Session start (as always)

Terminal 1 (Jetson):
```bash
tools/real_car_tests/session.sh clean
sudo nvpmodel -m 1 && sudo jetson_clocks          # session.sh refuses without 25 W + jetson_clocks
```

## 2. The runs

Each run = two terminals on the Jetson, exactly like a normal PP race run. Before the first run of the day, with the
stack up (terminal 1 running `session.sh race ...`): `tools/real_car_tests/mpc_ready.sh --live` must say READY.

- Terminal 1: start the phase (command in the table) and leave it running.
- Terminal 2: `tools/real_car_tests/session.sh run "<name from the table>"`, arm, hold R1, drive **at least 3 laps**,
  release R1, let the run finish.
- Terminal 2 after the run:
  ```bash
  tools/real_car_tests/session.sh judge
  python3 tools/real_car_tests/mpc_analyze.py --latest --compare-latest-pp --json ~/mpc_<name>.json
  ```
- Terminal 1: `tools/real_car_tests/session.sh stop` before the next row (the next row changes the driver's
  parameters).

| # | Name | Terminal 1 | Pass (mpc_analyze) |
|---|---|---|---|
| PP-1 | baseline PP 1.0 | `tools/real_car_tests/session.sh race 1.0 <map_dir>` | (baseline, no verdict) |
| MPC-1 | shadow 1.0 | `SESSION_PP_ARGS='-p controller:=mpc_shadow' tools/real_car_tests/session.sh race 1.0 <map_dir>` | GO: drives exactly like PP; offset steady; yaw rate present |
| MPC-2 | MPC 1.0 | the NEXT line printed after MPC-1 (`... -p controller:=mpc -p mpc_delay_s:=X -p mpc_tau_s:=Y ... race 1.0`) | GO: no XTE stop, XTE max <= 0.30 m |
| PP-3 | baseline PP 1.5 | `tools/real_car_tests/session.sh race 1.5 <map_dir> --profile` | (baseline) |
| MPC-3 | MPC 1.5 | the NEXT line printed after MPC-2 (`... race 1.5 <map_dir> --profile`) | GO + XTE RMS not worse than PP-3 |
| PP-4 | baseline PP 2.0 | `tools/real_car_tests/session.sh race 2.0 <map_dir> --profile` | (baseline) |
| MPC-4 | MPC 2.0 | the NEXT line printed after MPC-3 (`... race 2.0 <map_dir> --profile`) | GO + XTE RMS not worse than PP-4 |

20 Dec: the shadow run and the first MPC run are at 1.0 m/s (was 1.5): the v3 hairpin is at the lock limit, and 1.0
is the speed the delay was measured for. 2.5 / 3.0 (allowed since 17 Dec V1-V5) only after MPC-4 says GO.

What MPC-1 is for: the car is driven by PP only (the MPC computes, its steering is NOT sent). It measures the
steering delay and the drift of this car on this day and checks the MPC runs on the Jetson with the real topics.
If MPC-1 says NO-GO, stop there and send the data: nothing else today.

During a run you can watch (any terminal with the car's ROS environment):
```bash
ros2 topic echo /pure_pursuit/status --field data | grep -o '"steer_pp": [^,]*, "steer_mpc": [^,]*, "mpc_offset_rad": [^,]*'
```

## 3. Stop immediately (R1 / KILL) if

- the car weaves left-right on a straight (oscillation), or steers to the wrong side;
- in MPC-2..4 it drifts towards a wall on the straights more than PP did;
- anything the session normally stops for.

Write down what you saw, the lap, and the time.

## 4. Send to Zaid

For every run: the run folder (`~/f1tenth_hw_evidence/real_car_tests/<stamp>_auto_pp_...`, the whole folder with
`bag/`), the `~/mpc_<name>.json`, the `session.sh judge` output, the `mpc_analyze.py` output, a phone video of at
least one lap, and one line: track, speed, what happened. Plus the car mass and the `--bench` line.
