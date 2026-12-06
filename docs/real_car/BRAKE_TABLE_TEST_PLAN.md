# Brake table floor test: 1.0 and 1.5 m/s, 5 → 15 A (plan, 6 Dec 2026)

Written overnight from the 5 Dec brake runs (130058, 130910, 132103). Nothing here changes a default: the launch
line always keeps `brake_current_a:=5.0`. A higher current comes only from a **test converter file** that adds
`brake_table`.

## Why

- On 5 Dec the converter commanded **5 A at every stop**. The motor current actually reached:
  - peak 3.2–5.3 A;
  - mean over the braking window 1.5–3.3 A, higher at higher speed.
- No wheel lock in any stop.
- Deceleration rose with speed:

| speed m/s | brake → rest m (LiDAR/RF2O, larger) | decel m/s² | runs |
|---|---|---|---|
| 0.51–0.52 | 0.163–0.174 | 0.76–0.81 | 130058 |
| 0.72–0.73 | 0.253–0.278 | 0.95–1.04 | 130910 |
| 0.97–1.04 | 0.438–0.451 | 1.08–1.23 | 132103 |

- At 1.5 m/s and 5 A, v²/2a with a = 1.1–1.2 gives **0.94–1.02 m** plus ~0.07 m of brake onset. The supervisor's
  1.5 m/s gate is 1.275 m (speed-dependent guard travel 1.425 m − 0.15 m). So 5 A may already pass at 1.5, but
  with little margin.
- A stronger brake buys margin, **if the wheels do not lock**. A locked rear wheel on tile means no steering
  authority and a longer, sideways stop. That is why every series stops at the first lock.

## Rules

- **15 A is the VESC firmware ceiling** (`l_current_min` −15 A). Never above. The converter refuses a table value
  above 15 A.
- `vesc_driver` clips the brake at `brake_max`: 10 A in every VESC yaml before 6 Dec. For 12 and 15 A use
  `vesc_teleop_erpm13880_brake15.yaml` (brake_max 15). Without it, 12 / 15 A are silently 10 A.
- **Abort the series at the first wheel lock.** Lock means any of:
  - `wheel lock` = yes in `teleop_brake.md`;
  - the spotter sees or hears a skid;
  - the car turns more than ~5° during the stop;
  - the stop is longer than the 5 A stop at the same speed.

  Do not try the next current. The highest current **without** lock is that speed's maximum. The next lower level
  is the candidate for AUTO.
- The PS4 runner insists on `brake5A` (ps4_teleop.yaml `brake_current_a: 5.0`). The launch therefore always says
  `brake_current_a:=5.0`; the test current comes from `brake_table`. The run folder is still named `…_brake5A_…`.
  The real current is in the converter status (`brake_table`, `stop_a`) and in `teleop_brake.md`.
- **Only 5 A runs may feed the AUTO brake gate.** The supervisor reads every `*_teleop_ps4_v*_armed/teleop_onset.json`.
  Analyse every run above 5 A with `--out` into `~/f1tenth_hw_evidence/brake_table_6dec/<run>/`, never into the
  run folder. If you later decide that AUTO brakes with a table, its gate stops must come from that same table:
  that is decision D-B2 in the overnight report.
- Same floor as the track, full battery (≥ 12.0 V idle on `/sensors/core` voltage_input; 5 Dec ran at 12.0-12.2 V), tyres clean. Spotter at the side; nobody
  between the car and the wall.

## Set-up

- A straight, free run toward a wall or flat board (the LiDAR measures the stop on it, ±3°).
- **1.0 m/s:** tape mark M **≥ 2.0 m** before the wall. Start **≥ 3 m before M** (the speed ramp takes ~1.2 m at
  ~0.45 m/s²).
- **1.5 m/s:** M **≥ 2.5 m** before the wall. Start **≥ 4 m before M** (ramp ~2.5 m). That is ≥ 6.5 m of free
  straight. If the track straight is shorter, do the 1.5 series in the hall corridor, not on the track.

## Files

| current | converter params file | VESC yaml 1.0 m/s | VESC yaml 1.5 m/s |
|---|---|---|---|
| 5 A | `t1b_converter_teleop_t3_2dec.yaml` (no table) | `vesc_teleop_erpm12620.yaml` | `vesc_teleop_erpm13880.yaml` |
| 8 A | `t1b_converter_teleop_t3_2dec_brake8A.yaml` | `vesc_teleop_erpm12620.yaml` | `vesc_teleop_erpm13880.yaml` |
| 10 A | `t1b_converter_teleop_t3_2dec_brake10A.yaml` | `vesc_teleop_erpm12620.yaml` | `vesc_teleop_erpm13880.yaml` |
| 12 A | `t1b_converter_teleop_t3_2dec_brake12A.yaml` | `vesc_teleop_erpm13880_brake15.yaml` | `vesc_teleop_erpm13880_brake15.yaml` |
| 15 A | `t1b_converter_teleop_t3_2dec_brake15A.yaml` | `vesc_teleop_erpm13880_brake15.yaml` | `vesc_teleop_erpm13880_brake15.yaml` |

- The converter files = the 2 Dec steering table + `brake_table: [0.0, <A>.0]`, i.e. that current at every stop.
- `vesc_teleop_erpm13880.yaml` = `vesc_teleop_erpm12620.yaml` with speed ±13880 = 1.5 m/s × 8414 × 1.10 (10 %
  margin; 12620 is exactly 1.5 m/s with no margin).
- All are new files; the existing ones are unchanged.

## Order

1. **1.0 m/s: 5 → 8 → 10 → 12 → 15 A, 3 L1 stops each.** 5 A first even though 132103 has it: same battery and
   floor as the rest of the series.
2. **1.5 m/s: 5 → 8 → 10 → 12 → 15 A, 3 L1 stops each**, only after the 1.0 series. Start each speed at 5 A
   again.
   - 5 A at 1.5: all three ≤ 1.275 m opens the supervisor's 1.5 gate (with the 5 A AUTO brake).
   - Any 5 A stop > 1.275 m: no 1.5 AUTO today with 5 A (D-B2).

Relaunch terminal A for every current change (`preflight.sh clean` first). Terminals C and B stay as they are; the
runner is restarted.

## Commands (Jetson)

```bash
# terminal A: launch. <V> = 1.0 or 1.5; <CONV> and <VESC> from the table above
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh clean && ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=true safety_mode:=teleop max_speed_mps:=<V> max_steer_rad:=0.28 vesc_yaml:=/home/ftenth/f1tenth_uj/config/real_car/<VESC> converter:=t1b stop_method:=brake brake_current_a:=5.0 converter_params_file:=/home/ftenth/f1tenth_uj/config/real_car/<CONV>
# terminal C: joy_node
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 run joy joy_node --ros-args -r joy:=/ps4/joy -p autorepeat_rate:=50.0 -p deadzone:=0.0
# terminal B: check the converter really runs the table, then the runner
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && tools/real_car_tests/preflight.sh stack t1b && (ros2 param get /t1b_stop_converter brake_table; ros2 param get /vesc_driver brake_max; true) && python3 tools/real_car_tests/run_test.py --test teleop_ps4 --speed <V> --fast
```

- `ros2 param get /t1b_stop_converter brake_table` must print `[0.0, <A>]`. For 5 A it prints that the parameter
  is not set.
- `brake_max` must be 15.0 for 12 / 15 A.
- If either is wrong: stop, relaunch.

**Each stop** (as on 5 Dec):
1. Car on the start spot, still.
2. options, R1 held, right stick up (fixed throttle = exactly `<V>`), straight at the wall.
3. **L1 when the front bumper passes M**, held until the car stands.
4. Stick centre, release L1, R1. Back to the start, still 2 s.
5. After 3 stops `q`.

**After each series:**

```bash
# 5 A runs: into the run folder (feeds the AUTO gate)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && R=$(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_teleop_ps4_* | head -1) && python3 tools/real_car_tests/teleop_onset.py $R && python3 tools/real_car_tests/teleop_onset.py $R --brake-detail --out ~/f1tenth_hw_evidence/brake_table_6dec/$(basename $R)_5A && cat ~/f1tenth_hw_evidence/brake_table_6dec/$(basename $R)_5A/teleop_brake.md
# 8 / 10 / 12 / 15 A runs: ONLY with --out (never into the run folder). <A> = the current
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && R=$(ls -td ~/f1tenth_hw_evidence/real_car_tests/*_teleop_ps4_* | head -1) && python3 tools/real_car_tests/teleop_onset.py $R --brake-detail --out ~/f1tenth_hw_evidence/brake_table_6dec/$(basename $R)_<A>A && cat ~/f1tenth_hw_evidence/brake_table_6dec/$(basename $R)_<A>A/teleop_brake.md
```

Read in `teleop_brake.md`, per L1 row:
- `speed m/s` ≈ `<V>`; a stop from below V − 0.05 does not count;
- `brake -> rest m`;
- `commanded A` (must be the series current; 5.0 means the table is not active: stop);
- `motor peak A` / `motor mean A`;
- `wheel lock`;
- `decel m/s^2`.

Write each row into the notes with the current.

## Result → speed-scheduled AUTO table (after the test, your decision)

With the highest no-lock level per speed `L(1.0)`, `L(1.5)`, the AUTO table is one step below each, for margin:

```
brake_table: [0.0, 5.0, 0.7, 5.0, 1.0, <one step below L(1.0)>, 1.5, <one step below L(1.5)>]
```

The converter picks the current by the commanded speed before the stop and interpolates between rows; ≤ 0.7 m/s
stays 5 A exactly as today. Default (no `brake_table`) stays 5 A everywhere. Nothing uses a table until you
approve one, its file is written, and its gate stops are recorded with that same table (D-B2).

## Abort list

| sign | action |
|---|---|
| wheel lock (any of the four signs above) | end the series at that speed; no higher current |
| `commanded A` ≠ the series current | stop; check `brake_table` / `brake_max`; relaunch |
| car pulls to a side > 0.2 m during a stop | end the series; check the tyres |
| VESC fault / `/sensors/core` gap > 0.2 s | stop the session step; read the VESC fault in VESC Tool |
| battery < 11.1 V | charge before the next series (stops are only comparable at the same voltage) |
