# 26 Dec: fuzzy speed supervisor on the car (AI project), 2 runs

Branch `zaid/ai-nn-fuzzy-20261223`: `fuzzy_speed` is a new driver parameter, **default off = the driver exactly as
before** (same commands, checked in the self-test). Nothing in the mux, the guard or any yaml changes.

- `fuzzy_speed:=shadow`: the supervisor runs and writes `fuzzy_scale`, `fuzzy_raw`, `fuzzy_demand`, `fuzzy_rule` into
  `/pure_pursuit/status`, but the speed is untouched. Zero risk.
- `fuzzy_speed:=on`: the target speed is the profile's speed x `fuzzy_scale` (0.6-1.05, never above `v_max_mps`).

What it does (tools/real_car_tests/fuzzy_speed.py): 12 fuzzy rules on three inputs (the sideways acceleration the
plan asks for over the next 0.5 s, |xte|, AMCL std_xy). It eases off when the error grows in a hard corner or AMCL
gets poor, and adds up to 5 % where everything is calm. Cost on the tick: about 0.1 ms.

## Before the runs (Jetson)

```bash
cd ~/f1tenth_uj && python3 tools/real_car_tests/pure_pursuit_driver.py --self-test 2>&1 | grep -c FAIL   # want 0
python3 tools/real_car_tests/fuzzy_speed.py --self-test && python3 tools/real_car_tests/steer_nn.py --self-test
bash tools/real_car_tests/session.sh --self-test 2>&1 | grep -c FAIL                                     # want 0
```

`M` = the day's GA line folder (made from the day's map with `car_ga_line.sh`), e.g.
`M=~/f1tenth_hw_evidence/maps_20261226_ga/final`. Same line for both runs.

## F0: fuzzy shadow at G4's settings (MPC, gain 1.15, a_lat 2.25)

```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261226_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.15 -p a_lat_mps2:=2.25 -p a_accel_mps2:=1.5 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0 -p fuzzy_speed:=shadow' tools/real_car_tests/session.sh race 3.0 $M --profile
```
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "F0 mpc 3.0 alat2.25 gain1.15 fuzzy shadow"
```
3+ laps, R1, `q`, `BAG CHECK PASS`, `session.sh stop`, `session.sh judge`. PASS: 0 mux stops, plan >= 98 %,
max |xte| <= 0.16 m. If G4 already ran clean today with the same settings, F0 can replace it (same driving).

## F1: fuzzy on, base a_lat 2.5 (only if F0 passed with max |xte| <= 0.13 m)

```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261226_ga/final; SESSION_LINE=ga SESSION_GUARD_LENGTH=brake_table SESSION_GUARD_PATH=plan SESSION_R1=toggle SESSION_AUTO_RESUME=0 SESSION_START_S= SESSION_ARM_SCAN_CHECK_M=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.15 -p a_lat_mps2:=2.5 -p a_accel_mps2:=1.5 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0 -p fuzzy_speed:=on' tools/real_car_tests/session.sh race 3.0 $M --profile
```
```bash
cd ~/f1tenth_uj && SESSION_ARM_SCAN_CHECK_M=0 tools/real_car_tests/session.sh run "F1 mpc 3.0 alat2.5 gain1.15 fuzzy on"
```
3+ laps, same PASS rule. Stop at the first guard stop or a lap with |xte| above 0.16 m.

What the simulator predicts (22 Dec GA line, the learned car as the plant, 3 seeds): fixed a_lat 2.25: lap 16.30 s,
max |xte| 0.122 m; fuzzy on at 2.5: 16.09 s, 0.131 m (fixed 2.5 without the supervisor: 15.85 s, 0.142 m). The real
car's laps were about 0.6-0.7 s slower than the simulator's on GA-5, so compare F1 with F0, not with these numbers.

## Rules (unchanged)

Nobody on the track above 1.0 m/s. A REFUSED is never worked around. No mux / guard / yaml values change.

## Send back

Both run folders (`real_car_tests/<date>_*`, bags included) and the `session.sh judge` output.
