# 26 Dec: AI project on the car, 3 short runs

Branch `zaid/ai-car-20261226` = the AI project branch + `moatasem/planner-20261226`. Defaults drive as before:
`fuzzy_speed` is off unless given, and the ROS node refuses `controller:=ann`. No mux, guard or yaml value changes.

| Run | Speed | Fuzzy | Laps | Why |
|---|---|---|---|---|
| A1 | 2.0 | shadow | 2 | safety check of today's map and line; data at a second speed |
| A2 | 3.0 | shadow | 5 | fixed speed plan (the baseline); shows what the fuzzy system would have said |
| A3 | 3.0 | on | 5 | the same settings with the fuzzy system setting the speed |

A2 and A3 differ in ONE thing only (`fuzzy_speed`), on the same line, one after the other: base a_lat 2.25, MPC gain 1.15.
The steering network needs no run of its own: `/pure_pursuit/status` holds all its inputs and the MPC's angle, so it is
tested offline on A1-A3. On GA-5 (22 Dec, 2821 ticks): network vs MPC median 0.009 rad, p95 0.033 rad, correlation 0.993.

## Commands (Jetson, `M` = today's GA line folder)

Terminal 1, the only change between the runs is the speed and the last word:

```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261226_ga/final
# A1
SESSION_AUTO_RESUME=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.15 -p a_lat_mps2:=2.0 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0 -p fuzzy_speed:=shadow' tools/real_car_tests/session.sh race 2.0 $M --profile
# A2
SESSION_AUTO_RESUME=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.15 -p a_lat_mps2:=2.25 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0 -p fuzzy_speed:=shadow' tools/real_car_tests/session.sh race 3.0 $M --profile
# A3
SESSION_AUTO_RESUME=0 SESSION_PP_ARGS='-p controller:=mpc -p mpc_steer_gain:=1.15 -p a_lat_mps2:=2.25 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0 -p fuzzy_speed:=on' tools/real_car_tests/session.sh race 3.0 $M --profile
```

Terminal 2: `tools/real_car_tests/session.sh run "A1 mpc 2.0 fuzzy shadow"` (then `"A2 mpc 3.0 fuzzy shadow"`, `"A3 mpc 3.0 fuzzy on"`).
After the laps: `q`, `session.sh stop`, `session.sh judge`.

- Guard: the session's defaults (brake_table, arc). The pre-arm localization check stays ON.
- Go to the next run when: BAG CHECK PASS, no stop, max |xte| <= 0.16 m in A1 (<= 0.25 m in A2).
- Stop the series: a guard stop, a wall touch, or |xte| above 0.25 m.
- Nobody on the track above 1.0 m/s. A REFUSED is never worked around.

Simulator, 22 Dec GA line, learned car, 3 seeds: A2 16.30 s / max 0.122 m, A3 16.47 s / 0.112 m. The real car is about
0.6-0.7 s slower and its errors are larger: compare A3 with A2, not with these numbers.

## Send back

The three run folders and their `*_amcl_shadow` folders, today's `maps_20261226` and `maps_20261226_ga`.
