# 26 Dec: AI project on the car, 3 short runs

**27 Dec: do not use the commands below.** The steering play correction (`mpc_play_rad`) did not help on the car (run
20261226_144237 against 140456: larger maximum error and larger steering jumps). Keep `mpc_play_rad` at 0.

## Update 14:30: new MPC settings, use these commands

Run 20261226_140456 (MPC 3.0, gains 1.055 / 1.24): XTE RMS 0.069 m in laps 2-3, max 0.162 m, one guard stop. The steering has
0.051 rad of free play the MPC did not know, and the MPC assumed too much delay for it: the car weaves on the straights (the
guard stopped it in such a swing: XTE +0.110 to -0.046 m in 0.43 s). New, opt-in: `mpc_play_rad` 0.05, gains 1.04 / 1.39,
`mpc_delay_s` 0.05, `mpc_tau_s` 0.06, `mpc_cg_front_m` 0.122 (measured). Branch `zaid/mpc-play-20261226`.
Simulator (today's line and fitted car, 6 seeds): XTE RMS 0.050 -> 0.022 m, max 0.131 -> 0.056 m, lap 16.44 -> 16.50 s.

```bash
cd ~/f1tenth_uj && M=~/f1tenth_hw_evidence/maps_20261226b_ga/final
race() { SESSION_AUTO_RESUME=0 SESSION_PP_ARGS="-p controller:=mpc -p mpc_play_rad:=0.05 -p mpc_steer_gain:=1.04 -p mpc_steer_gain_right:=1.39 -p mpc_delay_s:=0.05 -p mpc_tau_s:=0.06 -p mpc_cg_front_m:=0.122 -p max_xte_m:=0.6 -p max_heading_err_deg:=45.0 -p fuzzy_speed:=$2" tools/real_car_tests/session.sh race $1 $M --profile; }
race 2.0 shadow     # B1, 2 laps: check
race 3.0 shadow     # B2, 5 laps: the new MPC, same speed settings as 140456
race 3.0 on         # B3, 5 laps: the same with the fuzzy system setting the speed
```

B1 -> B2: no stop, no visible steering chatter, max |xte| <= 0.12 m. B2 -> B3: no stop, max |xte| <= 0.16 m.
If the wheels chatter on a straight: stop, use `mpc_play_rad:=0.035` in all three.

The older commands below stay for reference.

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
