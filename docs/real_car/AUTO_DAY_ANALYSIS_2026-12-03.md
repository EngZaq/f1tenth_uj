# AUTO day analysis, 3 Dec 2026: seven runs, findings and recommendations

Offline analysis on the Jetson. No car was run and no value was changed. Every number comes from the run bags; all seven
are intact (zstd test OK, SQLite integrity ok, message counts match metadata). The bags were read from scratch copies.
Scripts are in `~/f1tenth_hw_evidence/real_car_tests/analysis_20261203/`. Each run folder also holds
`day_analysis.json` and `ps4_link_changes.txt`.

All seven runs used the same setup: `auto_reactive` with the reactive driver (wall, follow both), `auto_low_visibility_test`
on, speed cap 0.30 m/s, steering caps left 0.349 / right 0.315 rad, brake 5 A and `vesc_t3_erpm2780.yaml`. The driver used
its defaults: `lane_width_m` 1.1, `wall_distance_m` 0.55, `lookahead_m` 0.8. 135737 to 140334 were in the straight
wall-and-pipe lane (git 7cee3a9). 143421 to 144421 were in the bend lane, noted as "0.98 / 1.05" (git 0e64933).

## Summary

- **362 s in AUTO_ACTIVE and 99.2 m driven (RF2O; VESC 103.6 m)** at 0.30 m/s across 7 runs. The longest single stretch
  was 71 s and 20.6 m (144421).
- **9 of 9 safety stops were on a measured return in the swept path**, 0.967 to 0.990 m ahead. Each time the car came to
  rest within 0.060 to 0.091 m and 0.35 to 0.52 s. The swept path never had a measured return while driving that did not
  stop the car.
- **PS4 KILL while driving at 0.30 m/s: brake command 47 to 67 ms after the button press.** The wheel reads below
  100 ERPM at about 150 ms and the car is at rest after 0.13 m.
- **PS4 link:** no gap between controller reports over 50 ms while ARMED or AUTO_ACTIVE, in any run. The 0.131 s gap in
  135737 happened 32 s after that run's stop, with the supervisor IDLE.
- **WALLS_LOST stalls (144421)** happen at the inner corner of the left-hand bend. The inner wall turns more than 60°
  from the car's heading, past the driver's side-wall limit, and the outer wall is 2.3 m away, past `lane_width_m` 1.1.
  Raising `lane_width_m` alone does not fix it. Raising it **together with** the 60° limit does: 117 → 3 lost scans in
  replay.
- **The low-visibility waiver carried 54 % of all active ticks** (3916 / 7240). The waived blind spots were not small:
  median 0.087 m wide, max 0.244 m. This is the main obstacle to going above 0.3 m/s.

## 1. Per-run results

"Centring" is the driver's `target_y` 0.8 m ahead while moving with both walls seen. That is how far the car's axis
was from the lane centre: median and 95th percentile of the absolute value. "Waived" counts AUTO_ACTIVE ticks where
the swept path was refused only for missing returns and `auto_low_visibility_test` let the car continue.

| Run | AUTO_ACTIVE | Distance RF2O (VESC) | Commanded / VESC actual (p05-p95) / RF2O | Centring median / p95 | Stops | Waived / active ticks |
|---|---|---|---|---|---|---|
| 135737 | 22.5 s | 5.89 m (6.51) | 0.30 / 0.300 (0.290-0.308) / 0.289 | 0.050 / 0.126 m | 1 | 289 / 449 |
| 140146 | 23.1 s | 6.10 m (6.70) | 0.30 / 0.299 (0.289-0.311) / 0.288 | 0.044 / 0.081 m | 1 | 307 / 461 |
| 140334 | 30.5 s | 7.88 m (8.93) | 0.30 / 0.300 (0.287-0.309) / 0.291 | 0.148 / 0.344 m | 1 | 393 / 610 |
| 143421 | 65.7 s (2 arms) | 18.71 m (19.30) | 0.30 / 0.300 (0.286-0.313) / 0.301 | 0.060 / 0.189 m | 2 | 604 / 1314 |
| 143812 | 8.5 s | 2.08 m (2.33) | 0.30 / 0.300 (0.275-0.313) / 0.284 | 0.060 / 0.088 m | 3 KILL | 169 / 169 |
| 143942 | 64.9 s | 18.82 m (19.26) | 0.30 / 0.300 (0.286-0.311) / 0.301 | 0.056 / 0.182 m | 1 | 654 / 1298 |
| 144421 | 147.0 s (9 arms) | 39.76 m (40.62) | 0.30 / 0.300 (0.286-0.311) / 0.301 | 0.073 / 0.271 m | 9 | 1500 / 2939 |

The mux commanded exactly 0.30 m/s apart from the 0.5 m/s² start ramp. VESC speed matched it (median 0.300). All waivers
were `SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE`; none were for low coverage. The commanded steering stayed between -0.314 and
+0.314 rad.

**Every stop** (time in s from bag start; snapshot values as published by the mux):

| Run | t | Cause | path_reason | proposed_steer_rad | nearest_path_obstacle_m | blocking_return_count | Return bearing |
|---|---|---|---|---|---|---|---|
| 135737 | 27.6 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | +0.050 | 0.982 | 2 | -0.8° |
| 140146 | 28.1 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | +0.107 | 0.990 | 3 | +5.0° |
| 140334 | 56.2 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | -0.047 | 0.967 | 4 | -17.3° |
| 143421 | 95.5 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | +0.085 | 0.972 | 1 | +22.5° |
| 143421 | 153.4 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | +0.062 | 0.984 | 5 | +0.3° |
| 143812 | 15.1 | OPERATOR_STOP_REQUESTED (PS4 KILL, driving) | SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE (waived) | -0.008 | none | 0 | |
| 143812 | 59.0 | OPERATOR_STOP_REQUESTED (keyboard `q`, AUTO_READY) | SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE | -0.042 | none | 0 | |
| 143812 | 63.1 | OPERATOR_STOP_REQUESTED (keyboard `q`, AUTO_READY) | SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE | -0.042 | none | 0 | |
| 143942 | 70.9 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | +0.062 | 0.973 | 20 | -1.5° |
| 144421 | 50.4 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | +0.110 | 0.973 | 2 | +26.0° |
| 144421 | 74.0 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | -0.006 | 0.978 | 5 | +9.5° |
| 144421 | 90.8, 93.8, 96.4, 98.0 | AUTO_HOLD_RELEASED_OR_STALE (R1 released; driver latched WALLS_LOST, speed 0) | PASS / waived | +0.306 | none | 0 | |
| 144421 | 116.6 | AUTO_HOLD_RELEASED_OR_STALE (WALLS_LOST) | SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE | -0.262 | none | 0 | |
| 144421 | 167.4 | AUTO_HOLD_RELEASED_OR_STALE (WALLS_LOST latch) | PASS | +0.124 | none | 0 | |
| 144421 | 265.7 | LATCH_STOP_FRONT_SCAN_NOT_CLEAR | MEASURED_OBSTACLE_IN_SWEPT_PATH | -0.037 | 0.976 | 5 | +2.8° |

Stopping after the 9 measured-obstacle stops (RF2O): speed at the stop 0.26 to 0.33 m/s; came to rest after 0.060 to
0.091 m in 0.35 to 0.52 s. Average deceleration after an assumed 65 ms latency was 0.44 to 1.05 m/s² (median 0.84).

Measured returns outside AUTO_ACTIVE: in 140334, 18 ticks in AUTO_READY, 0.12 to 0.16 m away at -82° to -90° (something
right beside the car while it was being armed); in 144421, 2 ticks in AUTO_READY at 0.64 m and 0.78 m. Neither is a
driving event.

## 2. Run 144421: why AUTO_ACTIVE stalled with WALLS_LOST

The driver reported WALLS_LOST with zero speed for 156 ticks while AUTO_ACTIVE. There were 6 distinct moments:

| t (s) | What happened | Left side (|y| ≤ 1.1 m, x ≤ 1.4 m) | Right side | Distance between walls |
|---|---|---|---|---|
| 89.7 | Lost walls while driving through the bend; latched, stopped | 61 points, fit rejected: wall at 62.3° to the car axis (limit 60°); nearest return 0.51 m | 0 points within 1.1 m; nearest return 2.27 m, at -78° | No fit accepted on either side; nearest returns 0.51 + 2.27 = **2.8 m** |
| 92.7 | Re-armed in place, car did not move | 48 points, rejected at 60.4°; nearest 0.53 m | 0 points; nearest 2.29 m, at -73° | 2.8 m |
| 95.6 | Re-armed in place | 48 points, rejected at 60.5°; nearest 0.53 m | 0 points; nearest 2.29 m, at -75° | 2.8 m |
| 97.5 | Re-armed in place | 49 points, rejected at 60.3°; nearest 0.53 m | 0 points; nearest 2.29 m, at -81° | 2.8 m |
| 112.5 | Re-armed in place (4.2 s, 0.03 m) | 45 points, rejected at 60.2°; nearest 0.53 m | 0 points; nearest 2.29 m, at -81° | 2.8 m |
| 166.7 | Lost walls after 1.0 m from a new start | 140 points, rejected; a 3 m search fits a wall at -45° and 1.21 m; nearest 0.41 m | nothing within 3.47 m | Not measurable (no right wall) |

How it started (86.5 to 89.7 s): the car followed **only the left (inner) wall**, with nothing on the right within
1.1 m. That wall's fitted angle swung from -34° to +12° in 3 s as the bend turned left. The inner corner's points then
lay more than 60° off the car's heading, and the driver latched. The four re-arms in place all saw the same scan and the
same result: a parked car's view doesn't change, so re-arming in place can't recover.

**Verdict on "the lane exceeded `lane_width_m` 1.1": partly confirmed, but it is not enough on its own.**
- The outer (right) wall was 2.27 to 2.29 m from the car's centreline, beyond the 1.1 m search limit. Note that
  `lane_width_m` is a per-side search limit (|y| ≤ 1.1 m), not a total lane width.
- The left wall had 45 to 140 points inside the limit but was rejected by the 60° side-wall rule in `fit_wall`.
- With a 3 m search, both sides' fits are still rejected at the 89.7 to 112.5 s moments: left at 60 to 62°, right at
  73 to 81°.

What-if replay over every second AUTO_ACTIVE scan, with the driver's own `wall_desired` (the 60° limit changed in
memory only):

| Setting | 144421 WALLS_LOST | 143421 | 143942 | 135737 / 140146 / 140334 / 143812 |
|---|---|---|---|---|
| Today (lane 1.1, 60°) | 117 / 2199 (5.3 %) | 0 | 0 | 0 |
| `lane_width_m` 1.5 | 126 | 0 | 0 | not run |
| `lane_width_m` 2.5 | 124 | 0 | 0 | not run |
| 60° → 75° only | 114 | 0 | 0 | not run |
| `lane_width_m` 2.5 + 75° | **3 (0.1 %)** | 0 | 0 | 0 |

At the stall spot, `lane_width_m` 2.5 + 75° fits the inner wall at 62 to 64° and steers +0.31 rad (hard left round the
corner). The swept-path check found no measured return on that arc. Gap mode at the same spot steers +0.03 to +0.05
(almost straight on).

## 3. Run 143812: KILL timing

The supervisor logged **three** KILLs, not two. The first was a PS4 button while driving; the other two were keyboard
`q` while in AUTO_READY. `/commands/motor/speed` is never recorded, so the motor command is read from the converter
status (`/t1b_stop_converter/status`, 50 Hz).

| KILL | State at the KILL | auto_hold false | Mux STOP | Converter stops driving | VESC < 100 ERPM | Travel |
|---|---|---|---|---|---|---|
| PS4 (button 2, circle) at 15.04 s | AUTO_ACTIVE, 0.30 m/s, converter DRIVE 2524 ERPM, VESC 2550 ERPM | +9 ms | +63 ms | **+47 to +67 ms**: DRIVE 2524 ERPM → STOP_BRAKE 5 A | +149 ms | 0.13 m; at rest by about 0.4 s |
| Keyboard `q` at 58.95 s | AUTO_READY, converter RELEASED 0 A, 0 ERPM | +0.3 ms | +59 ms | already 0 | already 0 | 0.03 m (noise) |
| Keyboard `q` at 63.09 s | AUTO_READY, RELEASED 0 A, 0 ERPM | +0.4 ms | +15 ms | already 0 | already 0 | 0.03 m (noise) |

- Times are from the button press in `/ps4/joy`, which arrived 6.8 ms before the supervisor logged the event. The
  converter's 20 ms reporting interval sets the 47 to 67 ms window: the last DRIVE report was at +47 ms and the first
  STOP_BRAKE at +67 ms.
- Most of the delay is the mux's 20 Hz cycle: the STOP request waits up to 50 ms for the next tick.
- After the KILL, the VESC reads -134 to +377 ERPM for 0.1 to 0.4 s while RF2O shows the car slowing. This is the known
  sensorless speed artefact (results row of 2 Dec), not a motor restart.
- **Actuation stopped in all three.** Only the PS4 KILL happened while driving, so it is the only one that gives a
  stopping time.

## 4. PS4 link

Sources: the supervisor's hidraw summary (it keeps only the max and recent max), the bag's `/ps4/joy` arrival and
header stamps, gaps between `/ps4/joy` messages whose content changed (a stand-in for real controller reports, since
joy_node's 50 Hz autorepeat hides radio gaps), and `/control/auto_hold`, the deadman the mux actually checks (0.20 s
timeout).

| Run | hidraw max | Report gaps (content change) p50 / p99 / p99.9 / max | Gaps > 0.10 s | auto_hold max (in AUTO_ACTIVE) |
|---|---|---|---|---|
| 135737 | 131.3 ms | 0.3 / 5.4 / 11.5 / 132.1 ms | 2 (105 ms and 132 ms at 59.6 to 59.7 s: mux STOP, supervisor IDLE) | 43 ms (38) |
| 140146 | 19.4 ms | 0.4 / 4.8 / 10.9 / 22.1 ms | 0 | 44 ms (43) |
| 140334 | 24.6 ms | 1.2 / 5.0 / 11.7 / 27.8 ms | 0 | 41 ms (38) |
| 143421 | 28.4 ms | 0.3 / 4.6 / 8.8 / 20.0 ms | 0 | 44 ms (36) |
| 143812 | 19.1 ms | 1.1 / 4.9 / 8.9 / 17.4 ms | 0 | 41 ms (33) |
| 143942 | 22.0 ms | 0.4 / 4.7 / 9.6 / 20.9 ms | 0 | 43 ms (33) |
| 144421 | 27.5 ms | 0.3 / 4.6 / 9.2 / 33.2 ms | 0 | 63 ms (48) |

- **No gap over 0.10 s, and none over 50 ms, while ARMED or AUTO_ACTIVE in any run.**
- The only gaps over 0.10 s were the two in 135737, 32 s after that run's stop, while nothing was armed. They match the
  supervisor's 131.3 ms hidraw maximum. If the gap had happened while ARMED, the supervisor would have raised
  CONTROLLER_LOST and braked.
- While driving, the largest report gap was 33 ms (30 % of the 0.10 s timeout). The largest `auto_hold` gap was 48 ms
  (24 % of 0.20 s).

## 5. Steering requested and swept-path refusals

The driver's desired steering covered the full caps: -0.314 to +0.314 rad. Hard right appeared in all three bend runs,
hard left in 140334 and 144421. Driver selection while active: GUARD_PASS 2982, GUARD_PASS_SHIFTED 668, UNKNOWN_ONLY
3594 (50 %: no candidate passed outright, and the driver used the first one refused only for missing returns).

The mux's swept-path verdict on the commanded steering, all runs, AUTO_ACTIVE ticks:

| Steering (rad) | Pass | Refused, no return (waived) | Refused, measured |
|---|---|---|---|
| -0.32 to -0.25 | 33 | 218 (87 %) | 0 |
| -0.25 to -0.15 | 153 | 316 | 0 |
| -0.15 to -0.05 | 879 | 736 | 0 |
| -0.05 to +0.05 | 1528 | 1856 | 0 |
| +0.05 to +0.15 | 556 | 591 | 0 |
| +0.15 to +0.25 | 92 | 89 | 0 |
| +0.25 to +0.35 | 83 | 110 | 0 |

- **Measured-obstacle refusals while driving: exactly the 9 stops in section 1**, at -0.047 to +0.110 rad. A measured
  refusal latches STOP on the same tick, so it is logged as STOP rather than AUTO_ACTIVE. That is why the table's
  "measured" column is 0.
- **No-return refusals: 3916**, all `SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE`, all waived. Hard steering was refused most often:
  87 % of hard-right ticks.
- The waived blind spots: width median 0.087 m, 95th percentile 0.168 m, max 0.244 m; only 33 % were ≤ 0.05 m. They
  were mostly straight ahead (62 % centred at 0° to +20°, median span 6.25°). They usually met the path at its far end
  (median 0.97 m), but 11 % met it within 0.5 m.
- Driver-side refusals: across the bend runs the driver moved away from its desired steering 622 times. 621 were for
  missing returns; 1 was for a measured return (143421, desired +0.058 → +0.035, return at 0.98 m straight ahead). In
  the first three runs the 44 shifts were all for missing returns.

## 6. Recommendations (nothing changed)

### (a) Stop the WALLS_LOST stalls

1. **Operating procedure, no file change: after a WALLS_LOST latch, reposition the car before re-arming.**
   - Evidence: the four re-arms in place in 144421 (92.7 to 112.5 s) saw an identical scan and stalled every time.
     After the car was moved (194.6 s), it drove 71 s and 20.6 m.
   - Risk: none. It costs time, and the car must be pushed or driven by PS4 teleop to a heading along the lane.
2. **`tools/real_car_tests/reactive_driver.py`, `fit_wall`: turn the fixed 60° side-wall limit
   (`math.cos(math.radians(60.0))`) into a parameter `side_wall_max_angle_deg`, default 60 (no behaviour change).
   Then run with 75, together with recommendation 3.**
   - Evidence: in 144421 the inner wall sat 60.2° to 62.3° off axis at every stall. Replay with 75° plus lane 2.5 cuts
     lost-wall scans from 117 to 3, with no new losses in the other six runs. At the stall spot it would steer +0.31
     (round the corner) with no measured return on the arc.
   - Risk: a wall 60 to 75° off axis is nearly ahead of the car, and following it means hard steering close to that
     wall. The swept-path check still stops for measured returns, but hard right was 87 % no-return refused, so these
     arcs rely heavily on the waiver. This is a code change in the driver, so check it with `--replay` and the
     self-test before any run.
3. **Launch parameter `reactive_driver.py -p lane_width_m:=2.5` (now 1.1), only together with recommendation 2.**
   - Evidence: the outer wall at the stall was 2.27 to 2.29 m away. In 144421, scans with both walls seen went from 857
     to 1610 of 2199. On its own it does nothing (124 vs 117 lost scans).
   - Risk: objects up to 2.5 m to the side (furniture, people, the far side of an open area) get fitted as walls and
     move the centring target. In 140334, 188 scans that saw only the right wall would see both, which changes the
     steering there. Replay-compare the steering on 140334 and 144421 first, and set `wall_distance_m` (0.55 ≤ lane)
     on purpose.
4. **Lower priority, code change: when walls are lost, fall back to gap mode for N scans instead of latching
   (`LATCHING` in `reactive_driver.py`).**
   - Evidence: at the stall spot, gap mode gives +0.03 to +0.05 rad and passes the swept-path check.
   - Risk: in this bend that steers almost straight on toward the open outer side, not round the corner. There is no
     evidence yet that it is the better behaviour.

### (b) Allow a speed above 0.3 m/s safely

Speed is capped in four places today: the mux code constant `AUTO_LOW_VISIBILITY_MAX_SPEED` 0.30, the launch argument
`max_speed_mps:=0.3`, the driver's `speed_mps` 0.3, and `vesc_t3_erpm2780.yaml` (0.33 m/s). The supervisor refuses to
start unless the driver's speed equals the mux cap and the VESC limit covers it.

1. **Characterise the no-return blind spots before raising the speed. No file change; a stationary scan check in both
   lanes.**
   - Evidence: 54 % of active ticks drove on the waiver. The waived blind spots were up to 0.244 m wide, and 11 % met
     the path within 0.5 m. An object that gives no return (dark, shiny, or glass) and is up to about 0.2 m wide could
     sit in one of them unseen.
   - Do not "fix" it by raising `MAX_UNKNOWN_INTERSECTION_WIDTH_M` (0.020 in `physical_path_guard.py`): 0.05 m would
     remove only 33 % of the waivers, and a useful value would have to be about 0.17 m.
   - Risk of skipping this step: hitting something unseen at a higher speed.
2. **Measure braking at 0.4 and 0.5 m/s on the floor in teleop first** (handoff item "floor brake check"), using
   `vesc_t3_erpm4630.yaml` (same as the 2780 file except speed_max 4630 = 0.55 m/s).
   - Evidence: at 0.3 m/s the 9 obstacle stops came to rest within 0.091 m. A model with 0.10 s latency and the worst
     deceleration seen (0.44 m/s²) predicts 0.13 m at 0.3 (conservative against what was measured), **0.22 m at 0.4
     and 0.33 m at 0.5**. A straight-ahead stop triggers about 0.88 m in front of the bumper (a return at about 0.97 m
     from the LiDAR, which sits 0.09 m behind the front of the body), so about 0.55 m would remain at 0.5 m/s.
   - Risk: the model is a projection; this measurement replaces it.
3. **Once 1 and 2 are done: raise to 0.40 m/s only.** Needed together:
   - `src/f1tenth_bringup/scripts/physical_drive_mux.py` `AUTO_LOW_VISIBILITY_MAX_SPEED` 0.30 → 0.40. This is Zaid's
     file and needs Moatasem's decision, since the 0.30 limit was his condition for the waiver.
   - Launch `max_speed_mps:=0.4`, and `reactive_driver.py -p speed_mps:=0.4`.
   - A new `config/real_car/vesc_t3_erpm3700.yaml`: a copy of `vesc_t3_erpm2780.yaml` with speed_min / speed_max
     ±3700 (0.4 × 8414 × 1.10). The convention is one file per approved speed step.
   - **Do not use `vesc_test_erpm3500.yaml`.** It has `brake_max: 0` (the 5 A brake could not pass) and the narrow
     servo clip 0.635 to 0.735.
   - Evidence: the KILL path takes 47 to 67 ms to the brake command and the PS4 link never gapped while driving.
     `LOOKAHEAD_TRAVEL_M` 0.8 m stays above 3.6 times the projected 0.22 m stop at 0.4 m/s. Keep it at ≤ 0.5 m/s and
     scale it before going faster.
   - Risk: higher speed with the waiver on means less time to react to an obstacle that only appears late. Keep 0.40
     until recommendation 1 says what the blind spots are.
4. **Keep:** brake 5 A, `ramp_accel_mps2` 0.5, the 20 Hz mux cycle (its up-to-50 ms wait is most of the KILL latency;
   any change to it is a separate proposal), and the steering caps.

## Open points

- The bend-lane note "0.98 / 1.05" and the straight-lane "0.68 / 0.72" are still not tied to a measurement. The driver's
  fits put the straight-lane walls about 0.85 m each side, and the bend's outer wall up to 2.3 m away at the corner.
- 140334 had 18 measured returns at 0.12 to 0.16 m beside the car while it was in AUTO_READY. Probably a person at the
  car while arming; worth confirming.
