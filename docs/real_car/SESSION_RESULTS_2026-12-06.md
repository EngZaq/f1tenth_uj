# Car session 6 Dec 2026: results, and what the 10 Dec prep changed

For Zaid and Moatasem. Written on 10 Dec from the 6 Dec recordings (laptop, offline). Every number is **MEASURED**
(with its run / file) or **PROPOSED** (not decided). Run folders are `~/Data/real_car_evidence/real_car_tests/20261206_*`
on the laptop (`~/f1tenth_hw_evidence/real_car_tests/` on the Jetson). New figures:
`~/Data/real_car_evidence/analysis_20261206/`.

## 1. What 6 Dec did, in one table

| block | runs | result (MEASURED) |
|---|---|---|
| Brakes 1.5 / 2.0 m/s, 5 and 15 A | 145249 (1.5, 5 A), 150843 (1.5, 15 A), 151615 / 152200 (2.0, 5 / 15 A) | 21 L1 stops 0.51–1.88 m/s across 5 + 6 Dec, **no wheel lock**; 2.0 m/s never reached (max 1.88; run-up too short at the 0.5 m/s² ramp) |
| Mapping lap, wall driver 1.0 m/s | 153820 | 1.4 laps from the tape; stopped lap 2 at the SE corner (front scan) |
| Wall driver 1.0 m/s + AMCL check | 154502 + 154344 | AMCL **PASS** (RMS 0.056 m, max 0.237, yaw 1.18°); stopped at the west hairpin entry (front scan) |
| Pure Pursuit 0.5 → 0.7 → 1.0 | 155059, 155304, 160309, 164341, 165106, 170002 | after the start workarounds: **one full lap per speed in one AUTO segment** (0.5: 23.6 m / 48 s, 0.7: 23.6 m / 34 s, 1.0: 23.5 m / 24 s); 165106: 2 stops `SWEEP_COMPUTE_DEADLINE_EXCEEDED` |

## 2. Pure Pursuit

### Laps (MEASURED, `pure_pursuit_driver.py --replay` on each run + its AMCL record; XTE = car vs path, AMCL-composed)

| run | speed | AUTO segments / end | driven while moving | XTE RMS / max (moving) | steering replay vs live |
|---|---|---|---|---|---|
| 155059 | 0.5 | 3 × `LATCH_STOP_DRIVE_REQUEST_STALE` | 0 m: PP in `NO_POSE` the whole run | — | — |
| 155304 | 0.5 | 2 × `LATCH_STOP_DRIVE_REQUEST_STALE`, then PS4 link lost | < 0.2 m | — | — |
| 160309 | 0.5 | 4 × STALE stops, 4 × KILL, then the lap (refresh loop on), R1 released at the mark | 23.6 m in 48.2 s | 0.040 / 0.175 m | corr 1.000 |
| 164341 | 0.7 | 1 segment, R1 released at the mark | 23.6 m in 34.2 s | 0.040 / 0.153 m | corr 0.998 |
| 165106 | 1.0 | 2 × `LATCH_STOP_FRONT_SCAN_NOT_CLEAR` (deadline, §4), then 2 laps, R1 released | 70.0 m in 73.8 s | 0.047 / 0.161 m | corr 0.999 |
| 170002 | 1.0 | 1 segment, R1 released at the mark | 23.5 m in 24.2 s | 0.051 / 0.148 m | corr 0.998 |

- Correlation ≈ 1.0 means the offline replay reproduces the live PP exactly, so replays of today's laps are
  trustworthy.
- Steering on the straights at 1.0 m/s (MEASURED, high-passed RMS):
  - PP 170002: 0.022 rad;
  - wall driver 153820: 0.070 rad.

### The start problem and the fix (P1, commit `b44c270`)

**Cause (MEASURED, `/pure_pursuit/status` in the bags):**
1. 155059: PP started after AMCL had published its one pose. PP's subscription was volatile, so it never got
   that pose: `NO_POSE` for the whole run.
2. 155304 and 160309: AMCL publishes once after the seed, then only after the car has moved 2.5 cm
   (`update_min_d`).
   - At the start its pose was 5–50 s old.
   - 0.45–0.5 s after AUTO_ACTIVE, v crossed 0.10–0.12 m/s, so PP saw `AMCL_STALE` (age > 1.0 s while moving)
     and stopped publishing.
   - The mux latched `LATCH_STOP_DRIVE_REQUEST_STALE` about 0.25 s later.
3. The 6 Dec workarounds: start PP before AMCL, `-p max_amcl_age_s:=5.0`, and a terminal calling
   `/request_nomotion_update` every 0.5 s.

**Fix (in `pure_pursuit_driver.py` only; AMCL, mux and guard unchanged):**
- The AMCL pose subscription is TRANSIENT_LOCAL + reliable, depth 1. That is what amcl offers on
  `/amcl_shadow/pose` (MEASURED, the 155946 bag metadata). PP started after AMCL gets the latched pose.
  - A pose that arrives before the odometry TF is kept and retried every tick.
- New parameter `amcl_age_from_motion_start` (default **true**; `false` = the 6 Dec rule).
  - The AMCL age counts from the later of the AMCL stamp and the start of the current motion (|v| > 0.1 m/s).
  - A new motion starts only after ≥ 0.5 s at |v| ≤ 0.1 m/s, so a dip of one speed sample does not restart it.
  - **While moving the 1.0 s limit is unchanged:** an AMCL update must arrive within 1.0 s of the motion start and
    within 1.0 s of every previous update, else `AMCL_STALE`. This is equivalent to the 6 Dec refresh loop
    (age ≤ 0.5 s at the start, then the same rule). It is stricter than the 6 Dec `max_amcl_age_s:=5.0`.
- **Tests:**
  - Self-test (no ROS):
    - stand 30 s, move: published for 1.0 s, then `AMCL_STALE` unless AMCL updates;
    - 1.0 s from every update while moving;
    - dips < 0.5 s do not restart the clock;
    - the 6 Dec rule reproduces the start failure.
  - Live on the laptop (isolated domain 43, localhost only): one latched pose published, PP started 4 s later →
    `source amcl+odom`, std 0.10, publishing.
  - Replay, `--no-refresh` = the AMCL poses the refresh loop forced while standing removed, i.e. AMCL as it
    publishes without the loop (MEASURED):

| run | motion starts | `AMCL_STALE` events, 6 Dec rule (recorded / no refresh) | new rule (recorded / no refresh) | XTE max both rules |
|---|---|---|---|---|
| 155304 | 2 | 2 / 2 (= the 2 real stops) | 0 / 0 | 0.139 / 0.137 m |
| 160309 | 7 | 7 / 7 | 0 / 0 | 0.176 / 0.172 m |
| 164341 | 1 | 1 / 1 | 0 / 0 | 0.153 m |
| 165106 | 6 | 4 / 5 | 0 / 0 | 0.161 m |
| 170002 | 1 | 1 / 1 | 0 / 0 | 0.148 m |

- **Meaning:** while moving, AMCL always updated within 1.0 s (0 events), so the strict check never had to fire on
  6 Dec. Every 6 Dec start failure disappears.
- PP and AMCL can now start in any order; no refresh terminal, no age override.

## 3. AMCL (MEASURED, `amcl_compare.py --same-mark`, tuned_20261205 on the 5 Dec `map_clean`)

| record | with run | RMS / p95 / max m | yaw RMS ° | xy std median | judgement |
|---|---|---|---|---|---|
| 154344 | 154502 wall 1.0 | 0.056 / 0.139 / 0.237 | 1.18 | 0.030 | **PASS** |
| 155946 | 160309 PP 0.5 | 0.119 / 0.204 / 0.235 | 1.86 | 0.035 | FAIL: FRAME MISMATCH (0.19 m / −6.0°) |
| 164242 | 164341 PP 0.7 | 0.123 / 0.223 / 0.268 | 1.18 | 0.040 | FAIL: RMS > 0.10 |
| 165044 | 165106 PP 1.0 | 0.150 / 0.314 / 0.390 | 1.09 | 0.034 | FAIL: FRAME MISMATCH (0.25 m / −3.5°) |
| 165937 | 170002 PP 1.0 | 0.108 / 0.176 / 0.213 | 1.01 | 0.033 | FAIL: FRAME MISMATCH (0.14 m / −6.0°) |

**The repeating −6°: it is the start heading on the 6 Dec tape against the 5 Dec map's x axis.**

What was measured:
1. AMCL's own estimate of each launch's start pose, from the first 5 s of motion (C = P_amcl · O⁻¹):
   - xy ≤ 5 cm from (0, 0);
   - yaw −2.6° (164341), −3.1° (165106), −5.9° (170002), −5.2° (160309).

   So the offset is there from the first seconds; it is not a map distortion that grows along the lap.
2. The 6 Dec mapping lap rebuilt (153820, origin = the 6 Dec start) and fitted onto `map_clean` by ICP: the
   6 Dec start is at (0.095, 0.014, −2.8°) in `map_clean`.

What follows from it:
- The car was placed on the 6 Dec tape 2–6° (and 0.1–0.2 m) off the 5 Dec mapping-lap pose; the placement varied
  between launches.
- AMCL, seeded at 0° with std 5°, corrected it. The frame check expects (0, 0, 0) and flags it. Over the whole
  lap the live SLAM's own heading drift adds to the fitted offset (−3.5° to −6.0°).
- **With a fresh map per session whose origin is the footprint (P3 rule), this offset is only the placement
  repeatability (~5 cm / ~3°).**
- The FAILs above are therefore mostly the old map + new tape, not AMCL.

## 4. Where and why the car stopped

Figure `analysis_20261206/stops_20261206.png` (map_clean frame).

| run | where | mux reason | guard detail (MEASURED, `/control/status`) | driver at the stop |
|---|---|---|---|---|
| 153820 wall 1.0, lap 2 | SE corner, heading south: (5.58, −3.19), −96° | `LATCH_STOP_FRONT_SCAN_NOT_CLEAR` | `MEASURED_OBSTACLE_IN_SWEPT_PATH`, wall 0.956 m at −0.5° (dead ahead) | WALL_LEFT, command −0.215 (right) at 1.0 m/s; guard swept the actual −0.069 |
| 154502 wall 1.0 | west hairpin entry: (−3.79, −2.62), 155° | `LATCH_STOP_FRONT_SCAN_NOT_CLEAR` | `MEASURED_OBSTACLE_IN_SWEPT_PATH`, wall 0.961 m at +9.3° | WALL_LEFT, command −0.009 (straight) |
| 165106 PP 1.0, #1 | hairpin exit: (−3.63, −1.03), 31° | `LATCH_STOP_FRONT_SCAN_NOT_CLEAR` | **`SWEEP_COMPUTE_DEADLINE_EXCEEDED`**: no obstacle | PP on the path: XTE −0.06 m, steer +0.02 |
| 165106 PP 1.0, #2 | 1.1 m further: (−2.61, −0.42), 28° | `LATCH_STOP_FRONT_SCAN_NOT_CLEAR` | **`SWEEP_COMPUTE_DEADLINE_EXCEEDED`**: no obstacle | PP on the path: XTE −0.01 m, steer −0.09 |

- **Wall driver (153820, 154502):** the 5 Dec corner pattern (OVERNIGHT_REPORT Task 3). WALL_LEFT holds the left
  wall into a corner where the lane turns right, the turn comes late, and a wall enters the 0.80 m swept path.
  Not a guard error.
- **The two PP stops were not clearance stops.**
  - The swept-path guard took longer than its 40 ms deadline (`physical_drive_mux.py:901`). The mux then stops
    fail-safe.
  - Guard compute time (MEASURED, `swept_path.compute_ms`):

    | run | p50 | p99 | max | samples ≥ 40 ms |
    |---|---|---|---|---|
    | 165106 | 4.7 ms | 18.2 ms | 51.7 ms | 2 (= the 2 stops) |
    | the other five 6 Dec AUTO runs | 3.6–5.3 ms | 12.6–19.6 ms | 23.6–36.5 ms | 0 |

  - The path's 0.33 m pinch at the west hairpin is real (5 Dec path), but these stops were 1–2 m past it, on
    the path.
  - Likely cause (hypothesis, not proven): CPU contention on the Jetson. The tuned AMCL runs 4000 particles ×
    240 beams. With `update_min_d` 0.025 m it updates on almost every scan at 1.0 m/s (40 updates/s wanted,
    30 Hz scans), next to the EKF, SLAM, PP and the guard.
  - **PROPOSED:** if it repeats, run AMCL with the default parameters (500 / 2000 particles, 120 beams). The
    overnight report says they also pass from the tape (D-A1).
  - The deadline itself stays (Zaid's file; no change proposed).

## 5. Wall driver wiggle at 1.0 m/s (lookahead 0.8 m)

Steering high-passed (1.5 s trend removed), on straights (MEASURED):

| run | speed | RMS rad | p2p rad | peak | yaw rate RMS rad/s |
|---|---|---|---|---|---|
| 153820 wall | 1.0 | **0.070** | 0.26 | 0.64 Hz | 0.29 |
| 154502 wall | 1.0 | 0.026 | 0.09 | 0.57 Hz | 0.11 |
| 143551 wall (5 Dec) | 0.7 | 0.033 | 0.11 | 0.32 Hz | 0.08 |
| 133415 wall (5 Dec) | 0.7 | 0.056 | 0.29 | 0.67 Hz | 0.15 |
| 170002 PP | 1.0 | 0.022 | 0.11 | 0.46 Hz | 0.11 |

- The kinematic sim (oval, lane 1.7 m, 0.15–0.25 s steering delay) does **not** reproduce it: 0.008 rad.
  - So it is not a loop-delay instability.
  - It is wall-fit noise on the real scans going straight into the steering, at a short lookahead.
- **Fix (commit `18bf821`, opt-in):**
  - New parameters `lookahead_gain_s` (default **0** = exactly the old fixed lookahead), `lookahead_v0_mps` 0.5,
    `lookahead_max_m` 1.6.
  - L = min(lookahead_max_m, lookahead_m + gain · max(0, v_cmd − v0)).
- **Open-loop replay on the 153820 scans (MEASURED), steering high-passed RMS on straights:**

  | gain | lookahead at 1.0 m/s | RMS | p2p |
  |---|---|---|---|
  | 0 | 0.8 m | 0.0545 rad | 0.22 rad |
  | 0.4 | 1.0 m | 0.040 rad (−26 %) | 0.14 rad |
  | 0.8 | 1.2 m | 0.036 rad (−34 %) | 0.12 rad |

  - The sim lap offset grows with the gain: 0.063 / 0.072 / 0.172 m.
- **PROPOSED:** `-p lookahead_gain_s:=0.4` for wall-driver laps at 1.0 m/s (mapping laps), after one check lap.
  Not active unless given (`SESSION_DRIVER_ARGS="-p lookahead_gain_s:=0.4" session.sh map 1.0`).

## 6. Brakes (MEASURED, `teleop_onset.py --brake-detail`)

| current | stops | speed m/s | brake → rest m | decel m/s² | motor peak / mean A | lock | fit (decel vs speed) |
|---|---|---|---|---|---|---|---|
| 5 A | 12 (130058, 130910, 132103, 145249) | 0.51–1.40 | 0.163–0.692 | 0.76–1.41 | 3.2–5.4 / 1.5–3.7 | none | **a = 0.43 + 0.73 v** (residual RMS 0.043) |
| 15 A | 9 (150843, 152200) | 1.30–1.88 | 0.474–0.793 | 1.68–2.23 | 10.8–14.2 / 4.5–6.5 | none | **a = 0.89 + 0.68 v** (residual RMS 0.089) |

- 151615 (2.0 m/s, 5 A, one run-up to 1.50 m/s) was not analysed.
- The supervisor gate: 145249's 1.40 m/s stop of 0.692 m passes its own-speed gate and counts for 1.0 (742792c).
  The 1.5 m/s AUTO gate needs 3 stops from ≥ 1.45 m/s at 5 A: **not met** (fastest 5 A stop 1.40 m/s).
- 15 A at up to 1.88 m/s: no lock, 2.23 m/s² at the highest speed.

### Faster ramp for the brake tests (P4, commit `49927a8`)

**What was measured (6 Dec accelerations, 7 runs, `/sensors/core`)**, at the 0.5 m/s² runner ramp:
- acceleration mean 0.55–0.63 m/s²;
- motor current while accelerating: mean 5.8–6.6 A, peak 9.3–12.6 A;
- battery input current ≤ 1.0 A (duty ≤ 0.17);
- cruise motor current 2.9–6.3 A;
- the highest motor current in any run: 22.3 A (145249), with no fault;
- 15 A braking: 2.23 m/s² with no lock.

**Limits:**
- In the VESC yamls, `current_max` 2 A is the current-*command* clip; it does not limit speed control.
- The firmware motor and battery limits (`l_current_max`, `l_in_current_max`) are **not in git**. Only
  `l_current_min` −15 A is recorded (T1 checklist row 11).

**Estimate (PROPOSED):** motor current mean ≈ 3 + 5.7·a A, peak ≈ 1.8 × mean:

| ramp | mean | peak |
|---|---|---|
| 1.0 m/s² | ~8.7 A | ~16 A |
| 1.5 m/s² | ~11.6 A | ~21 A |

- 21 A at 1.5 m/s² is the 6 Dec maximum.
- Traction: 1.0 m/s² uses < 50 % of the deceleration already braked without lock; 1.5 m/s² ~67 %.

**PROPOSED ramp: 1.0 m/s²** (1.5 m/s² only after a look at `l_current_max` in VESC Tool and the 1.0 m/s² run
currents).

**Code:**
- `run_test.py --ramp-accel X`: teleop_ps4 only, range (0.5, 1.5], in memory for that run.
- `vehicle_params.yaml` is not edited; AUTO never reads it.
- `run_info.json` records the override and the file value.
- `session.sh brake <v> <A> 1.0` passes it.

**Distances (PROPOSED estimates):** run-up = v²/(2·ramp); stop = v²/(2·a(v)) from the fits above (extrapolated
beyond 1.88 m/s); total = run-up + 0.5 s steady + stop + 0.5 m margin.

| target | run-up at 0.5 m/s² | run-up at 1.0 | run-up at 1.5 | stop 5 A | stop 15 A | total at 1.0 m/s², 5 / 15 A |
|---|---|---|---|---|---|---|
| 2.0 m/s | 4.0 m | **2.0 m** | 1.33 m | 1.06 m | 0.89 m | **4.6 / 4.4 m** |
| 2.5 m/s | 6.25 m | **3.13 m** | 2.08 m | 1.39 m | 1.21 m | **6.3 / 6.1 m** |

## 7. Brake table for AUTO (P6: checked, not enabled)

`brake_table: [0.0, 5.0, 0.7, 5.0, 1.0, 15.0, 2.5, 15.0]` stays a proposal.

What works today (checked):
- the converter parses the table;
- it interpolates by the commanded speed before the stop: 5 A at ≤ 0.7 m/s, 10 A at 0.85 m/s, 15 A at
  ≥ 1.0 m/s.

What is missing before AUTO could use it (not changed today):
1. **VESC clip:** every AUTO VESC yaml (`vesc_t3_erpm*.yaml`) has `brake_max: 10.0`. A 15 A table row would
   silently be 10 A in AUTO. It needs AUTO copies with `brake_max: 15.0`, like the teleop `_brake15` files.
2. **Gate stops from the same table:**
   - The supervisor counts every `*_teleop_ps4_v*_armed/teleop_onset.json`. It knows neither the live
     converter's table (published in `/t1b_stop_converter/status`) nor the table each brake run used.
   - run_info's `converter_params` does not record `brake_table` (MEASURED, 150843 run_info).
   - Needed:
     - the runner records `brake_table`;
     - table runs are analysed into their run folder only for the table AUTO will use;
     - the supervisor counts only stops whose recorded table equals the live one.
3. Today the 8–15 A runs go to `brake_table_<date>/` with `--out` (session.sh judge does this), so they never feed
   the 5 A gate (D-B2).

## 8. What the 10 Dec prep changed (branch `moatasem/real-car-tests`, after 742792c)

| commit | what | default |
|---|---|---|
| `b44c270` | `pure_pursuit_driver.py`: start fix (TRANSIENT_LOCAL pose, age from the motion start), replay `--no-refresh` / `--param` | new rule on; `amcl_age_from_motion_start:=false` = 6 Dec |
| `aed04ca` | `session.sh`: one command per phase, exact 6 Dec launch lines (self-test), tmux or log files, `judge` | new file |
| `49927a8` | `run_test.py --ramp-accel` (PS4 brake tests only) | not given = 0.5 from vehicle_params |
| `0f01f79` | `build_map.sh` + `map_checks.py`: mapping lap → map + racing path on the Jetson | new files |
| `18bf821` | `reactive_driver.py` `lookahead_gain_s` | 0 = unchanged |
| this doc + README | | |

**Not changed:**
- Moatasem's values: steering 0.349 / 0.315, servo clip 0.40–0.98, centre 0.685, brake 5 A, gain 8414, every
  speed cap, every VESC file, `vehicle_params.yaml`.
- No mux, guard or supervisor code. Nothing for Zaid to review in his files today.

### build_map.sh test on 153820 (P3, MEASURED)

| step | time |
|---|---|
| rsync | local, 0 s |
| C1 EKF + slam_toolbox (loop closing on; real-time bag play, 169 s bag) | 375 s |
| map checks | 4 s |
| racing line | 25 s |
| **total** | **404 s** |

- Origin = start pose (0.001, 0.000, 0.0°).
- Mean wall thickness 0.082 m, the same as `map_clean`.
- vs `map_clean`: rigid transform (0.095, 0.014, −2.79°).
- Walls after it: median **0.030 m**, p95 0.147 m; 69 % within 5 cm, 89 % within 10 cm.
- So "within ~5 cm" holds for the median; the p95 tail (corners, clutter outside the track) is ~15 cm.
- Path 23.56 m: clearance min **0.447 m** (none < 0.40 m).
- **But** the right curvature is 1.288 1/m = **103 % of the right lock**. That is the west hairpin again, tighter
  than on 5 Dec (99 %). PP cannot follow that point; `build_map.sh` now flags it.
- The `map_checks.py` ICP reproduces the overnight `T_clean_in_final` within 1.2 cm / 0.03°.

## 9. Open problems and decisions

| id | problem | proposal | who |
|---|---|---|---|
| D-10-1 | AMCL age from the motion start is the new default in PP | Accept (= the 6 Dec refresh loop, stricter than the 5.0 s override). `-p amcl_age_from_motion_start:=false` gives the 6 Dec rule | Moatasem |
| D-10-2 | Guard compute > 40 ms at 1.0 m/s with the tuned AMCL (165106, 2 stops) | Watch `compute_ms`; on a repeat, AMCL default params. Optionally run the mux at a higher priority (`nice`) | Zaid / Moatasem |
| D-10-3 | Ramp for the brake tests | 1.0 m/s² (`session.sh brake 2.0 15 1.0`); 1.5 only after checking `l_current_max` | Moatasem |
| D-10-4 | The racing path's west hairpin needs ≥ 99–103 % of the right lock | On the bigger track: check the `build_map.sh` flag; widen tight corners or re-drive the mapping lap wider | Moatasem |
| D-10-5 | Wall driver wiggle at 1.0 m/s | `lookahead_gain_s:=0.4`, after one check lap | Moatasem |
| D-10-6 | 2.0 / 2.5 m/s brake targets never reached | Needs ≥ 4.6 m (2.0) / 6.3 m (2.5) of straight at 1.0 m/s² | Moatasem |
| D-10-7 | 154502 bag on the laptop is truncated (`zstd: premature end`, last ~0.1 s lost, recovered in scratch) | Re-sync it from the Jetson with `rsync -av --checksum` | Moatasem |
| D-10-8 | Brake table for AUTO | Needs AUTO `_brake15` VESC files + table-aware gate (§7) | Moatasem, later |
| D-10-9 | Doubled-wall detection in `map_checks.py` | INFO only: a narrow island seen from both sides scores like a doubled wall. The wall flag is thickness > 12 cm | — |
