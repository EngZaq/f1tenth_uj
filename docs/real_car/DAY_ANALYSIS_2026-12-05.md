# 5 Dec 2026 car day: analysis of every run (offline, 6 Dec night)

All 12 runs of 5 Dec in `~/Data/real_car_evidence/real_car_tests/20261205_*`, plus the AMCL shadow record
`20261205_143329_amcl_shadow`. Nothing under `real_car_tests/` was modified. 134341 is read from its repaired `bag/`;
`bag_damaged/` was not touched. Plots: `~/Data/real_car_evidence/maps_20261205/analysis/`.

How the numbers were made:
- From the bags: the mux `/control/status`, `/reactive_driver/status`, `/t1b_stop_converter/status`,
  `/sensors/core`, `/odom_rf2o`, `/ekf/odom`, `/scan`.
- Speeds: VESC ERPM / 8414.
- Clearance: LiDAR returns against the car rectangle (vehicle_params footprint), on moving AUTO scans only.
- EKF health: normalised innovation squared (NIS) of each measurement against the live `/ekf/odom`. The
  expected mean is 1; a share above 3.84 of ≈ 5 % is consistent.

## Runs

| run | kind | target m/s | duration s | distance VESC / RF2O / EKF m | cruise VESC / RF2O / EKF m/s |
|---|---|---|---|---|---|
| 123815 | AUTO reactive | 0.30 | 815 | 68.1 / 73.9 / 68.5 | 0.30 / 0.29 / 0.30 |
| 125742 | teleop PS4 | 0.50 | 28 | 0.7 / 0.8 / – | 0.52 / 0.55 / – |
| 125818 | teleop PS4 | 0.50 | 93 | 0.6 / 2.1 / – | 0.52 / 0.53 / – |
| 130058 | brake test (L1) | 0.50 | 134 | 2.3 / 3.8 / – | 0.52 / 0.53 / – |
| 130910 | brake test (L1) | 0.70 | 116 | 2.9 / 3.6 / – | 0.73 / 0.75 / – |
| 131337 | teleop PS4 | 0.70 | 345 | 0.8 / 1.4 / – | – |
| 132103 | brake test (L1) | 1.00 | 128 | 5.3 / 8.4 / – | 1.04 / 1.05 / – |
| 132806 | AUTO reactive | 0.50 | 301 | 50.3 / 53.8 / 51.1 | 0.50 / 0.50 / 0.50 |
| 133415 | AUTO reactive | 0.70 | 264 | 23.8 / 24.1 / 23.8 | 0.70 / 0.70 / 0.70 |
| 134115 | AUTO reactive | 0.70 | 75 | 17.0 / 16.9 / 17.0 | 0.70 / 0.70 / 0.70 |
| 134341 | AUTO reactive (**mapping lap**) | 0.70 | 185 | 39.7 / **20.4** / 32.3 | 0.70 / **−0.12** / 0.64 |
| 143551 | AUTO reactive + AMCL shadow | 0.70 | 151 | 16.9 / 16.8 / 16.9 | 0.70 / 0.70 / 0.70 |

- RF2O distance in the teleop / brake runs is larger than the VESC's: the car was carried or pushed back to the
  start between stops (the VESC sees no wheel motion then).
- The bold 134341 values are the one real RF2O failure of the day; see "Odometry" below.

## AUTO stops

Plot: `day_auto_segments.png`.

| run | target | AUTO s | segments | EKF distance per segment m | end of every segment |
|---|---|---|---|---|---|
| 123815 | 0.30 | 232 | 8 | 7.2, 23.7, 3.8, 3.6, 15.7, 10.1, 0.8, 2.2 | `LATCH_STOP_FRONT_SCAN_NOT_CLEAR` (guard `MEASURED_OBSTACLE_IN_SWEPT_PATH`) |
| 132806 | 0.50 | 102 | 3 | 18.7, 8.7, 22.4 | two guard stops; the third ended by the operator (`DISARMED_OR_READY`) |
| 133415 | 0.70 | 35 | 1 | 23.5 | guard stop, nearest return 0.91 m at +6.5° |
| 134115 | 0.70 | 25 | 1 | 16.7 | guard stop at the **upper-right corner**, 0.95 m at +40.8° |
| 134341 | 0.70 | 58 | 1 | 31.7 | guard stop at the **upper-right corner**, 0.96 m at +24.8° (lap 2) |
| 143551 | 0.70 | 25 | 1 | 16.7 | guard stop at the **upper-right corner**, 0.96 m at +23.8° |

- **Every AUTO segment of the day ended in a mux stop on a measured return in the swept path.** The only
  exception is the operator ending 132806's third segment. No KILL; no contact.
- Mux reasons while AUTO was active: `PASS` 99.2–99.7 %, the rest `ZERO_REQUEST` (start of a segment).
- Three of the 0.7 m/s stops are the same corner. Diagnosis and fix: overnight report, item 4 (Task 3).
- Two stops, in 123815 and 132806, are on the straight. The driver steered −0.10 while the swept path saw only the
  unknown corridor and then a measured return ahead.
- 123815, 529.9–590 s: stops at 0.42, 0.27 and 0.27 m with 85 / 52 / 42 blocking returns (the car was re-armed
  close to a wall). The day's minimum clearance, **0.07 m** (left, t = 575.9 s), is inside that sequence, at 0.3 m/s.

## Waiver share and gaps

Plot: `day_clearance_waiver.png`.

| run | AUTO ticks under the low-visibility waiver | waived reason | unknown path width median / p95 / max m |
|---|---|---|---|
| 123815 | 48.9 % | `SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE` (2268) | 0.075 / 0.204 / 0.254 |
| 132806 | 58.0 % | same (1188) | 0.075 / 0.199 / 0.247 |
| 133415 | 63.5 % | same (440) | 0.076 / 0.201 / 0.249 |
| 134115 | 54.6 % | same (273) | 0.051 / 0.144 / 0.178 |
| 134341 | 58.3 % | same (670) | 0.059 / 0.194 / 0.263 |
| 143551 | 50.4 % | same (251) | 0.059 / 0.129 / 0.159 |

- About half of all AUTO driving passed only because of `auto_low_visibility_test` (the unknown-corridor waiver).
  Without it the car would not have moved.
- The unknown gaps it waived are narrow: p95 0.13–0.20 m, max 0.26 m.
- `SWEEP_INSUFFICIENT_MEASURED_COVERAGE` was never waived.

## Clearance (moving AUTO scans)

| run | min m (side) | p5 m | median m | share < 0.15 m |
|---|---|---|---|---|
| 123815 | **0.07** (left) | 0.29 | 1.09 | 0.0 % |
| 132806 | 0.30 (left) | 0.35 | 1.08 | 0.0 % |
| 133415 | 0.30 (left) | 0.34 | 1.08 | 0.0 % |
| 134115 | 0.31 (left) | 0.36 | 1.08 | 0.0 % |
| 134341 | 0.30 (left) | 0.35 | 1.08 | 0.0 % |
| 143551 | 0.30 (left) | 0.34 | 1.09 | 0.0 % |

- Right-side minimum 0.33–0.93 m.
- At 0.5–0.7 m/s the car never came closer than 0.30 m: the left wall at the island.

## Brakes (teleop L1, 5 A)

`teleop_onset.py --brake-detail` (new): `analysis/brake/<run>/teleop_brake.md`, plot `day_brake.png`.

| run | speed m/s | brake onset s | brake → rest m | commanded A | motor peak / mean A | wheel lock | decel m/s² |
|---|---|---|---|---|---|---|---|
| 130058 | 0.51–0.52 | 0.031–0.070 | 0.163–0.174 | 5 | 3.2–4.8 / 1.5–1.9 | no | 0.76–0.81 |
| 130910 | 0.72–0.73 | 0.032–0.048 | 0.253–0.278 | 5 | 5.1–5.2 / 2.2–2.5 | no | 0.95–1.04 |
| 132103 | 0.97–1.04 | 0.043–0.044 | 0.438–0.451 | 5 | 4.7–5.3 / 3.1–3.3 | no | 1.08–1.23 |

- The VESC delivers the commanded 5 A only as a peak. The mean is 30–65 % of it, and it grows with speed (back
  EMF).
- Gate (≤ 0.50 m): passed at all three speeds. The projection to 0.7 m/s from the 1.0 run is 0.20–0.23 m.
- Some VESC "braking" windows last only 0.05–0.09 s although the car decelerates for 0.7 s. The VESC reports
  braking only while its current exceeds its own threshold, so the duration is not a measurement of the brake.

## Odometry and EKF health

Plot: `day_odometry_agreement.png`.

| run | VESC vx NIS mean | RF2O vx NIS mean (> 3.84) | IMU wz NIS mean | VESC de-weighted while moving |
|---|---|---|---|---|
| 123815 | 0.01 | 0.53 (1.5 %) | 0.55 | 2.4 % |
| 132806 | 0.02 | 0.91 (1.5 %) | 0.39 | 2.6 % |
| 133415 | 0.00 | 0.29 (0.4 %) | 0.34 | 2.5 % |
| 134115 | 0.01 | 0.10 (0.1 %) | 0.65 | 4.1 % |
| 134341 | 0.27 | **17.1 (33 %)** | 0.90 | 1.5 % |
| 143551 | 0.00 | 0.07 (0.3 %) | 0.30 | 3.9 % |

- On every run except 134341, VESC, RF2O and the C1 EKF agree within 0.01–0.03 m/s at cruise.
- The R values are conservative: the NIS means are below 1.
- **134341, the mapping lap: the live RF2O read −0.12 m/s at 0.70 m/s for the whole drive.** RF2O vx NIS mean 17;
  path 20.4 m instead of 39.7 m.
  - The scans are fine. RF2O re-run offline on the same `/scan` messages reads **0.695 m/s** (VESC 0.700; RMS
    error 0.06 m/s).
  - The scans are not corridor-degenerate: forward information share 0.09–0.49 while moving, detector
    `scan_degeneracy.py`.
  - So the live RF2O node was in a bad state. Most likely it never recovered from being carried at ~18–25 s, where
    it read ±1 m/s spikes.
  - The live C1 EKF still made 0.64 m/s: the VESC dominated.
  - The live SLAM map (`final/map_lc_on`) was built on this RF2O odometry. That explains its ghost arc and the
    0.25 m slide AMCL had in the start corridor.
  - The clean C1 rebuild (`final/clean/map_clean.yaml`) uses the VESC + gyro + RF2O EKF from the raw sensors and
    does not have the problem.

## AMCL shadow (143551)

- The live AMCL was seeded at the closure start (−0.003, 0, 0) of `map_lc_on`. The car really stood at
  (−0.589, −0.033, −175.5°) in that frame: a **0.59 m / 175° seed error**. AMCL never recovered: true RMS 8.4 m.
- `amcl_compare.py`'s rigid fit hid the error by fitting the wrong frame onto the right track.
- Offline replays, the fix and the seeding procedure: overnight report, item 2 (Task 1). Figure:
  `maps_20261205/amcl/amcl_reference_live_tuned_143551.png`.

## Five findings

1. **Every AUTO segment ended in a guard stop.** At 0.7 m/s, three of four end at the same upper-right corner. The
   reactive driver turns too late there, because the far wall segment flips WALL_LEFT → BOTH.
2. **About half of AUTO driving needed the low-visibility waiver.** The waived gaps are narrow (p95 ≤ 0.20 m).
3. **The 5 A brake is fine up to 1.0 m/s** (0.45 m, no lock). The motor current is well below the command (mean
   1.5–3.3 A), so 8–15 A has headroom to test.
4. **The live RF2O failed for the entire mapping lap (134341)** while the scans were good. The final live map is
   distorted by it. A live RF2O-vs-VESC monitor would have caught it in 1 s.
5. **The live AMCL was seeded 0.59 m / 175° wrong.** It is not an AMCL tuning problem first: with the true seed,
   the default AMCL already passes on the final map.
