# Maps and odometry sources, compared offline (3 Dec 2026, laptop)

Offline analysis on the laptop. No car was run, no car stack was launched and no value was changed. The new tool
`tools/real_car_tests/odom_map_compare.py` read copies of the bags in a scratch folder, so the originals were not
touched. Its outputs are in [runs/maps_ekf_laptop/](runs/maps_ekf_laptop/): PNGs, plus every run's `summary.json` /
`summary.md` in `json/`.

**These are older runs (22 to 25 Nov: old steering servo, before the 2 Dec changes). They check the method; they do
not answer the question for today's car.** Today's answer needs the 3 Dec bags, which are on the Jetson. See
[Tomorrow on the Jetson](#tomorrow-on-the-jetson): one command.

## For Moatasem: what this means

### The five ways the car knows where it is

| Source | What it is | Its weak point |
|---|---|---|
| **(a) Wheel odometry** | Motor speed from the VESC (ERPM ÷ 8414 = m/s), plus a turn rate calculated from the servo command through the measured steering table. No IMU. | The steering model: servo centre, play in the linkage, a table measured only at 0.3 m/s. |
| **(b) VESC + gyro** (EKF variant A) | Same speed, but the heading comes from the BMI160 gyro (tilt-corrected, bias measured in the first still 2 s). | The VESC speed is wrong while braking (it drops to 0 while the car still rolls) and is a little high in tight turns. |
| **(c) RF2O** | Laser odometry: how much consecutive LiDAR scans moved. | It needs walls in view. It under-reads distance a little (about 2 %), and a lot in a featureless corridor (23 Nov). |
| **(d) C1 EKF** | Today's EKF config: VESC speed (trusted less while braking or slow) + gyro + RF2O speed. | It trusts "VESC = 0" as "standing still". If the car is carried, it thinks the car never moved. |
| **(e) SLAM** (slam_toolbox, rebuilt offline) | Matches every scan against the map it is building; "loop closing ON" also corrects old poses when it recognises a place again. | It needs a good odometry guess. **Here it is the REFERENCE, not ground truth**: nothing in these runs was tape-measured. |

### How good each one was, in numbers you can picture

Two clean 25 Nov hall drives (163135 and 164612: 46.5 and 46.9 m, about 1000° of turning each) and four clean 22 Nov
T3 circle runs (153713, 154013, 155039, 155155: 4 to 12 m, 260 to 720° each). Every track starts at the same pose as
the reference and is then left to drift; "cm per m" = how far off it ended, per metre driven.

| Source | Hall drives: end error | Hall: heading error at the end | Circles: end error | Heading per 360° turned (vs SLAM) | Verdict |
|---|---|---|---|---|---|
| (a) Wheel only | **26 and 34 cm per m** (12 and 16 m off) | **+148° and +218°** | 1.0 to 5.5 cm per m | -3.5° to **+23°** | Not usable alone. The heading from the steering model is far off. |
| (b) VESC + gyro | **0.7 and 0.8 cm per m** (35 and 39 cm after 47 m) | +0.1° and +1.6° | 0.6 to 2.5 cm per m | -0.5° to -2.5° | Very good. The gyro carries the heading. |
| (c) RF2O | 2.3 and 1.0 cm per m (106 and 47 cm) | -1.5° and +1.2° | 0.6 to 1.4 cm per m | -0.5° to -1.6° | Good where it sees walls; drifts more in the open hall. |
| (d) C1 EKF | **1.0 and 0.9 cm per m** (45 and 41 cm) | +0.1° and +1.6° | 0.1 to 2.0 cm per m | as (b) | Very good, and the best while braking (below). |
| SLAM, C1 odom, LC on | 0.1 cm per m from the reference (3 to 6 cm) | -1.0° and -1.5° | 0.1 to 2 cm per m | -0.2° to -3.6° | As good as the reference. |

How sure the reference is: the two loop-closed SLAM rebuilds (RF2O odom and C1 odom) differ from each other by
**3 to 17 cm RMS** in the hall and 2 to 6 cm in the circles. Differences smaller than that are not real findings.

- **Braking** (17 + 11 brake events in the hall at 0.3 m/s): after the brake command the car rolls about 4 to 5 cm.
  VESC-only tracks see 2.4 to 3.6 cm less than that (the sensorless speed drops to 0 too early). RF2O is within 0.5 cm,
  and **C1 within +0.3 to +0.6 cm**: the de-weighting works.
- **Distance and gain 8414:** at steady straight speed the VESC reads **0.995 to 0.996** of the SLAM speed. That
  implies a gain of 8375 to 8382, so **8414 is right within 0.5 %. Keep it.** Over a whole run the VESC reads 0.9 to
  2.2 % more than SLAM (starts and brakes), and **3 to 5 % more in tight circles**. Turning is expected to do this: base_link is the
  rear axle, and the front wheels run on a bigger circle (1 / cos 0.28 rad = 1.04). RF2O reads **2.2 to 2.4 % less
  than SLAM** over a whole hall run. Together that explains the 3 Dec "VESC 103.6 m vs RF2O 99.2 m (+4.4 %)" without
  any gain error. The 3 Dec bags will check this.
- **Gyro while standing:** +1.3 to +2.5° per minute (hall runs). Small, but it adds up over long waits.

### Which map is best, and why

- **slam_toolbox maps beat every "raw" map.** The SLAM maps have walls 14 to 18 cm thick and 1 % doubled. Projecting
  the scans at the best odometry pose without scan matching gives walls 45 to 53 cm thick, 11 to 37 % doubled. Even at
  the reference's own pose it gives 24 to 31 cm, because raw hits include people and grazing returns that SLAM clears.
  See the 2nd row of [the 164612 panel](runs/maps_ekf_laptop/20261125_164612_maps.png).
- **Loop closing ON with C1 odom = loop closing ON with RF2O odom** (same walls, 3 to 17 cm apart). The difference shows
  **without** loop closing: in 163135, SLAM with RF2O odom drifted 0.51 m RMS (0.78 m at the end), with C1 odom only
  0.19 m (0.14 m). C1 gives SLAM a better starting guess.
- **The maps repeat:** the two hall drives give walls **21 mm** apart (median; 96 % within 10 cm) after alignment, and
  the T3 runs give 25 to 29 mm ([overlay](runs/maps_ekf_laptop/group_hall25.png)). The corridor width comes out at
  1.63 m in two different runs (23 Nov: 1.73 m between the hand fits).

### What to use next (recommendations only, nothing applied)

1. **Next mapping drive: `odom_source` = the C1 EKF** (driven, never carried, RF2O running). Then rebuild offline with
   loop closing ON.
2. **Map for AMCL: an offline loop-closed rebuild of a driven run, never the live map.** 171417 RF2O LC on (2 Dec) is
   still the candidate. Tomorrow's run compares it with C1 LC on and checks that the three bend runs agree to about
   3 cm.
3. **Keep `speed_to_erpm_gain` 8414.**
4. **Never use the wheel / steering model for heading.**

## 1. Runs used

All four sensors were present in every run below. "Carried" = the reference moved while the VESC read 0 for ≥ 1 s;
the tool now finds and flags this. VESC-based tracks cannot follow a carried car, so those runs say nothing about the
sensors.

| Run | What | Moving / reference path | VESC / RF2O / C1 distance | Carried | Used for |
|---|---|---|---|---|---|
| 20261125_163135 | hall teleop, 0.3 m/s | 168 s / 46.53 m | 47.54 / 45.41 / 45.90 m | 0 | **all numbers** |
| 20261125_164612 | hall teleop | 164 s / 46.91 m | 47.31 / 45.89 / 46.49 m | 0 | **all numbers** |
| 20261122_153713 | T3 circles | 36 s / 10.09 m | 10.66 / 10.25 / 10.54 | 0 | **circles** |
| 20261122_154013 | T3 circles | 14 s / 4.01 m | 4.20 / 4.05 / 4.15 | 0 | **circles** |
| 20261122_155039 | T3 circles | 41 s / 11.88 m | 12.24 / 11.97 / 12.11 | 0 | **circles** |
| 20261122_155155 | T3 circles | 40 s / 11.47 m | 11.90 / 11.37 / 11.75 | 0 | **circles** |
| 20261122_154203 / 155252 / 155446 / 155807 | T3 circles | 48-71 s / 14-25 m | VESC 1-7 m short | 1.4 / 1.8 / 3.7 / 2.1 m | map overlay only |
| 20261125_161754 | hall walk | 77 s / 44.8 m | **0.00** / 40.0 / 7.4 | 48.8 m | failure mode (C1 when VESC = 0) |
| 20261123_171649 | corridor | 16 s / 3.4 m | **0.00** / 2.64 / 0.24 | 3.8 m | lane width only |
| 20261123_174200 | corridor teleop | 6 s / 0.94 m | 0.95 / 0.77 / 0.91 | 0 | lane width only (too short) |
| hall_loop_20261123_172534 | corridor hand push | 44 s / 4.18 m | 9.93 (unpowered) / 3.39 / 6.75 | - | lane width; no servo, so no wheel track |

Not used: 154108 (VESC 0 m), 162641 / 164446 / 170558 / 171342 / hall_loop 170907 (no motion or < 1.5 m),
T1 / T4 stand and straight runs (no turning, covered by Phase F).

## 2. Method (tool `odom_map_compare.py`)

- **Bag copy, never the original.** `analyze.read_bag` decompresses zstd bags next to the files, so the tool copies the
  bag into `<out>/<run>/work/bag` first and deletes the copy at the end (`--keep-bag` keeps it).
- **(a) wheel:** VESC ERPM ÷ `speed_to_erpm_gain` (vehicle_params, 8414). Steering angle from the servo command
  (`/sensors/servo_position_command`, or the converter status `servo` as a fallback) through the measured T3 table of
  that servo era: before 2 Dec `t1b_converter_t3_table.yaml` (old servo, centre 0.335); from 2 Dec
  `t1b_converter_teleop_t3_2dec.yaml` (new servo, centre 0.685, ends 0.40 → +0.349 / 0.98 → -0.315 rad). Turn rate
  = v · tan(δ) / 0.26 m.
- **(b) and (d):** robot_localization `ekf_node` replayed with the existing input builder
  (`ekf_shadow_replay.build_inputs` = the live `ekf_shadow_inputs.py` functions: YAW_MODE tilt, R values of 23 Nov,
  brake de-weighting), nodes `ekf_real_shadow` (A) and `ekf_real_shadow_c1` (C1) in one bag play, gyro bias / gravity
  from the first still 2 s. The C1 twist covariance is recorded for the NIS.
- **SLAM:** a new bag per odometry (scans + static TF + the source's odom → base_link; the recorded odom TF and live
  map → odom removed, as `ekf_map_rebuild.py`), then `hall_loop_map.build_variant` (repo `slam_toolbox.yaml`, rate 1)
  with loop closing off and on, for RF2O and for C1: 4 rebuilds per run, each in its own ROS domain (60+).
- **Comparison:** every track is moved rigidly so its pose at the motion start equals the reference pose. Then, on a
  0.1 s grid: position and heading error, RMS / max / end, distance on 0.5 s steps while moving, the heading scale (a
  fit of yaw increments, or the ratio of turned angles when the turn rate is constant as in circles), the drift while
  still, 2 s displacement after each converter brake command, tight-turn windows (|yaw rate| > 0.35 rad/s for ≥ 1.5 s),
  and the C1 NIS as in `ekf_r_nis.py`.
- **Maps "drawn by each sensor":** every 2nd scan while moving (1 in 15 while still), ranges 0.30 to 10 m, projected at
  that source's pose into one 5 cm grid in the reference frame. A cell with ≥ 3 hits counts as wall. The SLAM maps are
  resampled into the same grid, so all panels have the same scale and position.
- **Wall quality:** RANSAC line fits (≥ 1.5 m) on the reference SLAM map. For every map, on each of those walls, in
  0.25 m bins within ±0.40 m: thickness = spread of the wall cells (median over bins), "doubled" = a gap of more than
  0.10 m inside a bin's wall cells, coverage, and lane width between facing walls (parallel within 5°, 0.5 to 4 m
  apart).
- **Same place:** the reference wall cells of each run are aligned to the first run with point-to-line ICP. Agreement
  is the median distance and the share within 10 cm. (Point-to-point ICP stalls on walls sampled at the grid spacing,
  which the self-test caught.)
- **Self-test** (`--self-test`, no ROS): a synthetic 21.5 m lap round a block, with planted errors (VESC +4 %, gyro ×1.01
  and +0.1°/s, RF2O ×0.97 and yaw ×0.995), synthetic scans, a carried-car case and a missing-source case. It recovers
  gain 8768 (true 8751), gyro 1.0100 / +0.100°/s, RF2O 0.966 / 0.9950, lane width 1.70 m, and thicker walls for the
  drifted source (24 vs 15 cm), and passes the ICP (0.25 / -0.15 m / 4°) and doubled-wall checks.
- **Missing topics:** each source is skipped with a note (for example no servo topic → no wheel track; no RF2O → no
  C1 and no RF2O SLAM, reference falls back). A run whose VESC distance is far from the reference is flagged invalid
  for the VESC-based sources.

## 3. Results in detail

### 3.1 Errors against the reference (SLAM, RF2O odom, loop closing on)

End error in cm per m driven / RMS position error (m) / end heading error (°):

| Run | (a) wheel | (b) VESC + gyro | (c) RF2O | (d) C1 | SLAM RF2O LC off | SLAM C1 LC off | SLAM C1 LC on |
|---|---|---|---|---|---|---|---|
| 163135 (46.5 m) | 26.3 / 6.70 / +148 | 0.7 / 0.23 / +0.1 | 2.3 / 0.78 / -1.5 | 1.0 / 0.22 / +0.1 | 1.7 / 0.51 / -1.1 | 0.3 / 0.19 / -0.6 | 0.1 / 0.17 / -1.0 |
| 164612 (46.9 m) | 34.1 / 10.22 / +218 | 0.8 / 0.22 / +1.6 | 1.0 / 0.43 / +1.2 | 0.9 / 0.22 / +1.6 | 0.1 / 0.04 / -0.5 | 0.1 / 0.05 / -1.2 | 0.1 / 0.03 / -1.5 |
| 153713 (10.1 m) | 1.0 / 0.12 / -1.7 | 1.2 / 0.11 / +3.0 | 0.6 / 0.04 / +1.4 | 0.8 / 0.09 / +3.0 | 0.4 / 0.02 / +1.4 | 0.2 / 0.04 / +2.0 | 0.1 / 0.02 / +0.6 |
| 154013 (4.0 m) | 1.8 / 0.06 / +2.8 | 2.5 / 0.08 / +1.6 | 1.2 / 0.04 / +0.2 | 2.0 / 0.07 / +1.6 | 0.0 / 0.00 / 0.0 | 2.0 / 0.06 / +2.3 | 2.0 / 0.06 / +2.2 |
| 155039 (11.9 m) | 5.5 / 0.47 / +43.8 | 0.6 / 0.06 / -1.9 | 0.6 / 0.04 / -3.8 | 0.1 / 0.05 / -1.9 | 0.8 / 0.04 / -2.2 | 0.7 / 0.04 / -3.1 | 0.2 / 0.02 / -1.0 |
| 155155 (11.5 m) | 2.8 / 0.23 / -19.8 | 0.7 / 0.05 / +4.4 | 1.4 / 0.11 / +2.9 | 0.1 / 0.06 / +4.4 | 0.5 / 0.04 / +2.3 | 0.2 / 0.05 / +3.4 | 0.2 / 0.03 / +1.2 |

Heading scale against the reference (degrees per 360° turned; r = ratio of turned angles, because in circles the
bias cannot be separated) and drift while standing (°/min):

| Run (turned) | (a) wheel | (b) VESC + gyro | (c) RF2O | SLAM C1 LC on |
|---|---|---|---|---|
| 163135 (1027°) | -2.6, bias +0.80°/s, still +1.7 | **-0.5**, bias -0.030°/s, still +1.3 | -0.9, still +0.2 | -3.2 |
| 164612 (954°) | +14.8, bias +1.32°/s, still +11.1 | **-1.1**, bias -0.004°/s, still +2.5 | -1.3, still +0.4 | -3.6 |
| 153713 (659°) | +2.5 r | -1.2 r | -0.6 r | -0.2 r |
| 154013 (264°) | -3.5 r | -2.5 r | -0.5 r | -3.4 r |
| 155039 (715°) | +23.2 r | -0.5 r | -1.6 r | -0.3 r |
| 155155 (719°) | +11.1 r | -1.9 r | -1.5 r | -0.7 r |

- **Gyro vs RF2O:** both turn 0.5 to 2.5° per 360° less than SLAM, and they agree with each other within about 1° per
  360°. The 23 Nov tilt fix holds (C1 vs RF2O +0.02 %, results row "C1 replay in circles, IMU yaw from the tilt").
  Whether the remaining -1° per 360° belongs to the gyro or to SLAM cannot be decided without an external reference.
- **Wheel heading:** the error is not a scale. It is a bias of +0.8 to +1.3°/s while driving "straight", which points
  at the servo centre and the linkage play of the old servo. It drives the 150 to 220° end errors.

### 3.2 Distance and `speed_to_erpm_gain`

| Run | VESC / reference speed (basis) | Gain from cruise speed | VESC / reference distance (whole run) | RF2O / reference distance | RF2O / reference speed |
|---|---|---|---|---|---|
| 163135 | 0.996 (straight cruise 106 s) | 8382 | 1.022 | 0.976 | 1.000 |
| 164612 | 0.995 (straight cruise 111 s) | 8375 | 1.009 | 0.978 | 0.991 |
| 153713 | 1.040 (steady, in turns) | (turns) | 1.056 | 1.016 | 1.001 |
| 154013 | 1.027 | (turns) | 1.047 | 1.010 | 1.000 |
| 155039 | 1.026 | (turns) | 1.030 | 1.008 | 1.006 |
| 155155 | 1.032 | (turns) | 1.037 | 0.991 | 1.000 |

The hall runs show the gain at cruise. The circles show the turn effect: about +3 to +5 %, close to the rear-axle
geometry (+2 to +4 % at 0.25 to 0.28 rad) plus tyre scrub. That is also the "+2.9 % EKF path in circles" of the
23 Nov C1 circle row: the VESC speed is the wheels' speed, not the rear-axle speed, in a turn.

### 3.3 Braking and tight turns

2 s displacement after each converter `STOP_BRAKE` command (source minus reference, mean):

| Run (events, reference roll) | (a) wheel | (b) VESC + gyro | (c) RF2O | (d) C1 |
|---|---|---|---|---|
| 163135 (17, 4.0 cm) | -2.5 cm | -2.4 cm | -0.1 cm | +0.6 cm |
| 164612 (11, 4.7 cm) | -3.6 cm | -3.6 cm | -0.5 cm | +0.3 cm |
| T3 clean runs (4, 2.9 to 4.6 cm) | -0.2 to -4.0 cm | -0.1 to -3.9 cm | 0.0 to +0.5 cm | +0.7 to +1.1 cm |

Tight turns (|yaw rate| > 0.35 rad/s for ≥ 1.5 s) were rare in these runs: 2 and 3 in the hall runs (78° and 110°).
Their yaw scale was 0.991 for the gyro tracks, 0.994 to 0.998 for RF2O, and 0.92 to 0.93 for the wheel model. The T3
circles at 0.3 m/s run at 0.24 to 0.35 rad/s, just under the threshold; the heading scale above covers them.

### 3.4 C1 NIS and innovations (clean runs)

| Channel | NIS mean | p95 | share > 3.84 | Mean innovation |
|---|---|---|---|---|
| VESC vx (trusted) | 0.00 to 0.01 | 0.01 to 0.02 | 0 % | +0.0003 to +0.0007 m/s |
| VESC vx (de-weighted) | 0.01 to 0.02 | 0.04 to 0.11 | 0 % | +0.001 to +0.007 m/s |
| IMU yaw rate | 0.06 to 0.20 | 0.34 to 0.83 | 0 to 0.5 % | 0.0000 rad/s |
| RF2O vx | 0.10 to 0.52 | 0.46 to 0.94 | 0 to 0.6 % | -0.004 to -0.009 m/s |

This is the same picture as the 23 Nov NIS row: C1 is conservative and never overconfident. RF2O reads 4 to 9 mm/s
below the filter's speed, which matches its 2 % distance shortfall. **Failure mode (161754):** the car was carried
48.8 m with the VESC reading 0. C1 trusted the zero as standstill and logged 7.4 m. The RF2O NIS went to mean 7.3 and
p95 30 (7.4 % over 3.84), which is a usable live alarm for "RF2O says moving, VESC says still".

### 3.5 Map quality

Wall thickness in cm / doubled share on the reference's straight walls (8 walls of 3.5 to 12.2 m in the hall, 5 walls
in the T3 area):

| Map | 163135 | 164612 | 153713 | 155039 | 155155 |
|---|---|---|---|---|---|
| Scans at (a) wheel pose | 59 / 36 % | 79 / 18 % | 40 / 14 % | 47 / 37 % | 49 / 34 % |
| Scans at (b) VESC + gyro pose | 50 / 30 % | 49 / 11 % | 20 / 7 % | 20 / 1 % | 29 / 3 % |
| Scans at (c) RF2O pose | 48 / 24 % | 45 / 24 % | 25 / 10 % | 22 / 7 % | 31 / 0 % |
| Scans at (d) C1 pose | 53 / 37 % | 46 / 12 % | 23 / 6 % | 20 / 4 % | 29 / 3 % |
| Scans at the reference pose | 31 / 13 % | 24 / 3 % | 25 / 6 % | 19 / 2 % | 23 / 2 % |
| slam_toolbox RF2O, LC off | 18 / 2 % | 18 / 1 % | 20 / 3 % | 18 / 4 % | 29 / 6 % |
| slam_toolbox RF2O, LC on | 15 / 1 % | 16 / 1 % | 15 / 3 % | 17 / 1 % | 19 / 4 % |
| slam_toolbox C1, LC off | 20 / 1 % | 18 / 1 % | 20 / 6 % | 20 / 2 % | 29 / 1 % |
| slam_toolbox C1, LC on | 14 / 1 % | 16 / 1 % | 15 / 5 % | 18 / 4 % | 21 / 4 % |

Panels: [163135](runs/maps_ekf_laptop/20261125_163135_maps.png), [164612](runs/maps_ekf_laptop/20261125_164612_maps.png),
[155039](runs/maps_ekf_laptop/20261122_155039_maps.png), [153713](runs/maps_ekf_laptop/20261122_153713_maps.png); errors
over time: `*_errors.png` in the same folder. A run with carried segments, for comparison:
[155446](runs/maps_ekf_laptop/20261122_155446_maps.png). There even the reference map has thicker, partly doubled
walls (31 cm / 8 %).

- **Lane width in the map:** the hall and T3 areas have no facing walls within 4 m. In the 23 Nov corridor the
  reference maps give **1.63 m** (174200 and hand push 172534) and 1.74 m (171649). On 23 Nov the hand fits gave
  1.73 m ("Corridor map" row).
- **Agreement between runs of the same place** (reference wall cells, ICP-aligned):
  [hall](runs/maps_ekf_laptop/group_hall25.png): 164612 on 163135 **21 mm** median, 96 % within 10 cm (161754 is a
  carried walk through a much larger area: 3.0 m, not comparable);
  [T3 area](runs/maps_ekf_laptop/group_t3circles.png): 6 of 7 runs on 155039 at **25 to 29 mm**, 78 to 88 % within
  10 cm, but 155807 at 197 mm / 42 % (its reference map is partly doubled after the carried segments);
  [corridor](runs/maps_ekf_laptop/group_corridor23.png): 172534 on 174200 at 85 mm / 54 % (a short push; 171649 was
  carried: 769 mm).

## Tomorrow on the Jetson

The tool is committed locally on the laptop, **not pushed**. Get it onto the Jetson in one of two ways: push the branch
and pull there, or copy the one file. It uses only tools that are already on the Jetson (`hall_loop_map`,
`ekf_shadow_replay`, `ekf_shadow_inputs`, `ekf_map_rebuild`, `map_render`, `analyze`, `params`, `ekf_r_nis`).

```bash
# laptop -> Jetson (USB address; ftenth-desktop.local over Wi-Fi), if not pushed:
scp ~/Data/f1tenth_uj/tools/real_car_tests/odom_map_compare.py ftenth@192.168.55.1:~/f1tenth_uj/tools/real_car_tests/
```

On the Jetson, **with the car stack stopped** (the tool refuses while vesc_driver / rf2o / slam_toolbox / ekf_node /
mux / converter run):

```bash
cd ~/f1tenth_uj
source /opt/ros/humble/setup.bash && source install/setup.bash
source tools/real_car_tests/local_env.sh          # loopback only; the tool uses its own domains 60-69
python3 tools/real_car_tests/odom_map_compare.py --self-test
python3 tools/real_car_tests/odom_map_compare.py \
  20261203_135737 20261203_140146 20261203_140334 20261203_143421 20261203_143812 20261203_143942 20261203_144421 \
  20261202_171417 \
  --root ~/f1tenth_hw_evidence/real_car_tests \
  --out ~/f1tenth_hw_evidence/real_car_tests/odom_map_compare_20261203 --jobs 2 \
  --group straight=20261203_135737,20261203_140146,20261203_140334 \
  --group bend=20261203_143421,20261203_143942,20261203_144421
```

- Run ids are matched as prefixes under `--root`. Per run it takes about 2.3 × the bag length on the laptop (EKF
  replay, then SLAM in real time); `--jobs 2` runs two at a time. Expect roughly 30 to 45 minutes for the eight bags.
- Results: `<out>/summary.md` (all runs), `<out>/<run>/maps.png`, `errors.png`, `summary.json`, and
  `<out>/group_straight.png` / `group_bend.png` (+ `.json`) for the overlays of the runs in the same lane.
- The 3 Dec runs are matched to the new-servo steering table (`t1b_converter_teleop_t3_2dec.yaml`) by date.
  171417 (2 Dec) also uses it, because the new servo was fitted that day.
- If something fails: `<out>/<run>/worker.log`, and `<out>/<run>/work/slam_*.log`, `ekf_*.log`. A re-run reuses the
  EKF and SLAM outputs already in `work/` and redoes only the comparison. Delete `work/` to start clean.

**Or copy the bags to the laptop** and run there (faster, `--jobs 3`):

```bash
# on the laptop
mkdir -p ~/Data/real_car_evidence/real_car_tests
for r in 20261203_135737 20261203_140146 20261203_140334 20261203_143421 20261203_143812 20261203_143942 \
         20261203_144421 20261202_171417; do
  rsync -av --exclude 'slam_map' "ftenth@192.168.55.1:f1tenth_hw_evidence/real_car_tests/${r}_*" \
    ~/Data/real_car_evidence/real_car_tests/
done
source /opt/ros/humble/setup.bash && source ~/Data/f1tenth_uj/install/setup.bash
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1; unset CYCLONEDDS_URI
cd ~/Data/f1tenth_uj
/usr/bin/python3 tools/real_car_tests/odom_map_compare.py \
  20261203_135737 20261203_140146 20261203_140334 20261203_143421 20261203_143812 20261203_143942 20261203_144421 \
  20261202_171417 \
  --root ~/Data/real_car_evidence/real_car_tests --out ~/Data/real_car_evidence/odom_map_compare_20261203 --jobs 3 \
  --group straight=20261203_135737,20261203_140146,20261203_140334 \
  --group bend=20261203_143421,20261203_143942,20261203_144421
```

(`/usr/bin/python3` on the laptop: the plain `python3` there is pyenv 3.6, which has no rclpy.)

What to read first in tomorrow's output:
1. The VESC / reference speed in straight cruise. Is 8414 still right with today's car?
2. The heading scale of the gyro and of RF2O in the bend runs.
3. The lane widths of the straight lane (the "0.68 / 0.72" note) and of the bend.
4. The agreement within each group.
5. 171417: SLAM RF2O LC on vs C1 LC on, to pick the AMCL map.

## Recommendations (nothing applied)

1. **Mapping odometry: use the C1 EKF as `odom_source` on the next mapping drive** (driven, not carried; RF2O
   healthy).
   - Evidence: hall end error 0.9 to 1.0 cm per m vs RF2O 1.0 to 2.3; SLAM without loop closing drifted 0.19 m RMS on
     C1 vs 0.51 m on RF2O (163135); C1 is best in braking (+0.3 to +0.6 cm vs -2.4 to -3.6 cm without RF2O).
   - Risk: when the VESC reads 0 but the car moves (lifted, pushed with the motor off, carried), C1 stays put
     (161754: 7.4 of 44.8 m). Map only while driving, and watch the RF2O NIS / RF2O-vs-VESC disagreement.
   - Check first: the 3 Dec bags (new servo, today's lanes) with the command above.
2. **AMCL map: an offline loop-closing rebuild of a driven run.** C1 odom and RF2O odom give the same map with loop
   closing on (walls 14 to 16 cm, 1 % doubled, 3 to 17 cm apart). Keep 171417 RF2O LC on as the candidate until the
   3 Dec comparison. Use the live map never (2 Dec: doubled).
3. **`speed_to_erpm_gain`: keep 8414.** At cruise the VESC reads 0.995 to 0.996 of SLAM (implied 8375 to 8382).
   The excess in whole runs comes from starts / brakes (+1 to +2 %) and turns (+3 to +5 %), not from the gain.
4. **Proposal for a later EKF step (not now): VESC speed in tight turns.** Either scale VESC vx by about cos δ (needs
   the steering in the inputs node) or de-weight it while |steering| > 0.2 rad. Evidence: VESC / SLAM 1.026 to 1.040
   in the clean circle runs (up to 1.048 in the others). Test offline with this tool before any change.
5. **Proposal: a standstill yaw-rate update** (yaw rate 0 with a small variance when the VESC reads 0 and RF2O is
   still). Evidence: the gyro drifts +1.3 to +2.5°/min while standing; C1 has nothing that stops it. Check on the 3 Dec
   bags first: how long were the waits?
6. **Wheel / steering model: do not use it for heading.** End errors 26 to 34 cm per m, with a +0.8 to +1.3°/s bias
   on straights. If it is ever needed (for example IMU failure), re-measure the servo centre on the new servo first.
7. **For future evaluation runs: do not carry the car while the bag records,** or note when it was carried. The tool
   finds carried segments, but the VESC-based tracks are lost from that moment on.

## Open questions

- **Absolute scale.** Every number here is relative to slam_toolbox. A tape-measured distance (for example a 10 m
  straight in the lane, marked at both ends) would fix the scale of all sources at once and settle the remaining
  -1° per 360° between the gyro / RF2O and SLAM.
- Is the tight-turn VESC excess (3 to 5 %) the same with the new servo and the TPU links? The 3 Dec bend runs will show it.
- Why does RF2O lose 2.2 to 2.4 % of the distance in the open hall when its cruise speed matches SLAM? Turns,
  accelerations or far walls? `errors.png` shows where; not separated yet.
- The tight-turn threshold (0.35 rad/s) is just above the T3 circles at 0.3 m/s. Lower it to 0.25 if the bend runs
  also fall below it.
- Reference refinement: the reference path is slam_toolbox's online pose, not its final optimised graph. Matching
  every scan to the final map would tighten it (estimated 2 to 5 cm). Not needed for the decisions above.
