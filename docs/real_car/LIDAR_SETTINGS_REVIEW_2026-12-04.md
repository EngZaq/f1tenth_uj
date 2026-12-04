# LiDAR settings review (4 Dec 2026)

Read-only review. No car, no ROS stack, no setting, config or code changed. Facts come from the repo at `5de3030`
(branch `moatasem/real-car-tests`), `git log` / `git blame`, the real-car docs, and **a few new checks on scratch copies
of the 22, 23 and 25 Nov laptop bags** (marked "bag check 4 Dec"). The 3 Dec bags are on the Jetson and were not read.

---

## For Moatasem: what this means

**How the LiDAR data flows.** The LakiBeam spins at 30 Hz. Each turn it sends 1440 distances, one every 0.25°, all
the way round. Only 270° of that can see anything: the 90° behind the car is always empty. When a beam gets nothing
back, the driver writes `inf` ("no return"). Seven programs read this `/scan`:

1. **mux:** the safety gate in front of the motor.
2. **path guard:** checks the 0.8 m ahead of the car for the steering it is about to use.
3. **reactive driver:** follows the walls.
4. **RF2O:** laser odometry.
5. **slam_toolbox:** the map.
6. **AMCL:** shadow localisation (output not used yet).
7. **Our analysis tools.**

**What is in good shape:**
- **The scan format.** 1440 beams, 0.25°, ~29.7 Hz, `inf` means no return, intensities included. The usable field of
  view (−135.75° to +134.25°) was measured from the bags.
- **The LiDAR's forward position x = 0.215 m.** It is identical in all seven places that use it.
- **The body size.** Identical in the path guard, the runner and `vehicle_params.yaml`.
- **No program treats a no-return as free space or as an obstacle.** It is either "unknown" (mux, guard, driver) or
  skipped (RF2O, SLAM, AMCL, maps). This is the most important consistency check, and it passes.

**What has never been measured, but is in use:**
1. **LiDAR yaw = 0** (does the sensor's 0° point exactly along the car?). `tf.launch.py` says "unverified: box test
   pending", but `vehicle_params.yaml` labels the whole block CONFIRMED.
   - One hint: the field of view is not centred on 0°. It is shifted −0.75° (3 beams).
   - At 1 m that is ~1.3 cm sideways: small, but nobody has checked it.
2. **LiDAR height z = 0.150 m.** It is an old estimate ("not remeasured"). The scan plane is 0.15 to 0.18 m above the
   floor, depending on whether that 0.150 was measured from the floor or from the rear axle. Anything lower than that
   (a low duct, a shoe box) is not seen at all.
3. **Almost every gate threshold is a chosen value, not a measured one:**
   - mux: 0.75 / 0.90 visibility, 0.80 m stop;
   - path guard: 2 cm unknown width, 72 % coverage, 0.8 m look-ahead;
   - driver: lane 1.1 m, wall 0.55 m, the 60° wall limit;
   - SLAM / AMCL: library or simulator defaults.

   That is normal at this stage. The table says which is which.

**What I found that you may not know:**
- **In AUTO, the mux's 90 % "front visibility" value does not stop the car.** In AUTO only the path guard decides. The
  90 % number is computed and published, nothing more (MANUAL does use its 75 %).
- **The "no-return" gaps that needed the waiver are mostly geometry, not dark objects.** Bag check 4 Dec, 23 Nov
  corridor (walls ~0.8 m each side, like the 3 Dec lanes):
  - side-wall returns are ~100 % at bearings beyond ±24°;
  - they drop to 3 to 42 % at ±8° to ±16°, where the beam meets the wall at a grazing angle 2.3 to 3.7 m away;
  - straight ahead, the far end of the corridor returns only 6 to 24 % of the time.

  Those near-straight beams are exactly the ones that cross the car's 0.8 m path. So in a straight lane, the path
  guard sees an "unknown" wedge straight ahead even when nothing is there. Across the hall bags, the beams with no
  return almost never sit next to a near return: 0.0 to 0.2 % have a neighbour closer than 1.2 m (median neighbour
  2.9 to 7.9 m).
- **What this does not prove.** A dark, shiny or round object inside that wedge might also give no return, and then
  it would be hidden there. That has never been tested on this car. The 5 Dec procedure in section 4 tests exactly
  that, by putting real targets in the wedge.
- **The LiDAR's own firmware filter is on (level 3).** That level includes a "shadow" filter that removes returns at
  steep angles and edges. It may be removing some of the grazing returns. That is a sensor setting; changing it is
  your decision.
- **Only the T3 runner uses the own-car self-mask.** RF2O, SLAM, AMCL, the mux, the guard and the driver all accept
  returns down to 0 m. Today this is harmless: bag check 4 Dec found 55 own-car returns per scan on 22 Nov and none on
  23 / 25 Nov, so the XT60 leads were tucked in. Nothing would catch it if something on the car came loose again.

**Your decisions are in section 5;** the settings that need no action are in section 6.

---

## 1. How to read the tables

- **origin:**
  - MEASURED = a test or run on this car backs it (the test is named);
  - ASSUMED = a guess or plan value;
  - DEFAULT = the library or upstream default, untouched;
  - COPIED = taken from another file.
- **set by** = git author, commit, date.
  - Commits marked † carry a `Co-Authored-By: Claude` line (written in a Claude Code session under the author's git
    user).
  - Upstream code is in git submodules: the LakiBeam driver `b630fb3` (Richbeam, 8 Feb 2025) and RF2O `b38c68e`
    (MAPIRlab, 28 Apr 2023). Both are unmodified (`git status` clean).
- Paths are relative to the repo root. Line numbers are at `5de3030`.

---

## 2. Settings, one table per component

### 2.1 LiDAR hardware and driver

Model LakiBeam1 (device readback, 5 Nov, `docs/LAKIBEAM_L1_RELIABILITY_2026-11-05.md`). Driver = Richbeam's
upstream ROS 2 driver, launched by `src/f1tenth_bringup/launch/sensors.launch.py` →
`src/hardware/lakibeam1/launch/lakibeam1_scan.launch.py`.

| setting | value | file:line | what it does | set by | origin | risk / note |
|---|---|---|---|---|---|---|
| model / optics | LakiBeam1; 270° optical window; 25 m at 70 % reflectivity, ≥ 15 m at 10 %; ±2 cm typical; spot 6 mm + 8.5 mrad × range | manual p.9, 27-30 (docs/LAKIBEAM_MANUAL_ENGINEERING_FINDINGS_2026-11-05.md) | What the sensor can physically do. | Zaid (docs, 5 Nov) | MEASURED (device GET 5 Nov: model, 30 Hz, 1800 RPM, 0.25°) + datasheet | Range at low reflectivity is only "≥ 15 m": dark surfaces return less. |
| `scanfreq` | "30" (Hz) | lakibeam1_scan.launch.py:95-98 | Rotation rate; the driver PUTs it to the sensor at start-up. | Richbeam upstream | DEFAULT | 0.25° resolution at 20-30 Hz, 0.1° at 10 Hz. Recorded 29.65-29.93 Hz (bag check 4 Dec). |
| `filter` | "3" | lakibeam1_scan.launch.py:91-94 | On-sensor filter: 0 off, 1 smoothing, 2 scan-shadow (veiling), 3 = 1 + 2. | Richbeam upstream | DEFAULT. Read back 5 Nov: level 3, min_angle 10, max_angle 170, window 90, neighbors 0 | The driver code shown never sends `filter` to the sensor (only scanfreq, laser_enable, scan range): the level is whatever the sensor stores. **The shadow filter can delete returns at steep angles and edges**: a candidate cause of grazing-angle no-returns (section 4). |
| `scan_range_start` / `_stop` | "45" / "315" (sensor degrees) | lakibeam1_scan.launch.py:103-110 | Optical window sent to the sensor. | Richbeam upstream | DEFAULT; result MEASURED 22 Nov (FOV row in 2.3) | 270° = the whole optical window; nothing to gain. |
| `angle_offset` | 0 | lakibeam1_scan.launch.py:87-90 | Rotates `angle_min` / `angle_max` in whole degrees. | Richbeam upstream | DEFAULT | Integer degrees only, so not usable for a sub-degree yaw fix; use the TF yaw instead. |
| `inverted` | false | lakibeam1_scan.launch.py:71-74 | Reverses the beam order (upside-down mounting). | Richbeam upstream | DEFAULT | Correct for an upright unit (left = +, checked by the 22 Nov self-mask on the left leads). |
| `frame_id` / topic | `laser` / `scan` | sensors.launch.py:37-38 | Frame and topic names. | Zaid 477ef27, 23 Sep | ASSUMED (naming) | — |
| host / sensor IP, port | 192.168.198.1 / 192.168.198.2 / 2368 | sensors.launch.py:72-85 | Ethernet link to the sensor. | Zaid 477ef27, 23 Sep | MEASURED (works; "verified physical Ethernet", 5 Nov doc) | The upstream launch default 192.168.198.2 matches. |
| `range_min` / `range_max` in the message | 0.0 / 100.0 | src/hardware/lakibeam1/src/lakibeam1_scan.cpp:199-200 | Hard-coded in the driver, not the sensor's real limits. | Richbeam upstream | DEFAULT | **100 m is fake.** Every consumer that trusts `scan.range_max` accepts any finite value. Harmless today (real returns stop at ~25 m), but no consumer uses the real range. |
| no-return encoding | raw 0 → `+inf`, intensity 0 | lakibeam1_scan.cpp:208-213 | A beam with no echo becomes +inf. | Richbeam upstream | DEFAULT; MEASURED (bag check 4 Dec: 0 zeros, 0 NaN, 0 −inf; every no-return has intensity 0) | Good: `inf` = unknown; never a distance. |
| angles | `angle_min` −180°, `angle_max` +180°, `angle_increment` 360°/N | lakibeam1_scan.cpp:194-196 | Beam i is at −180° + i × 0.25°. | Richbeam upstream | DEFAULT; MEASURED N = 1440 in every scan of 4 bags | `angle_max` is 180°, while the last beam is at 179.75°. Only RF2O cares (2.8). |

### 2.2 The published `/scan`, as recorded

Bag check 4 Dec: `20261125_163135` (hall), `20261123_174200` (corridor), `20261122_153713` (T3). Also the 14 Nov
baseline and the 5 Nov device tests.

| property | value | origin | note |
|---|---|---|---|
| beams / step | 1440 / 0.250° | MEASURED (all scans, 3 bags; baseline 14 Nov) | One old bag had 768 / 1248-beam scans (F-09, before 14 Nov); none since. The path guard refuses < 1000 beams. |
| angle range | −180.00° … +180.00° (beam 0 at −180°) | MEASURED | — |
| rate | 29.65 / 29.92 / 29.93 Hz | MEASURED | The runner preflight needs ≥ 25 Hz. |
| `range_min` / `range_max` | 0.00 / 100.0 | MEASURED | See 2.1. |
| intensities | 1440 per scan; drop with range: median ~90 at 0.3-1 m, ~45 at 2-4 m, ~25-30 beyond 4 m; 0 on no-returns | MEASURED | No safety or mapping consumer uses intensities. |
| usable FOV | −135.75° … +134.25° (1080 beams); 1 beam outside ever returned | MEASURED 22 Nov (lidar_self_mask.py, 2598 still scans), re-seen 4 Dec | The centre of the window is at −0.75°, not 0° (see 5.2). |
| valid share inside the FOV | hall 0.82 (front ±20°: 0.76); T3 area 0.84 (0.86); corridor 0.88 (front ±20°: **0.23**) | MEASURED (bag check 4 Dec) | The corridor front is low because of grazing walls plus a far end (section 4). |

### 2.3 Mounting: TF, vehicle_params, self-mask, field of view

`base_link` = centre of the rear axle (x forward, y left, z up).

| setting | value | file:line | what it does | set by | origin | risk / note |
|---|---|---|---|---|---|---|
| TF x | 0.215 m | src/f1tenth_bringup/launch/tf.launch.py:27 | LiDAR 0.215 m ahead of the rear axle. | Zaid 811e55d, 4 Nov (was 0.195) | MEASURED by hand ("measured by hand", tf.launch.py:9); baseline 14 Nov CONFIRMED | — |
| TF y | 0.0 | tf.launch.py:28 | On the centreline. | Zaid 98a154c, 17 Oct | ASSUMED (nominal) | Not measured; 1 cm off = 1 cm lateral error in every scan point. |
| TF z | 0.15 | tf.launch.py:29 | LiDAR height above the rear-axle centre. | Zaid 98a154c, 17 Oct | ASSUMED (physical_vehicle.yaml: "Existing estimate, not remeasured"; manual doc: "provisional … not the optical-origin measurement") | 2D software ignores z. Physically the scan plane is 0.15 m above the floor if 0.15 was measured from the floor, or 0.18 m if from the axle (axle 0.0325 m up). That decides what low objects are missed. |
| TF roll / pitch | 0 / 0 | tf.launch.py:30-31 | Level scan plane. | Zaid 98a154c, 17 Oct | ASSUMED | The manual allows ±1° beam tilt: ±1.7 cm height change at 1 m, ±8.7 cm at 5 m. 22 Nov checked that the beam does not hit the floor (wall at 6.4 m, sd 2-7 mm). |
| TF yaw | 0 | tf.launch.py:32-33 | Sensor 0° = car forward. | Zaid 98a154c, 17 Oct | **ASSUMED** ("yaw unverified: box test pending") | FOV centre −0.75° is a hint of a ~0.75° offset (section 5). |
| `lidar.x_m / y_m / z_m / yaw_rad` | 0.215 / 0.0 / 0.150 / 0.0 | config/real_car/vehicle_params.yaml:21-25 | Single source of truth for the test tools. | Moatasem d1e0c70†, 14 Nov | COPIED from tf.launch.py; the block header says "CONFIRMED, baseline 14 Nov" | **Label mismatch:** only x was confirmed; y / z / yaw are the same assumed values. |
| `lidar.fov_min_deg / fov_max_deg` | −135.75 / +134.25 | vehicle_params.yaml:26-28 | The beams that can ever return; the rest are blind. | Moatasem 92f630d†, 22 Nov | MEASURED (T3 rehearsal 20261122_150925, 2598 still scans) | Used by run_test.py T3 only (2988, 3935). |
| `lidar.self_mask` | [96, 114, 0.30], [116, 135, 0.30] (deg, deg, m) | vehicle_params.yaml:29-34 | Returns closer than 0.30 m in these sectors are the car (yellow XT60 leads). | Moatasem 92f630d†, 22 Nov | MEASURED (still scan 20261122_150925, lidar_self_mask.py; range cap 0.30 approved) | **Used only by run_test.py T3** (clearance and visibility). Bag check 4 Dec: 22 Nov T3 = 55 returns < 0.30 m per scan at 119.75-134.25° (median 0.076 m); 23 / 25 Nov = 0 per scan, so the leads were tucked in. |
| `physical_vehicle.yaml` lidar | 0.215 / 0.000 / 0.150 / 0.000 | src/f1tenth_bringup/config/physical_vehicle.yaml:16-20 | Second copy of the mount, read by older tools (tools/physical_geometry.py, physical_calibration_precheck.py). | Zaid 811e55d, 4 Nov | COPIED / ASSUMED (z "not remeasured", yaw "nominal") | Same numbers; a second source of truth to keep in step. |
| `ground_check.front_window_deg` | 3.0 | vehicle_params.yaml:130 | Runner: median range in ±3° = distance to the wall ahead. | Moatasem d1e0c70†, 14 Nov | ASSUMED | Fine for a perpendicular wall. |
| `t4.mux_sector_deg` / `t4.mux_gate_m` | 20.0 / 0.80 | vehicle_params.yaml:133-134 | Runner copy of the mux's ±20° sector and 0.80 m stop. | Moatasem 54fdd62† / 2ee33c6†, 20 Nov | COPIED from the mux | Must follow the mux if it ever changes. |
| `t4.wall_fit_deg` | 10.0 | vehicle_params.yaml:140 | analyze.py: wall line fit in ±10° (distance and heading to the wall). | Moatasem 54fdd62†, 20 Nov | ASSUMED | — |
| `t3.clear_margin_m` / `visibility_margin` / `low_visibility_manual_min_front_valid` | 0.30 / 0.05 / 0.35 | vehicle_params.yaml:161, 163, 151 | T3 arm checks: nothing within reach + 0.30 m; visibility ≥ mux threshold + 0.05; T3-only reduced MANUAL threshold. | Moatasem 4496414† 21 Nov, 770e2e4† 22 Nov | ASSUMED (0.35 = Zaid's floor; hall 0.44-0.65 measured 22 Nov) | T3 only. |

### 2.4 Mux, `src/f1tenth_bringup/scripts/physical_drive_mux.py` (Zaid's file)

| setting | value | file:line | what it does | set by | origin | risk / note |
|---|---|---|---|---|---|---|
| `SCAN_TTL` | 0.22 s | :33 | A scan older than this counts as missing. | Zaid eb8eeeb, 5 Nov | ASSUMED (~6.5 scan periods) | — |
| front sector | ±20° around laser 0° | :128 | Window for `front_evidence`. | Zaid eb8eeeb, 5 Nov | ASSUMED | Laser frame, not base_link: the same thing only if yaw = 0. |
| valid return | finite and `range_min < d ≤ range_max` (0 < d ≤ 100) | :133-136 | What counts as "measured". | Zaid eb8eeeb, 5 Nov | — | No minimum distance: an own-car return counts as an obstacle. |
| `manual_min_front_valid` | 0.75 (floor 0.75; with `manual_allow_reduced_visibility` 0.10) | :484, :537-539; launch real_car_test.launch.py:63-87 | MANUAL stops if fewer than 75 % of the ±20° beams return. | Zaid eb8eeeb 5 Nov; floor 0.10 Moatasem 0eae65f† 23 Nov (was 0.35) | ASSUMED (5 Nov doc: the 90 % rule had been "arbitrary"; 81-93 % measured then) | In `safety_mode teleop` it only warns (Moatasem, 28 Nov). |
| `auto_min_front_valid` | 0.90 (refuses < 0.90) | :488, :543 | Fraction threshold used when the mux is in AUTO. | Zaid eb8eeeb, 5 Nov | ASSUMED | **Computed but not used to stop in AUTO:** in AUTO only the path guard decides (`request_scan_ok = path_ready`, :810-812). Its result is only published in the status. |
| front obstacle stop | 0.80 m (nearest finite in ±20°) | :119, :142, :771 | MANUAL stops if any return in ±20° is closer than 0.80 m. | Zaid eb8eeeb, 5 Nov | ASSUMED (5 Nov doc: "conservative software diagnostic, not proven physical collision safety") | MANUAL only. AUTO uses the swept path instead (2.5). |
| `auto_low_visibility_test` | false (launch `:=true` on 3 Dec) | :50-60, :499 | AUTO only: the two no-return verdicts (`SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE`, `SWEEP_INSUFFICIENT_MEASURED_COVERAGE`) do not stop. | Moatasem baf3960†, 2 Dec (for Zaid's review) | ASSUMED (decision: option b) | Carried 54 % of active ticks on 3 Dec (section 4). |
| `AUTO_LOW_VISIBILITY_MAX_SPEED` | 0.30 m/s | :59 | The waiver is refused at start-up above this cap. | Moatasem baf3960†, 2 Dec | ASSUMED (Moatasem's condition) | Raising it is gated on section 4. |
| guard compute deadline | 40 ms → `SWEEP_COMPUTE_DEADLINE_EXCEEDED` | :783-786 | No stale clearance on a slow loop. | Zaid c0a83f1, 5 Nov | ASSUMED | Measured guard time 2-4 ms (2 Dec replay). |
| scan size checks | ≥ 100 beams, ≥ 40 in ±20° | :121, :130 | Rejects broken scans. | Zaid eb8eeeb, 5 Nov | ASSUMED | — |

### 2.5 Path guard, `src/f1tenth_bringup/scripts/physical_path_guard.py` (Zaid's file)

All constants come from Zaid's ff966e9 (5 Nov). The guard takes the steering the driver wants and sweeps the car's body
(plus a margin) along 0.8 m of that arc. Then it asks of every beam in the front ±90°: "does this beam cross the swept
body?"

| setting | value | file:line | what it does | origin | risk / note |
|---|---|---|---|---|---|
| `LIDAR_X_M` / `LIDAR_Y_M` | 0.215 / 0.0 | :12-13 | Where the beams start in the car frame. | COPIED (TF) | Hard-coded, not read from vehicle_params; reactive_driver's self-test checks x and the wheelbase agree. |
| `WHEELBASE_M` | 0.260 | :11 | Arc curvature = tan(steer) / wheelbase. | MEASURED (baseline 14 Nov) | — |
| body box | rear −0.040, front 0.305, half-width 0.0985 m | :14-16 | The car's footprint. | MEASURED (baseline 14 Nov: 0.345 × 0.197 m, bumper 0.305) | Matches vehicle_params exactly. |
| `EXTRA_MARGIN_M` | 0.080 | :17 | Inflates the body by 8 cm on every side. | ASSUMED | — |
| `LOOKAHEAD_TRAVEL_M` | 0.80 | :18 | Length of the swept arc. | ASSUMED | Farthest body point = 0.8 + 0.305 + 0.08 = 1.185 m from the axle = **0.97 m from the LiDAR**. That is why all 9 AUTO stops on 3 Dec happened at 0.967-0.990 m: the first time a return entered the look-ahead. Scale it with speed above 0.5 m/s (AUTO_DAY rec. b3). |
| sector | \|bearing\| ≤ 90° | :78-79 | Only front beams are checked. | ASSUMED | Inside the FOV; the self-mask sectors (96-135°) are outside it. |
| `UNKNOWN_START_M` / `UNKNOWN_END_M` | 0.18 / 1.20 m | :22-23 | A no-return beam counts only where it crosses the swept body between 0.18 and 1.20 m from the LiDAR. | ASSUMED | The "width" of an unknown gap is measured at that crossing (≤ 1.2 m), not where an object really is. |
| `MAX_UNKNOWN_INTERSECTION_WIDTH_M` | 0.020 | :21 | Refuse if adjacent no-return beams span more than 2 cm where they cross the path. | ASSUMED ("experimental software precondition, not safety standard") | At 1.2 m, 4 adjacent no-return beams (1°) already exceed it. |
| `MIN_SWEPT_KNOWN_FRACTION` | 0.72 | :20 | Refuse if fewer than 72 % of the beams crossing the path returned. | ASSUMED (no reason recorded; 81-93 % measured in front that week) | 3 Dec: 0 refusals of this kind (all waivers were the 2 cm rule). |
| `MAX_UNKNOWN_RUN_DEG` | 1.5 | :19 | Historical; only reported. | ASSUMED | Not a gate. |
| valid return | finite, `rmin < r ≤ rmax` | :108 | Measured = obstacle if it lies inside the swept body. | — | No minimum distance: something on the car within ~0.17 m ahead is an obstacle (180545: 66 stops, returns 0.02-0.18 m "something at the car"). |
| beam / scan checks | ≥ 1000 beams; ≥ 40 in sector; ≥ 30 relevant | :69-73, :81-82, :103-105 | Rejects broken scans. | ASSUMED | — |

### 2.6 Reactive driver, `tools/real_car_tests/reactive_driver.py`

Everything comes from Moatasem's 236b58c†, 2 Dec. The code comment says: speed, steering caps and "lane 1.0-1.2 m (1.1)"
were given by Moatasem; "the rest are this driver's own starting values (tuned on synthetic tracks)".

| setting | value | file:line | what it does | origin | risk / note |
|---|---|---|---|---|---|
| `lane_width_m` | 1.1 | :58 | Fit points only up to 1.1 m to each side (it is a **per-side** search limit, despite the name). | ASSUMED (plan "1.0-1.2") | 3 Dec driver fits: walls ~0.85 m each side (~1.7 m apart). In the bend the outer wall is 2.3 m away, which caused the WALLS_LOST stalls. |
| `wall_distance_m` | 0.55 | :58 | With one wall seen: keep this far from it. | ASSUMED | Must be ≤ lane_width_m (checked :86). |
| `lookahead_m` | 0.8 | :58 | Pure-pursuit target distance. | ASSUMED | — |
| `side_min_deg` / `side_max_deg` | 20 / 110 | :59 | Bearings used for the side-wall fit. | ASSUMED | **Overlaps the self-mask 96-114° (left)** with no range limit. A loose XT60 lead (0.14-0.17 m, y ≈ +0.15 m > 0.05) would enter the left-wall fit. Not seen since 23 Nov. |
| `fit_x_max_m` | 1.4 | :59 | Only points up to 1.4 m ahead of the axle. | ASSUMED | — |
| `min_wall_points` | 12 | :59 | Fewer points = no wall on that side. | ASSUMED | — |
| side-wall angle limit | 60° (hard-coded) | :118 | A line more than 60° off the car axis is not a side wall. | ASSUMED | AUTO_DAY rec. a2: make it a parameter (75°) together with lane 2.5. Not applied. |
| wall-fit trim | 0.08 m | :113-114 | Points further than 8 cm from the line are dropped once. | ASSUMED | — |
| valid return | finite, > range_min, ≤ range_max, > 0 | :97 | `inf` is excluded from fits. | — | — |
| `gap_fov_deg` / `gap_max_range_m` / `gap_min_range_m` / `gap_bubble_m` | 90 / 3.0 / 1.2 / 0.30 | :60, :170-180 | Gap mode: `inf` = 0 = blocked; widest run of beams > 1.2 m wins. | ASSUMED | Not used on 3 Dec (wall mode). |
| `guard_search_rad` / `steer_step_rad` | 0.10 / 0.025 | :61 | Steering candidates checked with the path guard. | ASSUMED | — |
| `scan_ttl_s` | 0.25 | :62 | Older scan = speed 0. | ASSUMED | The mux uses 0.22 s; the mux stops first. |
| test raycast FOV | (−135.75, 134.25), rmax 30 | :281-298 | Synthetic scans in the self-test. | COPIED (vehicle_params FOV) | Self-test only. |

### 2.7 Test runner, `tools/real_car_tests/run_test.py` (LiDAR use only)

| use | file:line | rule | origin |
|---|---|---|---|
| front median / sector minimum | :716-727 | Finite `range_min < r < range_max`, median in ±3° (T4 brake trigger) and minimum in ±20° (= the mux gate value). | COPIED from the mux |
| T3 clearance | :790-807 | Returns inside the body box (+5 cm) or the self-mask are ignored. | MEASURED mask (2.3) |
| T3 visibility | :810-830 | Per heading ±20°: no-return = 0; outside the FOV or self-masked = unknown. | MEASURED FOV |
| bag topics | :129-133 | `/scan` + odometry / IMU / status; never `/drive` or `/commands/*`. | rule (14 Nov) |

### 2.8 RF2O laser odometry (upstream `b38c68e`, launched by observe_only.launch.py)

| setting | value | file:line | what it does | set by | origin | risk / note |
|---|---|---|---|---|---|---|
| `laser_scan_topic` / `odom_topic` | /scan / /odom_rf2o | src/f1tenth_bringup/launch/observe_only.launch.py:54-55 | In / out. | Zaid be5af37, 4 Nov | — | — |
| `freq` | 20.0 Hz | observe_only.launch.py:60 | RF2O runs at 20 Hz on the latest scan (it skips about 1 in 3 of the 30 Hz scans). | Zaid be5af37, 4 Nov | ASSUMED (upstream default 10) | Measured ~20 Hz. |
| `publish_tf` | true (false with `odom_source:=ekf`) | observe_only.launch.py:56 | Who owns odom → base_link. | Moatasem 7372321†, 2 Dec | ASSUMED (decision) | — |
| `base_frame_id` / `odom_frame_id` / `init_pose_from_topic` | base_link / odom / '' | observe_only.launch.py:57-59 | Frames; start at 0. | Zaid be5af37 | — | The laser pose on the robot comes from the TF (x 0.215, yaw 0). |
| valid range | finite and > 0; **no min / max limit**; `inf` → 0 = invalid | src/localization/rf2o_laser_odometry/src/CLaserOdometry2D.cpp:319, 343, 439 | Only finite returns feed the motion estimate. | upstream | DEFAULT | **Own-car returns would be used** (they look static and pull the estimate towards "not moving"). Bag check 4 Dec: 0 such returns on the 25 Nov runs, so they do not explain RF2O's 2.2-2.4 % short distance there. |
| pre-filter | 5-beam smoothing, neighbours within 0.3 m | CLaserOdometry2D.cpp:301-337 | Smooths ranges before matching. | upstream | DEFAULT | — |
| angle model | beam u at −fov/2 + u·fov/(N−1), fov = angle_max − angle_min = 360° | CLaserOdometry2D.cpp:71, 441 | RF2O's own beam angles. | upstream | DEFAULT | The driver's beam u is at −180° + u·360°/N. **Mismatch up to 0.25° (0.125° straight ahead).** Negligible (~0.2 cm per m sideways), listed for completeness. |
| `ctf_levels` / `iter_irls` | 5 / 5 | CLaserOdometry2D.cpp:72-73 | Coarse-to-fine levels and solver iterations. | upstream | DEFAULT | — |

### 2.9 slam_toolbox, `src/f1tenth_bringup/config/slam_toolbox.yaml`

**COPIED** from slam_toolbox's `mapper_params_online_async.yaml` (installed 2.6.10). A `diff` shows only 4 changes, all
Zaid: 98a154c (17 Oct) and 4f00643 (22 Oct). Loop closing is overridden off by default in observe_only.launch.py:75
(Zaid 1508fe2, 5 Nov).

| setting | value | file:line | what it does | origin | risk / note |
|---|---|---|---|---|---|
| `base_frame` | base_link | :15 | (default base_footprint) | ASSUMED (changed) | — |
| `scan_queue_size` | 5 | :19 | Keeps scans until RF2O's TF arrives (~50 ms later). | MEASURED (22 Oct: "every scan is dropped" with 1) | — |
| `minimum_travel_distance` / `_heading` | 0.1 m / 0.1 rad | :46-47 | A new scan is added after 10 cm or ~6° (default 0.5 / 0.5). | ASSUMED (changed) | Denser graph; worked well (4 Dec maps report). |
| `enable_interactive_mode` | false | :41 | (default true) | ASSUMED | — |
| `resolution` | 0.05 m | :34 | Map cell size. | DEFAULT | — |
| `min_laser_range` / `max_laser_range` | 0.0 / 20.0 m | :35-36 | Returns beyond 20 m only clear free space (no wall); the 0.0 minimum keeps every near return. | DEFAULT | Real range 25 m (70 %) / ≥ 15 m (10 %). The minimum also takes `scan.range_min` = 0: **own-car returns would be mapped and matched**. |
| `inf` handling | ≥ `scan.range_max` (100) → ignored; no endpoint, no free-space ray | library (Karto OccupancyGrid; not in this repo) | A no-return does not clear the map. | DEFAULT | Good: unknown stays unknown. |
| `do_loop_closing` | yaml true, **launch default false** (`enable_slam_loop_closing`) | :53; observe_only.launch.py:75, 125 | Live SLAM runs without loop closing unless asked. | Zaid 1508fe2, 5 Nov | ASSUMED (decision) | Offline LC-on rebuilds gave the best maps (MAPS_EKF_ANALYSIS_2026-12-03). |
| `map_update_interval` | 5.0 s | :33 | /map publish period. | DEFAULT | Mux `MAP_TTL` 8 s. |
| correlation search 0.5 m / 0.01 m / smear 0.1 | :60-62 | | Scan-matcher search window. | DEFAULT | — |
| loop search 3.0 m, space 8.0 m, chain ≥ 10, response 0.35 / 0.45 | :52-57, :65-67 | | Loop-closure search. | DEFAULT | — |
| `transform_timeout` / `tf_buffer_duration` / `minimum_time_interval` | 0.2 s / 30 s / 0.5 s | :37-39 | TF waits, buffer, scan rate limit. | DEFAULT | — |
| `min_pass_through` / `occupancy_threshold` | 2 / 0.1 | :79-80 | Cell occupied if hit in ≥ 10 % of passes. | DEFAULT | — |

### 2.10 AMCL shadow, `config/real_car/amcl_shadow_real.yaml`

Moatasem 3ea24ca†, 2 Dec. The header says: laser and motion model = team model A0 "UNCHANGED from the sim file",
"Not tuned for the real LakiBeam … replay on bags first". All values below are COPIED from the simulator yaml, so
ASSUMED for the real car.

| setting | value | line | what it does | risk / note |
|---|---|---|---|---|
| `laser_model_type` | likelihood_field | :32 | Scores each particle by the distance from beam endpoints to map walls. | — |
| `max_beams` | 120 | :26 | Uses every ~12th beam (3°). | ~30 of the 120 fall in the blind rear (always `inf`, skipped): ~90 effective. |
| `laser_min_range` / `laser_max_range` | −1 / −1 | :34-35 | −1 = take the scan's 0.0 / 100 m. | No minimum: own-car returns are scored. No real maximum: up to 100 m accepted. |
| `inf` handling | ≥ max range → skipped | library (nav2_amcl 1.1 likelihood field) | No-returns carry no information. | Good. |
| `laser_likelihood_max_dist` | 2.0 m | :33 | Distance-field cap. | — |
| `sigma_hit` / `z_hit` / `z_rand` / `z_max` / `z_short` | 0.10 / 0.7 / 0.3 / 0.0 / 0.0 | :36-40 | Beam noise and outlier model. | z_rand 0.3 makes it tolerant of the ~18 % missing / odd returns. |
| `update_min_d` / `update_min_a` | 0.05 m / 0.05 rad | :27-28 | Filter update interval. | — |
| particles | 500-2000 | :24-25 | — | — |

### 2.11 Analysis and diagnostic tools

| tool | LiDAR settings | file:line | set by | origin | note |
|---|---|---|---|---|---|
| odom_map_compare.py | `MIN_RANGE` 0.30 m (all bearings), `MAX_RANGE` 10 m, `RES` 0.05 m | tools/real_car_tests/odom_map_compare.py:59-61, 485 | Moatasem 5de3030†, 3 Dec | COPIED (0.30 = self-mask cap, applied all round); 10 m ASSUMED | Analysis only. Keeps sensor-projection maps local. |
| hall_loop_map.py | uses the repo slam_toolbox.yaml; LC off / on; `map_update_interval` 1 s | hall_loop_map.py:39, 355-356 | Moatasem a35eaf2†, 23 Nov | COPIED | Same 20 m / 0.0 m limits as live SLAM. |
| scan_probe.py | live only; bearings 0, ±45, ±90; window ±2°; 30 scans; valid = finite, range_min ≤ r ≤ range_max, r > 0 | scan_probe.py:13, 27-37, 103-107 | Moatasem 9cd47b5†, 2 Dec | ASSUMED | Use with `--scans 300` for statistics. |
| lidar_self_mask.py | `--max-range` 0.30, `--share` 0.05; pad 0.5°, join 2° | lidar_self_mask.py:22-23, 77-78 | Moatasem 92f630d†, 22 Nov | ASSUMED | Reads a bag; prints FOV and own-car sectors. |
| lakibeam_reliability_audit.py | live; ±40° in 0.5° bins: inf share, mean range, RSSI; HTTP GET of device firmware / overview / filter | tools/diagnostics/lakibeam_reliability_audit.py:30-70, 233-241 | Zaid 833eea8 etc., 5 Nov | — | GET only, no PUT. |
| tools/exploration/* (front_scan_guard, explorer) | ±5° 90 % rule, 0.80 m | — | Zaid, 5 Nov | — | Old explorer; not in the real-car launch ("No explorer"). |

---

## 3. Consistency checks

### 3.1 LiDAR position

| where | x | y | z | yaw | label in the file |
|---|---|---|---|---|---|
| tf.launch.py (the live TF) | 0.215 | 0.0 | 0.15 | 0 | "measured by hand"; "yaw unverified: box test pending" |
| vehicle_params.yaml `lidar` | 0.215 | 0.0 | 0.150 | 0.0 | "CONFIRMED, baseline 14 Nov" (whole block) |
| physical_vehicle.yaml | 0.215 | 0.000 | 0.150 | 0.000 | z "Existing estimate, not remeasured"; yaw "Nominal" |
| physical_path_guard.py | 0.215 | 0.0 | — | (0, implicit) | hard-coded |
| reactive_driver.py | 0.215 (imported from the guard) | 0 | — | 0 | self-test asserts x = vehicle_params |
| run_test.py, ekf_shadow_replay.py, odom_map_compare.py | vehicle_params | vehicle_params | — | vehicle_params | read at run time |
| RF2O / slam_toolbox / AMCL | the TF | the TF | the TF | the TF | — |
| REAL_CAR_BASELINE_2026-11-14.md | 0.215 | 0 | 0.150 | 0 | "CONFIRMED (replaces the old x = 0.195 m)" |

**The numbers agree everywhere; the labels do not.** x is measured; y, z, yaw and roll / pitch are nominal.

### 3.2 Range limits

| consumer | minimum used | maximum used | sensor reality |
|---|---|---|---|
| driver message | 0.0 | 100.0 (fake) | returns seen from 0.04 m; ~25 m at 70 %, ≥ 15 m at 10 % |
| mux, path guard, reactive driver, run_test | > 0.0 | ≤ 100 (`scan.range_max`) | — |
| RF2O | > 0 | none | — |
| slam_toolbox | 0.0 (`min_laser_range`, `scan.range_min`) | 20 m endpoint, 100 m ignore | — |
| AMCL | 0.0 (−1 → scan) | 100 (−1 → scan) | — |
| odom_map_compare.py | 0.30 | 10 | — |
| scan_probe / audit tools | ≥ range_min, > 0 | ≤ range_max | — |

No consumer drops near returns except the analysis tool. That is right for safety (a near obstacle is never hidden),
but it lets own-car returns into odometry and maps (3.3).

### 3.3 Self-mask (own-car returns)

| consumer | applies `lidar.self_mask`? | what happens to an own-car return |
|---|---|---|
| run_test.py T3 (clearance, visibility) | **yes** | ignored / unknown |
| physical_drive_mux.py | no | outside ±20°, so no effect today |
| physical_path_guard.py | no (sector ±90°; mask at 96-135°) | no effect at 96-135°; anything within ~0.17 m in front = obstacle (stop) |
| reactive_driver.py | no | **the left-wall window 20-110° overlaps 96-114°**: it could bend the left-wall fit |
| RF2O | no | used as a static point: biases towards "not moving" |
| slam_toolbox | no | mapped and matched |
| AMCL | no | scored against the map (z_rand absorbs some) |
| odom_map_compare.py | blanket 0.30 m | dropped |

Measured state: own returns on 22 Nov, none on 23 / 25 Nov (bag check 4 Dec). The 3 Dec state is unknown: run
`lidar_self_mask.py` on a still part of a 3 Dec bag, or on the 5 Dec still bags.

### 3.4 How each consumer treats a no-return

The driver only ever sends `+inf` (no 0, no NaN in any bag checked).

| consumer | `+inf` (no return) | 0 | NaN |
|---|---|---|---|
| mux MANUAL `front_evidence` | unknown: lowers the valid fraction; never an obstacle | excluded (not > 0) | excluded |
| mux AUTO (path guard) | unknown: counts against the 2 cm width and the 72 % coverage | excluded | excluded |
| reactive driver, wall mode | excluded from the fit | excluded | excluded |
| reactive driver, gap mode | 0 = blocked | blocked | blocked |
| run_test T3 visibility | 0 (no return) | 0 | 0 |
| run_test medians / minima | excluded | excluded | excluded |
| RF2O | 0 = invalid, skipped | invalid | invalid |
| slam_toolbox | ignored (≥ range_max): no wall, no free space | ignored (≤ min) | ignored |
| AMCL likelihood field | skipped (≥ max range) | set to max range → skipped | skipped |
| odom_map_compare / hall maps | dropped | dropped | dropped |

**Consistent: no consumer turns a no-return into free space or into a fake distance.**

### 3.5 Mismatches

1. **Label:** vehicle_params says the whole `lidar` block is CONFIRMED. tf.launch.py says the yaw is unverified, and
   physical_vehicle.yaml says z was not remeasured. Only x is measured.
2. **Self-mask applied only by the T3 runner.** It is not applied in the mux, guard, driver, RF2O, SLAM or AMCL, and
   the analysis tool uses its own 0.30 m all round. The driver's left-wall window overlaps the masked sector.
3. **Range maximum:** 100 m (fake) in the mux, guard, driver and AMCL; 20 m in SLAM; 10 m in the analysis; the real
   sensor reaches ~25 m.
4. **The mux's AUTO 90 % front fraction is computed but does not gate AUTO;** the path guard does.
5. **Scan staleness:** mux 0.22 s, driver 0.25 s.
6. **RF2O beam-angle model:** N−1 steps vs the driver's N steps (≤ 0.25°).
7. **Two copies of the mount** (vehicle_params.yaml and physical_vehicle.yaml), plus hard-coded copies in the path
   guard. All agree today.
8. **The 90 % threshold for AUTO dates from 5 Nov:** "rather than lowering 90 % validity to an arbitrary 80 %". It
   was later replaced in practice by the path guard and then the waiver, but the parameter and its ≥ 0.90 refusal
   remain.

---

## 4. No-return beams (the 54 % waiver)

### 4.1 What the docs already say

- **5 Nov (Zaid, still, white board):**
  - central ±5° 100 % measured at 1.0 m and 1.95 m, ±2 cm;
  - front ±20° only 81-82 % measured;
  - 10 stacked scans still under 90 %, so the gaps are mostly persistent, not flicker;
  - a matte DARK board test was proposed; no result is in the docs (the 5 Nov handoff still lists "dark / thin objects" as open).
- **14 Nov baseline:** ~93 % valid in front ±20° (static).
- **22 Nov T3 hall:** visibility 0.44-0.65 at many headings, with 40-50 % returns at 12-20 m towards an open
  direction.
- **2 Dec (180545, 7 AUTO arms, all refused):** no-return gaps 0.021-0.185 m wide in the swept path (2 cm allowed),
  0 blocking returns.
- **2 Dec (171417 teleop replay):**
  - 991 / 2036 moving scans refused for an unknown corridor (runs of ~24 beams = 6°, with neighbours at 6-8 m);
  - the inner ducts were not seen at 4-9 m.
- **3 Dec (7 AUTO runs):**
  - the waiver carried 3916 / 7240 active ticks (54 %), all `SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE`;
  - widths: median 0.087 m, p95 0.168 m, max 0.244 m; only 33 % ≤ 0.05 m;
  - 62 % of them were centred at 0° to +20°, median span 6.25°;
  - they met the path at a median 0.97 m, but 11 % within 0.5 m;
  - 87 % of hard-right ticks were refused this way.

### 4.2 What the bags show (bag check 4 Dec, older runs; not the 3 Dec lanes)

**Corridor `20261123_174200`** (walls 0.77 m right and 0.85 m left, close to the 3 Dec lanes' ~0.85 m each side).
Per 4° of bearing, over 9976 scans:

| bearing | ±40° | ±32° | ±24° | ±20° | ±16° | ±12° | ±8° | ±4° | 0° |
|---|---|---|---|---|---|---|---|---|---|
| valid share (right / left) | 1.00 / 1.00 | 1.00 / 1.00 | 1.00 / 1.00 | 0.94 / 0.91 | 0.42 / 0.29 | 0.13 / 0.03 | 0.08 / 0.01 | 0.14 / 0.06 | 0.24 |
| median range of returns | 1.2-1.3 m | 1.4-1.6 m | 1.9-2.1 m | 2.2-2.4 m | 2.6-2.7 m | 2.7-3.7 m | 2.6-6.1 m | ~5.9 m | 5.8 m |

The side walls stop returning when the beam meets them more than ~70° from straight-on, about 2.3 m away or
further. Straight ahead, only the far end can answer, and it does 6-24 % of the time. This is where the car's swept
path lies: at 1 m ahead, the inflated body spans bearings of about ±10°. **So in a straight lane, an "unknown" wedge
straight ahead is expected even when the lane is empty.** This matches 3 Dec: 62 % of the waived gaps were at 0° to
+20°.

**No-return beams in front ±45°: what are their nearest returning neighbours?**

| bag | median neighbour range | share with a neighbour < 1.2 m | share < 2 m |
|---|---|---|---|
| hall 163135 | 7.85 m (p10 4.18) | 0.000 | 0.005 |
| corridor 174200 | 2.94 m (p10 2.77) | 0.001 | 0.005 |
| T3 153713 | 5.70 m (p10 3.59) | 0.002 | 0.021 |

A no-return beam almost never sits next to a near return. That fits far or grazing surfaces, not a near object.

**What these numbers cannot tell us:** whether a near object that itself gives no return (black fabric, shiny metal,
a round duct) would show up. Such an object leaves no trace in the data, so only a deliberate target test can answer
that (4.4).

Two more measured facts:
- The valid share in front is a little lower while moving than while standing: hall 0.74 vs 0.81, T3 0.84 vs 0.89.
- Intensity falls with range (median ~90 at 0.3-1 m, ~45 at 2-4 m, ~25-30 beyond 4 m), so weak far echoes are the
  ones that drop out.

### 4.3 Possible causes, and what would confirm each

| cause | how it makes a no-return | evidence so far | confirmed by (5 Dec) |
|---|---|---|---|
| **Grazing angle on the lane walls** | Beam nearly parallel to the wall: the echo goes away or is too weak | Strong: corridor table above; the 3 Dec gaps are mostly ahead | Valid share vs bearing at the lane positions; the cut-off bearing should move when the car is off-centre (P3 / P4) |
| **On-sensor shadow filter (level 3)** | The filter deletes points at steep angles / edges (manual p.19, 55-57; read back min_angle 10, max_angle 170) | Possible: active, semantics not verified | Optional A/B: level 3 vs level 1 at one still position (a sensor setting: your decision) |
| **Far, open or dark lane end** | Nothing within reach, or too dark to return at that range | Hall neighbours median 7.85 m; corridor far end 6-24 % | Note what is at the end of each lane; probe it |
| **Dark / velvet surfaces** | Too little light returns (≥ 15 m only promised at 10 % reflectivity, worse at a slant) | Never tested on this car | Dark target in the wedge at 0.5 / 0.8 / 1.1 m |
| **Shiny or round ducts** | Mirror-like reflection: returns only when hit straight on | 171417: inner ducts not seen at 4-9 m | scan_probe at a duct from 0.5 and 1.0 m, straight on and at 45° |
| **Objects below the scan plane** | The beam passes over them (no no-return, just nothing seen) | Scan plane 0.15-0.18 m, not measured | Measure the height; low target (< 0.12 m) in front |
| **range_min filtering** | Not a cause: driver `range_min` 0.0; no live consumer drops near returns; returns at 0.04 m were seen on 22 Nov | Ruled out | — |

### 4.4 Test procedure, car session 5 Dec (stationary, nothing armed)

**Goal.**
- Measure why the beams in the path give no return.
- Above all, find out whether a real object in that wedge would be seen.

**Rules.**
- Only the LiDAR runs. No VESC, mux or driver launch, so nothing can move the car.
- The bag never records `/drive` or `/commands/*`.
- Nobody within 2 m of the car while recording, except when placing a target. The operator stands behind the car
  (the blind rear).

**0. Set-up and measurements (about 10 min).**

```bash
# every terminal (Jetson; Wi-Fi SSH):
source /opt/ros/humble/setup.bash && source ~/f1tenth_uj/install/setup.bash && source ~/f1tenth_uj/tools/real_car_tests/local_env.sh
# terminal A: LiDAR + static TF only (no VESC, no mux, no actuators)
ros2 launch f1tenth_bringup sensors.launch.py
# terminal B: check it runs (~30 Hz), then record the sensor's stored settings (HTTP GET only, nothing is changed)
ros2 topic hz /scan        # Ctrl-C after ~5 s
mkdir -p ~/f1tenth_hw_evidence/lidar_still_20261205
for route in system/firmware sensor/overview sensor/filter/level sensor/filter/min_angle sensor/filter/max_angle; do
  printf '\n=== %s ===\n' "$route"; curl --max-time 4 -fsS "http://192.168.198.2/api/v1/$route" || true; printf '\n'
done | tee ~/f1tenth_hw_evidence/lidar_still_20261205/device_get.txt
```

With a tape measure, write into `notes.txt` in the same folder:
- **The scan-plane height.** Measure floor to the middle of the LakiBeam window, and floor to the unit's bottom
  (plus 0.057 m).
- **The lane widths** wall to wall at the P1 spots below, both at the floor and at ~0.17 m height. Also what the
  "0.68 / 0.72" and "0.98 / 1.05" notes of 3 Dec measured.
- **Each duct:** diameter, top height, colour and surface (matte / shiny).
- **What is at the far end** of each lane, and how far away it is.

**1. Still positions (20 s bag each, about 600 scans).**

| name | lane | position |
|---|---|---|
| A_P1 | straight (wall + pipe, 135737 start) | lane centre, heading along the lane |
| A_P2 | straight | 1.0 m further along, centre |
| A_P3 / A_P4 | straight | 0.25 m left / right of centre, heading along the lane |
| A_P6 | straight | facing a duct straight on, LiDAR 0.5 m from it; then 1.0 m; then 1.0 m at 45° |
| B_P1 | bend (143421 start) | lane centre, heading along the lane |
| B_P5 | bend | the 144421 WALLS_LOST spot (inner corner), heading as at the stall |
| B_P3 / B_P4 | bend | 0.25 m left / right of B_P1 |

At each position:

```bash
D=~/f1tenth_hw_evidence/lidar_still_20261205; N=A_P1        # change N per position
# terminal B: bag (stop with Ctrl-C after 20 s)
ros2 bag record -o $D/$N --compression-mode file --compression-format zstd /scan /tf_static
# terminal C, during the same 20 s: per-bearing statistics (prints to the screen; keep the output)
python3 ~/f1tenth_uj/tools/real_car_tests/scan_probe.py --bearings 0,5,-5,10,-10,15,-15,20,-20,30,-30,45,-45,90,-90 \
  --window 2 --scans 300 | tee $D/${N}_probe.txt
# then (10 s, HTTP GET once more + inf share / range / RSSI per 0.5 deg in +/-40 deg):
python3 ~/f1tenth_uj/tools/diagnostics/lakibeam_reliability_audit.py --seconds 10 --out $D/${N}_audit.json
```

**2. Target test: the key question (10 s per target; at A_P1 and B_P1).**

Place each target straight ahead on the car axis, inside the unknown wedge. Use LiDAR-to-target distances of 0.5 m,
0.8 m and 1.1 m, all inside the guard's 1.2 m path end.

| target | what it tests |
|---|---|
| T1 matte cardboard box, ≥ 0.20 m wide, ≥ 0.30 m tall | the reference: should always return |
| T2 the same box wrapped in black fabric (or a black bag / velvet) | dark surfaces |
| T3 the same box wrapped in aluminium foil, then a short piece of the grey duct, standing | shiny and round |
| T4 a flat box lower than 0.12 m | below the scan plane |

```bash
N=A_P1_T2_0.8      # lane / position / target / distance
ros2 bag record -o $D/$N --compression-mode file --compression-format zstd /scan /tf_static     # 10 s, Ctrl-C
python3 ~/f1tenth_uj/tools/real_car_tests/scan_probe.py --bearings 0,3,-3,6,-6 --window 1 --scans 150 | tee $D/${N}_probe.txt
```

Record an empty-lane bag right before the targets (`A_P1_empty`), to compare against.

**3. Optional: the shadow filter (only if you decide to change a sensor setting).**
- At A_P1, record 20 s at the stored level, change the level once (e.g. 1 = smoothing only) and record 20 s again.
- Then set the level back and confirm it with the GET loop.
- The manual's write commands are on pp.55-57; they are not in this repo and were not tried. Skip this step if
  unsure: nothing else depends on it.

**4. Analysis afterwards (laptop, offline; copy the folder first: `rsync -a ftenth@192.168.55.1:~/f1tenth_hw_evidence/lidar_still_20261205 ~/Data/`).**

```bash
source /opt/ros/humble/setup.bash && source ~/Data/f1tenth_uj/install/setup.bash
export ROS_DOMAIN_ID=43 ROS_LOCALHOST_ONLY=1; unset CYCLONEDDS_URI
cd ~/Data/f1tenth_uj/tools/real_car_tests
for b in ~/Data/lidar_still_20261205/*/; do
  echo "== $b"; /usr/bin/python3 lidar_self_mask.py "$b"                         # FOV + own-car returns now
  /usr/bin/python3 reactive_driver.py --replay "$b" --out "${b%/}_replay"          # guard verdict per scan
done
# per bag: reactive_replay.csv column driver_guard = what the mux's swept-path check said for the driver's steering
# (MEASURED_OBSTACLE_IN_SWEPT_PATH vs SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE vs PASS); *_audit.json angle_data = inf share,
# range and RSSI per 0.5 deg.
```

**5. How to read the result.**

| result | meaning | next step |
|---|---|---|
| T1-T3 give `MEASURED_OBSTACLE_IN_SWEPT_PATH` at every distance, in both lanes | The wedge is geometry (grazing walls and a far end); a real object in it is seen | The waiver is defensible at the tested speed. Continue with the AUTO_DAY plan (b2 brake test, then 0.40 m/s). |
| T2 or T3 (or the duct) give no return at ≤ 1.1 m | The waiver can hide that kind of object | Keep 0.30 m/s. Keep such objects out of the lanes, or rethink the waiver. Do not raise the 2 cm limit (AUTO_DAY b1). |
| T4 is not seen | Low objects are invisible (expected below the plane) | Lane rule: nothing lower than the scan plane in the lane. Decide the ducts' status from their measured height. |
| The cut-off bearing moves with P3 / P4 as predicted by the wall distance | Grazing confirmed | — |
| Level 1 recovers many grazing returns (step 3) | The shadow filter contributes | A sensor-setting decision, with its own test. |

Time: about 10 min set-up, 8 positions × ~1.5 min, 24 target bags × ~0.5 min, plus moving targets: about 60 to
75 min.

---

## 5. Settings Moatasem should decide (ASSUMED values that matter most)

| # | setting | today | why it matters | suggested measurement |
|---|---|---|---|---|
| 5.1 | Driving on the waiver (`auto_low_visibility_test`, 2 cm `MAX_UNKNOWN_INTERSECTION_WIDTH_M`) | waiver on at ≤ 0.30 m/s | It carried 54 % of the driving; the gaps reached 0.24 m | The section 4.4 target test before any speed step |
| 5.2 | LiDAR yaw (TF `lidar_yaw`) | 0, "unverified: box test pending" | Every point and the ±20° sector rotate with it. Hint: the measured FOV is centred at −0.75°, which would mean the laser x-axis is turned ~0.75° left. RF2O straight segments were inconclusive (−1.3° to +0.5°, few windows) | White board perpendicular to the car axis at 1.0 m (square it to the car with a tape at both rear wheels): `lakibeam_reliability_audit.py --front-wall-m 1.0`, plus a narrow target at 0°, +10° and −10° |
| 5.3 | LiDAR height (TF `lidar_z`) | 0.150, "not remeasured" | Decides which low objects and ducts are invisible (scan plane 0.15-0.18 m) | Tape (4.4 step 0); a card lowered until the return vanishes |
| 5.4 | On-sensor filter level | 3 (stored on the sensor) | May remove grazing returns | Optional 4.4 step 3 (a sensor-setting change: record and restore) |
| 5.5 | Driver lane geometry: `lane_width_m` 1.1, `wall_distance_m` 0.55, the 60° limit | plan values | The 3 Dec stalls; the walls are really ~0.85 m each side, the bend's outer wall 2.3 m | Tape the lane widths on 5 Dec; then the AUTO_DAY a2 / a3 replay |
| 5.6 | Own-car returns into RF2O / SLAM / AMCL (minimum range 0) | nothing filters them | A loose lead would bias odometry and maps silently | No change needed now. Run `lidar_self_mask.py` on a still bag each session; if returns reappear, tuck the lead. A scan filter would be a design change. |
| 5.7 | Mux `auto_min_front_valid` 0.90 (Zaid's file) | computed, not gating AUTO | Someone reading the launch may think AUTO needs 90 % visibility | Nothing to measure: decide whether to write it down as "status only" (for Zaid) |
| 5.8 | Guard look-ahead 0.8 m, coverage 0.72, unknown window 0.18-1.20 m | Zaid's 5 Nov values | Fine at 0.3 m/s (stop ~0.1 m vs 0.97 m look-ahead); must grow with speed | Brake test at 0.4 / 0.5 m/s (AUTO_DAY b2), then size the look-ahead |
| 5.9 | SLAM 20 m / AMCL 100 m maxima; AMCL laser model | library / simulator values | Mapping is good as is (MAPS_EKF analysis). AMCL is untuned | AMCL bag replay first, as its yaml says |

## 6. Settings that are fine (MEASURED and consistent)

- **Scan format:** 1440 beams, 0.25°, 29.7-29.9 Hz, −180° … +180°, intensities present; `inf` = no return,
  intensity 0 on it; no 0 / NaN. Measured in 4 bags and on 5 / 14 Nov.
- **Field of view** −135.75° … +134.25°: measured 22 Nov and re-seen 4 Dec. The blind rear is treated as unknown.
- **LiDAR x = 0.215 m:** measured by hand, baseline 14 Nov, identical in all files. Wheelbase 0.260 and body box
  0.345 × 0.197 m (front 0.305, rear −0.040) are identical in the guard, the runner and both yamls.
- **No-return handling:** every consumer treats `inf` as unknown or skips it, never as free space or a distance
  (3.4).
- **The ranging itself:** white board at 1.0 / 1.95 m, ±2 cm, central ±5° 100 % measured (5 Nov). The 22 Nov wall at
  6.4 m read with sd 2-7 mm.
- **Self-mask values** (for T3) are measured, and the leads were tucked by 23 Nov (0 own returns in the 23 / 25 Nov
  bags).
- **RF2O at 20 Hz** and **SLAM `scan_queue_size` 5** were both measured to work.
- **SLAM resolution 0.05, `minimum_travel` 0.1 / 0.1, and offline loop closing:** walls 14-16 cm thick, two drives
  agree to 21 mm (4 Dec maps report).
- **The mux's MANUAL rules and scan freshness** behave as designed in every run so far (no false stop from a stale
  scan reported).

---

### Appendix: how the bag numbers were made

- Scratch copies only: `/tmp/claude-1000/s/483153511306/scratchpad/bags/`. The originals were not opened.
- Read with `tools/real_car_tests/analyze.py read_bag`, via the throw-away scripts
  `/tmp/claude-1000/s/483153511306/scratchpad/scanstats.py` and `/tmp/claude-1000/s/483153511306/scratchpad/bearing.py`.
  These scripts are not in the repo.
- **Valid** = finite and > 0.
- **Self returns** = finite and < 0.30 m in more than 5 % of scans.
- **Neighbour range** = the nearer of the closest returning beams on each side of a no-return beam (front ±45°, every
  5th scan).
- **Corridor table** = 4° windows, all scans.
