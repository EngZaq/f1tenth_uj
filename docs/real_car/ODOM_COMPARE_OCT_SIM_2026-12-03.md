# odom_map_compare on the October bags (simulator), 3 Dec 2026

Purpose: get `tools/real_car_tests/odom_map_compare.py` working end to end on a laptop before the 3 Dec car bags come
off the Jetson, so the December analysis takes minutes. Nothing on the car or in any config was changed. The evidence
folder `~/f1tenth_engineering_evidence/` was only read (the tool works on a copy of each bag).

## 1. What the October bags hold

All October bags are **simulator** recordings (f1tenth gym `ego_racecar` plus a simulated "fusion" pipeline). None has
the real-car topics (`/odom_rf2o`, `/sensors/core`, `/imu/data_raw`). They do have something the car never has:
ground truth (`/ego_racecar/odom`).

| bag | s | /scan | /ego_racecar/odom (truth) | /odometry/filtered (EKF) | /sim/vesc/wheel_odom | usable |
|---|---|---|---|---|---|---|
| `moving_20261031_233228` | 75 | 2259 | 18784 | 1741 | 2652 | yes (short: 2.5 m) |
| `exp04/stationary_20261031_231325` | 90 | 2713 | 22583 | 1903 | 2939 | runs, car never moves |
| `exp08/mapping_20261101_104504` | 259 | 7703 | 63981 | 7299 | 10993 | **yes, best (34 m lap)** |
| `exp09/no_loop_20261101_110317`, `_112202`, `_164508`, `exp10/no_loop_20261101_170413` | 258-275 | - | yes | yes | - | EKF vs truth only (no /scan) |
| `exp09/no_loop_20261101_111822`, `_111908` | 25 / 8 | - | yes | yes | - | too short to matter |
| `exp09/no_loop_20261101_145345` | - | - | - | - | - | **no metadata.yaml** (recording not closed) |

`/sim/vesc/wheel_odom` carries speed only (pose and yaw rate stay 0), so it is used as the VESC speed, not as a
trajectory. `/fusion/scan` (8 Hz, `fusion_laser`) is not used.

## 2. What changed in the tool

- `--check <runs>`: topics present and sources possible, from `metadata.yaml` only (no ROS needed, seconds).
- Preflight before copying a bag: a run with fewer than two trajectory sources, a missing `metadata.yaml`, or a
  `vesc_msgs` type that is not installed is named with the reason and skipped; the other runs still go. Exit code is
  non-zero when anything failed (it used to print "rc 0" with an empty summary).
- Topics whose message type is not installed are skipped and named instead of crashing the bag read.
- Clear error when ROS is not sourced (and the zsh / setup.bash trap).
- Simulator support: `--reference auto` (default) uses `/ego_racecar/odom` as ground truth when present, else SLAM
  RF2O LC on as before. Recorded EKF (`/odometry/filtered`) is a source. SLAM rebuilds are skipped on sim bags
  (`--slam` to force).
- Offline RF2O replay: a bag with `/scan` but no `/odom_rf2o` gets `rf2o_laser_odometry` run on it with the car's
  parameters (`observe_only.launch.py`: freq 20, no TF, no initial pose topic), frames taken from the bag's TF.
- Laptop setup: `vesc_msgs` built into `~/vesc_msgs_ws` (from `f1tenth_system/vesc/vesc_msgs`), so real-car bags
  with `/sensors/core` can be read here.

Self-test still passes.

## 3. Results (mapping lap, `exp08/mapping_20261101_104504`, 34.3 m, reference = simulator ground truth)

| source | RMS m | max m | end m | end heading deg | yaw scale | lap closure m / deg |
|---|---|---|---|---|---|---|
| ground truth | REF | | | | | 0.72 / +13.5 (did not stop exactly at the start) |
| EKF as recorded (`/odometry/filtered`) | 0.225 | 0.334 | 0.087 | +0.6 | 0.9997 | 0.81 / +14.2 |
| RF2O (replayed offline from `/scan`, rate 1) | 1.224 | 2.907 | 2.906 | +24.9 | 0.9451 | 3.61 / +38.4 |

Distance: truth 34.29 m, sim VESC speed integral 34.28, EKF 34.23, RF2O 32.50 (5 % short).
Map drawn at each source's pose: wall thickness truth 17 cm, RF2O 23 cm (66 % coverage of the reference walls),
EKF 29 cm.
Other laps (EKF vs truth only): RMS 0.13 m (`112202`) and 0.30 m (`170413`).

**RF2O depends on how many scans it gets to process.** The sim `/scan` is 30 Hz; RF2O runs a 20 Hz timer (the car's
setting) and uses the latest scan, so at bag rate 1 it processed 5134 of 7703 scans. Replayed at `--rate 0.5`
(every scan processed, 7702 outputs) the same lap gives RF2O **RMS 1.02 m, end 1.29 m / +4.8 deg, yaw scale 0.9795,
closure 1.75 m / +18 deg**, against 1.22 m, 2.91 m / +24.9 deg, 0.9451 and 3.61 m at rate 1. Worth checking on the
car: if the Lakibeam publishes faster than 20 Hz, RF2O there skips scans too, and raising `freq` to the scan rate
may help (a parameter for Moatasem to decide, not changed here).

Plots: `docs/real_car/runs/odom_compare_oct_sim/` (`maps.png`, `errors.png` of the mapping lap).

## 4. What this says, and what it does not

- **The simulator EKF is not the car's EKF.** It fuses a simulated wheel speed and a simulated IMU that have no
  slip, no gyro bias and no scale error, so 0.2 m RMS over 34 m is a best case, not evidence for the real C1 EKF.
- **RF2O in the sim under-reads rotation by 5.5 %** (20 deg per full turn) and distance by 5 % at rate 1, 2 % when it
  sees every scan. The real-car runs
  (laptop runs 22-25 Nov, `runs/maps_ekf_laptop/json/`) mostly showed RF2O yaw scale 0.993-0.998 (10 of 13 runs with
  a scale fit), better than here, but two runs were far worse (0.78 and 0.85) and one over-read (1.017). The sim does
  not predict real RF2O accuracy; it does show that RF2O can lose yaw scale on some scenes, which is what the C1 EKF's
  gyro is there to catch.
- The prior real-car finding stands untouched: 2 Dec lap closure **RF2O alone 0.42 m / -3.1 deg, C1 EKF
  0.20 m / -1.0 deg** (`REAL_CAR_TEST_RESULTS.md`). The October data agrees in direction (fused EKF beats RF2O alone)
  but cannot confirm the size, because neither sensor model matches the car.
- The useful outcome is the pipeline: the same command now runs on real bags without debugging. The real answer
  comes from the 3 Dec bags, where SLAM RF2O LC on is the reference (no ground truth on the car).

## 5. Saturday: commands for the 3 Dec bags

In **bash** on the laptop, after copying the run folders off the Jetson (e.g. to `~/dec_bags/`):

```bash
source /opt/ros/humble/setup.bash
source ~/vesc_msgs_ws/install/setup.bash
source ~/lakibeam_ws/install/setup.bash
cd ~/f1tenth_uj
python3 tools/real_car_tests/odom_map_compare.py --check ~/dec_bags/*
python3 tools/real_car_tests/odom_map_compare.py \
  20261203_135737 20261203_140146 20261203_140334 20261203_143421 20261203_143812 20261203_143942 20261203_144421 \
  --root ~/dec_bags --out ~/omc_dec --jobs 2 \
  --group straight=20261203_135737,20261203_140146,20261203_140334
```

Expect about 5 to 10 minutes per run at `--rate 1` (EKF replay plus four SLAM rebuilds play each bag once).
