# odom_map_compare: <scratch>/run2

## 20261101_104504

- note: /sim/vesc/wheel_odom has speed only (no pose, yaw rate 0): used as the VESC speed (distance, speed ratio), not as a trajectory
- note: /odom_rf2o missing in the bag
- note: simulator bag: reference = simulator ground truth (/ego_racecar/odom)
- note: (c) RF2O replayed offline from /scan (base ego_racecar/base_link, laser ego_racecar/laser, 5134 outputs)
- note: SLAM rebuilds skipped (simulator bag: ground truth is the reference; --slam to force)
- moving 228.4 s, reference path 34.29 m; reference = truth; returned to start: yes (reference closure 0.72 m / +13.5 deg)
- distance (m): truth 34.29, ekf_rec 34.23, rf2o 32.50, vesc_integral 34.28; implied gain from distance 8411, from cruise speed 8417
- speed ratio source / reference (straight cruise, straight cruise 119 s): vesc 1.000, ekf_rec 0.999, rf2o 1.001

Errors vs the reference, every track anchored to it at the motion start. scale = source turn / reference turn (r = turned-angle ratio: constant turn rate, bias not separable).

| source | RMS m | max m | end m | drift cm per m | end heading deg | deg per m | scale (deg per 360) | bias deg/s | still drift deg/min | closure m / deg |
|---|---|---|---|---|---|---|---|---|---|---|
| simulator ground truth (/ego_racecar/odom) | REFERENCE | | | | | | | | | 0.72 / +13.5 |
| EKF as recorded (/odometry/filtered) | 0.225 | 0.334 | 0.087 | 0.3 | +0.6 | +0.02 | 0.9997 (-0.1) | +0.002 | -0.38 | 0.81 / +14.2 |
| (c) RF2O laser odom | 1.224 | 2.907 | 2.906 | 8.5 | +24.9 | +0.73 | 0.9451 (-19.8) | +0.026 | -3.72 | 3.61 / +38.4 |

Walls: 8 straight reference walls (3.5, 3.4, 3.4, 3.0, 2.9, 2.7, 2.7, 2.0 m), 2 facing pairs (1.39, 1.45 m apart in the reference)

| map | wall cells | thickness cm | doubled % | coverage % | lane widths m |
|---|---|---|---|---|---|
| scans at (c) RF2O laser odom pose | 5842 | 23 | 5 | 66 | -, 1.40 |
| scans at EKF as recorded (/odometry/filtered) pose | 7005 | 29 | 0 | 100 | 1.37, 1.43 |
| scans at simulator ground truth (/ego_racecar/odom) pose | 3625 | 17 | 0 | 100 | 1.40, 1.46 |

## 20261031_233228

- note: /sim/vesc/wheel_odom has speed only (no pose, yaw rate 0): used as the VESC speed (distance, speed ratio), not as a trajectory
- note: /odom_rf2o missing in the bag
- note: simulator bag: reference = simulator ground truth (/ego_racecar/odom)
- note: (c) RF2O replayed offline from /scan (base ego_racecar/base_link, laser ego_racecar/laser, 1504 outputs)
- note: SLAM rebuilds skipped (simulator bag: ground truth is the reference; --slam to force)
- moving 28.1 s, reference path 2.51 m; reference = truth; returned to start: no (reference closure 2.55 m / -38.7 deg)
- distance (m): truth 2.51, ekf_rec 2.51, rf2o 1.82, vesc_integral 2.55; implied gain from distance 8535, from cruise speed -
- speed ratio source / reference (steady speed incl. turns (0 s), straight cruise 0 s): 

Errors vs the reference, every track anchored to it at the motion start. scale = source turn / reference turn (r = turned-angle ratio: constant turn rate, bias not separable).

| source | RMS m | max m | end m | drift cm per m | end heading deg | deg per m | scale (deg per 360) | bias deg/s | still drift deg/min | closure m / deg |
|---|---|---|---|---|---|---|---|---|---|---|
| simulator ground truth (/ego_racecar/odom) | REFERENCE | | | | | | | | | - |
| EKF as recorded (/odometry/filtered) | 0.080 | 0.119 | 0.117 | 4.7 | -0.0 | -0.00 | - | - | +3.09 | - |
| (c) RF2O laser odom | 0.374 | 0.705 | 0.695 | 27.7 | +6.0 | +2.40 | - | - | +2.65 | - |

Walls: 5 straight reference walls (2.4, 2.3, 2.0, 1.9, 1.7 m), 1 facing pairs (1.45 m apart in the reference)

| map | wall cells | thickness cm | doubled % | coverage % | lane widths m |
|---|---|---|---|---|---|
| scans at (c) RF2O laser odom pose | 1060 | 20 | 0 | 100 | 1.45 |
| scans at EKF as recorded (/odometry/filtered) pose | 879 | 20 | 0 | 100 | 1.45 |
| scans at simulator ground truth (/ego_racecar/odom) pose | 650 | 15 | 0 | 100 | 1.45 |

## 20261031_231325

- note: /sim/vesc/wheel_odom has speed only (no pose, yaw rate 0): used as the VESC speed (distance, speed ratio), not as a trajectory
- note: /odom_rf2o missing in the bag
- note: simulator bag: reference = simulator ground truth (/ego_racecar/odom)
- note: (c) RF2O replayed offline from /scan (base ego_racecar/base_link, laser ego_racecar/laser, 1806 outputs)
- note: SLAM rebuilds skipped (simulator bag: ground truth is the reference; --slam to force)
- note: the car never moved (RF2O / reference): no comparison

## 20261101_112202

- note: /scan missing in the bag
- note: /odom_rf2o missing in the bag
- note: simulator bag: reference = simulator ground truth (/ego_racecar/odom)
- note: (c) RF2O skipped: no /odom_rf2o and no replay; (d) C1 skipped: C1 needs RF2O; SLAM with RF2O skipped
- note: SLAM rebuilds skipped (no /scan)
- moving 228.9 s, reference path 34.23 m; reference = truth; returned to start: yes (reference closure 0.78 m / +15.4 deg)
- distance (m): truth 34.23, ekf_rec 34.33
- speed ratio source / reference (straight cruise, straight cruise 116 s): ekf_rec 1.000

Errors vs the reference, every track anchored to it at the motion start. scale = source turn / reference turn (r = turned-angle ratio: constant turn rate, bias not separable).

| source | RMS m | max m | end m | drift cm per m | end heading deg | deg per m | scale (deg per 360) | bias deg/s | still drift deg/min | closure m / deg |
|---|---|---|---|---|---|---|---|---|---|---|
| simulator ground truth (/ego_racecar/odom) | REFERENCE | | | | | | | | | 0.78 / +15.4 |
| EKF as recorded (/odometry/filtered) | 0.134 | 0.241 | 0.015 | 0.0 | -1.7 | -0.05 | 1.0031 (+1.1) | -0.003 | +0.54 | 0.79 / +13.8 |

## 20261101_170413

- note: /scan missing in the bag
- note: /odom_rf2o missing in the bag
- note: simulator bag: reference = simulator ground truth (/ego_racecar/odom)
- note: (c) RF2O skipped: no /odom_rf2o and no replay; (d) C1 skipped: C1 needs RF2O; SLAM with RF2O skipped
- note: SLAM rebuilds skipped (no /scan)
- moving 228.4 s, reference path 34.31 m; reference = truth; returned to start: yes (reference closure 0.69 m / +13.6 deg)
- distance (m): truth 34.31, ekf_rec 34.26
- speed ratio source / reference (straight cruise, straight cruise 118 s): ekf_rec 1.000

Errors vs the reference, every track anchored to it at the motion start. scale = source turn / reference turn (r = turned-angle ratio: constant turn rate, bias not separable).

| source | RMS m | max m | end m | drift cm per m | end heading deg | deg per m | scale (deg per 360) | bias deg/s | still drift deg/min | closure m / deg |
|---|---|---|---|---|---|---|---|---|---|---|
| simulator ground truth (/ego_racecar/odom) | REFERENCE | | | | | | | | | 0.69 / +13.6 |
| EKF as recorded (/odometry/filtered) | 0.298 | 0.434 | 0.116 | 0.3 | +0.8 | +0.02 | 0.9985 (-0.5) | +0.001 | +0.73 | 0.80 / +14.4 |
