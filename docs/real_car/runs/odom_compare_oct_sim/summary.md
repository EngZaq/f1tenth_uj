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
