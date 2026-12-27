#!/usr/bin/env python3
"""Pure Pursuit driver (Moatasem, 6 Dec): follows a saved path (race_path.py CSV: x,y,yaw,s,curvature, map frame of
the AMCL map) -> /exploration/drive (AckermannDriveStamped) for physical_drive_mux AUTO, exactly like
reactive_driver.py. Never /drive, /commands/*, TF or the map. The mux stays in charge (caps, swept-path guard, hold).

Pose (map frame, base_link = rear-axle centre):
  1. TF map_frame -> base_link when it exists and is fresh (a stack that broadcasts it, e.g. the sim);
  2. otherwise (the real car today: AMCL shadow runs with tf_broadcast false, because slam_toolbox owns map -> odom
     and odom cannot have two parents) the AMCL pose is composed with odometry: at each /amcl_shadow/pose
     (stamp t) the correction C = P_amcl(t) * O(t)^-1 is kept (O = TF odom -> base_link at t); every tick the pose
     is C * O(latest). So the pose runs at the odometry TF rate (EKF ~50 Hz), corrected at each AMCL update.
  Pose age = now - stamp of the odometry TF used (ROS clock: sim time in a replay).
Per tick (publish_hz, default 20 Hz):
  nearest path point (searched forward from the last one), cross-track error (+ = left of the path), heading error;
  Ld = clamp(lookahead_base_m + lookahead_gain_s * v, lookahead_min_m, lookahead_max_m), v = measured speed
  (speed_topic, VESC odometry; 0 when stale); target = the path point Ld further along the arc;
  steering = atan(2 * wheelbase * sin(alpha) / d) (alpha, d = bearing and distance of the target from base_link),
  clamped to max_steer_left_rad / max_steer_right_rad (+ = left).
  speed: 0 unless /control/status says AUTO_ACTIVE (fresh); then ramps at accel_mps2 to the target: speed_mps
  (constant, default 0.3) or, with speed_profile true, the profile at the nearest point:
  v = min(v_max_mps, sqrt(a_lat_mps2 / |kappa|)) + forward (a_accel_mps2) and backward (a_brake_mps2) passes on the
  closed path (port of f1tenth_uj_sim tools/navigation/moatasem_speed_profile.py, curvature from the path CSV).
NOT PUBLISHED (the mux's command TTL then stops and latches the car) while any of: no pose, pose older than
max_pose_age_s (0.2), |cross-track| > max_xte_m (0.4), |heading error| > max_heading_err_deg (35), AMCL position std
> max_xy_std_m or yaw std > max_yaw_std_deg, or (composed pose only) the last AMCL update older than
max_amcl_age_s while moving. Each reason is logged once when it starts and once when it clears.
AMCL start (10 Dec, amcl_age_from_motion_start, default true): AMCL publishes once after the seed and then only
after motion (update_min_d), so at the start of a drive its last pose can be minutes old although the car has stood
still since (6 Dec 155304 / 160309: AMCL_STALE 0.5 s after AUTO_ACTIVE at v 0.10-0.12 m/s, age 5-50 s, mux STOP).
The AMCL age is therefore counted from the later of the AMCL stamp and the start of the current motion (|v| > 0.1
m/s; a new motion starts only after >= 0.5 s at |v| <= 0.1). While moving the 1.0 s limit is unchanged: an AMCL
update must arrive within max_amcl_age_s of the motion start and of every previous update, else AMCL_STALE.
false = the 6 Dec rule (age from the AMCL stamp only). The AMCL pose subscription is TRANSIENT_LOCAL + reliable
(depth 1), matching what amcl offers on /amcl_shadow/pose (6 Dec bag metadata), so PP gets the latched pose when it
starts after AMCL (6 Dec 155059: NO_POSE for the whole run); a pose that arrives before the odometry TF is kept and
retried every tick.
11 Dec steer_delay_s (default 0.0 = off): the steering acts 0.15-0.35 s after the pose it was computed from (10 Dec
measure). With steer_delay_s > 0 the pose is first moved v x steer_delay_s ahead along the current curvature
(tan(last commanded steer) / wheelbase, v = the measured speed); the target and the steering are computed from that
pose. The stop checks (XTE, heading, ages) stay on the measured pose.
Debug: /pure_pursuit/status (JSON), /pure_pursuit/lookahead (PointStamped), /pure_pursuit/xte (Float32),
/pure_pursuit/lookahead_m (Float32), /pure_pursuit/target_speed (Float32), /pure_pursuit/path (nav_msgs/Path, latched).
17 Dec (P3): /pure_pursuit/plan (nav_msgs/Path, frame base_link, stamped with the pose time = the odometry / map TF
stamp used): the path from the closest point forward 3.5 m (23 Dec; was 3.0) every 0.05 m (71 points), every tick with a pose; the mux
uses it with guard_path_source:=plan. 17 Dec (P): the C++ port is f1tenth_pure_pursuit_cpp pure_pursuit_driver (same
node name, parameters, topics; status key impl = cpp / python); this file stays the default and the fallback.

  python3 pure_pursuit_driver.py --ros-args -p path_csv:=<path.csv> [-p speed_mps:=0.3 ...]   node
  python3 pure_pursuit_driver.py --sim <path.csv> [--out DIR]      kinematic bicycle tests (straight, circle, path)
  python3 pure_pursuit_driver.py --replay <run folder> --amcl <amcl record bag> --path <csv> [--out DIR]
        open loop on a recorded run: the AMCL poses composed with the run's odometry TF, steering vs the car's
  python3 pure_pursuit_driver.py --self-test
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import os
# 20 Dec: numpy's BLAS with one thread. The MPC does many small (24 x 24) matrix operations per tick; a multithreaded
# OpenBLAS spins its worker threads against the rest of the stack on the Jetson. Set before numpy is imported; an
# explicit value in the environment wins.
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as vp  # noqa: E402
import mpc_core  # noqa: E402  (controller mpc; vendored from f1tenth_uj_sim, see MPC_CORE_SOURCE)
sys.path.insert(0, str(HERE / 'behavior'))   # 21 Dec: box_speed_core (imported only when box_speed is not off)

MPC_CORE_SOURCE = 'EngZaq/f1tenth_uj_sim ai/ga-racing-line tools/ai_racing_line/mpc_core.py sha256 30d2804e83d8'

SPEED_CEILING = 3.0      # = mux MAX_SPEED_CEILING (17 Dec: 3.0 for race 2.5 / 3.0 --profile; 13 Dec 2.0; was 1.5); the mux cap is the limit
STEER_CEILING = 0.40     # = mux MAX_STEER_CEILING
DEFAULTS = dict(
    path_csv='', map_frame='amcl_map', odom_frame='odom', base_frame='base_link',
    amcl_pose_topic='/amcl_shadow/pose', speed_topic='/odom_vesc_observe',
    speed_mps=0.3, accel_mps2=0.5, speed_profile=False, v_max_mps=1.0, a_lat_mps2=1.5, a_accel_mps2=0.5,
    a_brake_mps2=1.0,
    max_steer_left_rad=0.349, max_steer_right_rad=0.315,
    lookahead_base_m=0.3, lookahead_gain_s=0.5, lookahead_min_m=0.6, lookahead_max_m=1.6,
    max_pose_age_s=0.2, max_xte_m=0.4, max_heading_err_deg=35.0, max_xy_std_m=0.20, max_yaw_std_deg=10.0,
    max_amcl_age_s=1.0, publish_hz=20.0, status_ttl_s=0.5, speed_ttl_s=0.3,
    amcl_age_from_motion_start=True, steer_delay_s=0.0,
    lookahead_curv_k=0.0, lookahead_min_from_xte=False,
    controller='pp', mpc_delay_s=0.10, mpc_tau_s=0.12, mpc_horizon_s=1.2, mpc_offset_max_rad=0.08, mpc_r_du=30.0,
    yaw_rate_topic='/ekf_shadow/in/imu', yaw_rate_ttl_s=0.1, mpc_ref_x_m=-1.0, mpc_steer_gain=1.0,
    mpc_steer_gain_right=0.0, mpc_play_rad=0.0, mpc_play_deadband_rad=0.004, mpc_q_e=10.0,
    mpc_cg_front_m=0.0,
    box_speed='off', box_a_brake_mps2=2.0, box_d_stop_m=0.7, box_range_m=4.0, box_corridor_m=0.30,
    box_t_react_s=0.30, box_map_yaml='', scan_topic='/scan',
    fuzzy_speed='off',
)
# 24 Dec (SIMULATION ONLY): controller ann = the steering network of ann_steer.py (AI project) in the MPC's place, with
#   the MPC's parameters (mpc_steer_gain, limits); the ROS node refuses it. With fuzzy_speed on, a neural network steers
#   and a fuzzy system sets the speed. python3 sim_ann_fuzzy.py compares it with the MPC.
# 23 Dec (opt-in, default fuzzy_speed off = today's driver, unchanged): the fuzzy speed supervisor of the AI project
#   (fuzzy_speed.py: two Mamdani systems, 12 rules written from the car's measured grip, tracking error and AMCL
#   numbers). Every tick it scales the speed profile's target by 0.6-1.05 (never above v_max_mps, or speed_mps without
#   a profile) from three inputs: the sideways acceleration the plan asks for over the next 0.5 s of the line
#   (max of v_plan^2 |curvature|), |xte| and AMCL std_xy; rate limited (down 2.0, up 0.5 per s); it starts at 1.0 or
#   below and resets while inactive or stopped. With the MPC, the MPC's speed preview gets the same scale.
#   fuzzy_speed shadow = computed and in the status (fuzzy_scale, fuzzy_raw, fuzzy_demand, fuzzy_rule), not applied.
#   Steering, every stop check, the mux, the guard and the box speed are untouched (the box cap still applies after).
# 21 Dec (opt-in, default box_speed off = today's driver, unchanged): reactive box speed (behavior/box_speed_core.py).
#   The LiDAR box detector + map filter of the behaviour planner; a box ON the line (|lateral| - r < box_corridor_m)
#   within box_range_m caps the speed at sqrt(2 a (gap - d_stop - v t_react)): the car races at the profile speed
#   while the line is clear and brakes to rest box_d_stop_m before a box. Steering (PP or MPC) is never touched.
#   box_speed shadow = computed and in the status (box_cap_mps, box_gap_m), not applied. box_a_brake_mps2 must be
#   at or below the car's measured braking at that speed (box_speed_core self-test: 3 m/s with the car braking
#   1.5 m/s^2 against a cap of 2.0 reaches the box). box_map_yaml: the race map (map filter); '' = no filter.
# 26 Dec (opt-in, defaults 0.0 / 10.0 = today's MPC exactly): mpc_play_rad = free play of the steering (servo -> wheels),
#   radians of command. Fitted on run 20261226_140456 (MPC 3.0, gyro yaw rate, 54 s): delay 0.107 s, lag 0.055 s, play
#   0.051 rad, gain left 1.04 / right 1.39; without play in the model the fit is 30 % worse (yaw rate RMSE 0.128 ->
#   0.167 rad/s). The 20-23 Dec runs gave 0.055. The MPC without it crosses the play again and again: the car weaves on
#   the straights (at the guard stop of that run: +0.110 to -0.046 m in 0.43 s at 3 m/s).
#   27 Dec, car result: it did NOT help (run 20261226_144237 against 140456: larger maximum error, larger steering
#   jumps). Leave mpc_play_rad at 0.
#   With it the command goes play / 2 past the wanted angle on the side the wheels must move to (class PlayInverse), and
#   the MPC is told the angle the wheels have. A change below mpc_play_deadband_rad keeps the last command. Use it with
#   mpc_steer_gain 1.04, mpc_steer_gain_right 1.39, mpc_delay_s 0.05, mpc_tau_s 0.06 (the play was hidden in the old
#   0.10 / 0.12 s). mpc_cg_front_m = front axle -> centre of mass (0 = mid wheelbase, as before); measured 26 Dec: 0.122 m
#   (67 mm high, car 2.5886 kg). The mass itself has no parameter: the tyre stiffness is per kg of load, so it cancels
#   out of the MPC's model (3.5 or 2.5886 kg with the inertia in proportion: the same commands). mpc_q_e = the MPC's weight on the lateral error (CAR_TUNING 10).
# 23 Dec (opt-in, default 1.0 = today's MPC exactly): mpc_steer_gain = road-wheel angle the car really gets per radian
#   commanded, used inside the MPC's model only (Zaid, from the 22 Dec bags GA-1b / GA-3 / GA-5: gyro yaw rate vs
#   v tan(steer)/L gives 1.10-1.14; the gyro itself agrees with the map, slope 0.985; commanded curvature is 0.85 of
#   the line's). The MPC plans the angle the car gets; the command sent = that / gain, still clamped to the car's
#   lock; its limits are the lock x gain. simulate() with steer_gain 1.10 and delay 0.18 + lag 0.12 s (the chain
#   fitted to the same bags) reproduces GA-5 (XTE RMS / p95 / max 0.065 / 0.115 / 0.158 vs car 0.071 / 0.130 / 0.201);
#   there mpc_steer_gain 1.10 gives 0.049 / 0.086 / 0.120, and it stays at or below gain 1.0 for chains 0.10-0.22 s.
#   PP, the speed profile, the guard plan and every stop check are untouched.
#   mpc_steer_gain_right (23 Dec, later): the gain for right turns; 0.0 = mpc_steer_gain for both sides (as
#   pushed first). Gain + offset fitted per side on the same bags: left 1.049 / 1.065 / 1.058, right 1.285 / 1.252 /
#   1.186 (GA-5 / GA-3 / GA-1b; the converter's steer tables differ per side). simulate() with such a car (left
#   1.055, right 1.24): a_lat 2.5 max 0.203 m with 1.10 for both, 0.156 m with 1.055 / 1.24; on a car with 1.10
#   both sides 1.055 / 1.24 is no worse (2.0: 0.124 vs 0.122; 2.5: 0.138 vs 0.157).
# 16 Dec: yaw_rate_topic = speed_topic -> the yaw rate is that Odometry's twist angular z (the Gym: /ego_racecar/odom;
#   no Imu topic there); else an Imu topic. mpc_ref_x_m: where the pose is, metres ahead of the centre of mass; -1 =
#   the car's own value -wheelbase / 2 (base_link = rear axle); the Gym's pose is its centre of mass: 0.
# 16 Dec (opt-in, default controller pp = today's steering, unchanged): controller mpc = the delay-aware MPC of the
#   AI project (mpc_core.py, vendored): plans 1.2 s of steering on the single-track model of this car, rolls the
#   commands already sent through the steering delay (mpc_delay_s 0.25 = mpc_core.CAR_DELAY_S: the true delay lies in
#   ~0.10-0.30 s and 0.25 is the robust choice over that range, see mpc_core.py), servo lag mpc_tau_s (0.11 s, fitted
#   on the 13 Dec bags: 0.10 s dead + 0.11 s lag); estimates the steering offset online from the gyro yaw rate
#   (yaw_rate_topic; offset limited to mpc_offset_max_rad, 0 = off) and predicts a late pose forward by its age.
#   Only the steering changes: speed (constant / profile + accel ramp), every stop check, the mux, the guard and the
#   status topic are PP's. The status adds controller, steer_pp (what PP would have steered) and mpc_offset_rad.
# 20 Dec (car data: PP-1, MPC-1 shadow, MPC-2, MPC-2b and today's PP 2.0 / 3.0 profile runs): MPC defaults
#   mpc_delay_s 0.10, mpc_tau_s 0.12, mpc_r_du 30 (was 0.25 / 0.11 / CAR_TUNING's 10). How they were chosen:
#   - this file's own simulate() on the real line (testdata/path_20261220_odom.csv, race lookahead 0.8 / 2.2, pose
#     noise) reproduces the three 1.0 m/s car runs: PP 0.032-0.045 / 0.08-0.12 m (car 0.039 / 0.093), MPC 0.10 /
#     0.21 0.034-0.042 / 0.08-0.10 (car 0.042 / 0.103), MPC 0.17 / 0.25 0.058-0.067 / 0.14-0.16 (car 0.060 / 0.157);
#   - on it, a grid of delay 0.10-0.25 x tau 0.08-0.21 x r_du 10 / 30 for the two steering chains fitted on the bags
#     (0.20 s + 0.08 s, 0.10 s + 0.12 s): a short assumed delay is best for both (the fitted 'dead time' is command ->
#     yaw, so it includes the yaw build-up the MPC's own model already has); 0.10 / 0.12 / 30: XTE RMS / max
#     0.025-0.033 / 0.07-0.08 m at 1.0 m/s (PP 0.033-0.046 / 0.10-0.13), 0.021-0.034 / 0.05-0.09 m with the speed
#     profile up to 3.0 (PP 0.055-0.085 / 0.14-0.21; the car's PP profile runs today: 0.087-0.097 / 0.23-0.41);
#   - r_du 30: the car's heading wiggles +/-0.6 deg at 1-3 Hz (play, chassis); replaying the MPC on the recorded
#     inputs of MPC-1 and of the 3.0 profile run, steering high-frequency RMS 0.0215 -> 0.0131 rad and 0.0337 ->
#     0.0193 (PP 0.0050 / 0.0100). Gyro averaging, AMCL smoothing and path smoothing did not change it.
#   The kinematic simulate() has no tyre grip limit: above ~1.5 m/s the car's real grip is not in these numbers.
# 14 Dec (H1, opt-in): lookahead_curv_k > 0: Ld = max(lookahead_min_m, Ld_base / (1 + k kappa_ahead)), kappa_ahead =
#   max |curvature| of the path from the closest point over the next Ld_base metres (path CSV column curvature);
#   0 = exactly today's Ld. (Not standard F1TENTH practice: ForzaETH uses the speed-only L1 = q + m v.)
# 14 Dec (H2, opt-in): lookahead_min_from_xte true: Ld >= sqrt(2) |xte| (ForzaETH lower bound; with today's
#   lookahead_min_m 0.6 and max_xte_m 0.4 it never binds: sqrt(2) x 0.4 = 0.57 < 0.6).
# 14 Dec (H3): publish_hz (the tick timer) is validated in (10, 50] Hz; nothing else limits it in this file (one
#   TF lookup + one nearest-point search per tick); -p publish_hz:=40 halves the wait for a fresh pose.
FUZZY_LOOKAHEAD_S = 0.5  # 23 Dec fuzzy_speed: the demand input looks this long ahead (at least 0.5 m)
MOVING_MPS = 0.1         # |v| above this = moving (the AMCL_STALE check counts only then)
STAND_RESET_S = 0.5      # |v| <= MOVING_MPS this long ends a motion; the next motion restarts the AMCL age clock
STOPS = ('NO_POSE', 'POSE_STALE', 'XTE_TOO_LARGE', 'HEADING_ERROR_TOO_LARGE', 'AMCL_COVARIANCE_TOO_LARGE',
         'AMCL_STALE')


def validate(p):
    """Parameter dict -> SimpleNamespace; ValueError naming the bad one."""
    q = dict(DEFAULTS)
    q.update(p)
    for k, lo, hi in (('speed_mps', 0.0, SPEED_CEILING), ('accel_mps2', 0.05, 3.0), ('v_max_mps', 0.0, SPEED_CEILING),
                      ('a_lat_mps2', 0.1, 10.0), ('a_accel_mps2', 0.05, 5.0), ('a_brake_mps2', 0.05, 5.0),
                      ('max_steer_left_rad', 0.0, STEER_CEILING), ('max_steer_right_rad', 0.0, STEER_CEILING),
                      ('lookahead_base_m', 0.0, 3.0), ('lookahead_gain_s', 0.0, 3.0), ('lookahead_min_m', 0.1, 3.0),
                      ('lookahead_max_m', 0.1, 5.0), ('max_pose_age_s', 0.01, 1.0), ('max_xte_m', 0.05, 2.0),
                      ('max_heading_err_deg', 5.0, 90.0), ('max_xy_std_m', 0.01, 2.0), ('max_yaw_std_deg', 0.5, 90.0),
                      ('max_amcl_age_s', 0.1, 10.0), ('publish_hz', 10.0, 50.0), ('status_ttl_s', 0.05, 5.0),
                      ('speed_ttl_s', 0.05, 5.0)):
        v = float(q[k])
        if not (math.isfinite(v) and (lo < v <= hi or (v == 0.0 and k in ('lookahead_base_m', 'lookahead_gain_s')))):
            raise ValueError('%s %r outside (%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    v = float(q['lookahead_curv_k'])                                       # 14 Dec H1, 0 = off
    if not (math.isfinite(v) and 0.0 <= v <= 10.0):
        raise ValueError('lookahead_curv_k %r outside [0, 10]' % (q['lookahead_curv_k'],))
    q['lookahead_curv_k'] = v
    v = float(q['steer_delay_s'])                                          # 11 Dec, 0 = off
    if not (math.isfinite(v) and 0.0 <= v <= 0.6):
        raise ValueError('steer_delay_s %r outside [0, 0.6]' % (q['steer_delay_s'],))
    q['steer_delay_s'] = v
    if q['controller'] not in ('pp', 'mpc', 'mpc_shadow', 'ann'):             # 16 Dec; 24 Dec: ann (simulation only)
        raise ValueError('controller %r: pp, mpc, mpc_shadow or ann' % (q['controller'],))
    for k, lo, hi in (('mpc_delay_s', 0.0, 0.5), ('mpc_tau_s', 0.01, 0.5), ('mpc_horizon_s', 0.5, 3.0),
                      ('mpc_offset_max_rad', 0.0, 0.15), ('yaw_rate_ttl_s', 0.01, 1.0), ('mpc_ref_x_m', -1.0, 0.5),
                      ('mpc_r_du', 1.0, 200.0), ('mpc_steer_gain', 0.8, 1.4), ('mpc_play_rad', 0.0, 0.08),
                      ('mpc_play_deadband_rad', 0.0, 0.02), ('mpc_q_e', 1.0, 200.0)):
        v = float(q[k])
        if not (math.isfinite(v) and lo <= v <= hi):
            raise ValueError('%s %r outside [%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    gr = float(q['mpc_steer_gain_right'])                                   # 23 Dec: 0 = mpc_steer_gain
    if not (math.isfinite(gr) and (gr == 0.0 or 0.8 <= gr <= 1.4)):
        raise ValueError('mpc_steer_gain_right %r: 0 (= mpc_steer_gain) or within [0.8, 1.4]' % (q['mpc_steer_gain_right'],))
    q['mpc_steer_gain_right'] = gr
    cg = float(q['mpc_cg_front_m'])                                        # 26 Dec: 0 = mid wheelbase
    if not (math.isfinite(cg) and (cg == 0.0 or 0.05 <= cg <= 0.25)):
        raise ValueError('mpc_cg_front_m %r: 0 (= mid wheelbase) or within [0.05, 0.25]' % (q['mpc_cg_front_m'],))
    q['mpc_cg_front_m'] = cg
    if q['fuzzy_speed'] is True or q['fuzzy_speed'] is False:             # 23 Dec: -p fuzzy_speed:=on arrives as a bool
        q['fuzzy_speed'] = 'on' if q['fuzzy_speed'] else 'off'
    if q['fuzzy_speed'] not in ('off', 'shadow', 'on'):                    # 23 Dec
        raise ValueError('fuzzy_speed %r: off, shadow or on' % (q['fuzzy_speed'],))
    q['box'] = box_params(q)                                               # 21 Dec
    if q['lookahead_min_m'] > q['lookahead_max_m']:
        raise ValueError('lookahead_min_m %.2f > lookahead_max_m %.2f' % (q['lookahead_min_m'], q['lookahead_max_m']))
    for k in ('speed_profile', 'amcl_age_from_motion_start', 'lookahead_min_from_xte'):
        if not isinstance(q[k], bool):
            raise ValueError('%s must be true or false, got %r' % (k, q[k]))
    return SimpleNamespace(**q)


def box_params(q):
    """21 Dec: DEFAULTS box_* -> box_speed_core.BoxSpeedParams (validated)"""
    from box_speed_core import BoxSpeedParams, DetectorParams
    if q['box_speed'] not in ('off', 'shadow', 'on'):
        raise ValueError('box_speed %r: off, shadow or on' % (q['box_speed'],))
    rng = float(q['box_range_m'])
    return BoxSpeedParams(mode=q['box_speed'], a_brake=float(q['box_a_brake_mps2']), d_stop=float(q['box_d_stop_m']),
                          range_m=rng, corridor_m=float(q['box_corridor_m']), t_react=float(q['box_t_react_s']),
                          detector=DetectorParams(max_detect_range=rng)).check()


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def project_pose(pose, v, steer, tau, wheelbase):
    """11 Dec steer_delay_s: the pose after tau s at speed v on the curvature tan(steer) / wheelbase (rear axle)"""
    x, y, th = pose
    ds = v * tau
    k = math.tan(steer) / wheelbase
    dth = k * ds
    if abs(k) < 1e-6:
        dx, dy = ds, 0.0
    else:
        dx, dy = math.sin(dth) / k, (1.0 - math.cos(dth)) / k
    c, s = math.cos(th), math.sin(th)
    return x + c * dx - s * dy, y + s * dx + c * dy, wrap(th + dth)


# ---------------------------------------------------------------- path + speed profile (pure)

def load_path(fn):
    """race_path.py CSV (x,y,yaw,s,curvature; closed loop) -> dict of arrays"""
    rows = []
    with open(fn) as f:
        for r in csv.DictReader(f):
            rows.append([float(r['x']), float(r['y']), float(r['yaw']), float(r['s']), float(r['curvature']),
                         float(r.get('xte_expected_m') or 0.0)])
    a = np.array(rows)
    if len(a) < 10:
        raise ValueError('%s: %d points (need >= 10)' % (fn, len(a)))
    p = make_path(a[:, 0], a[:, 1], a[:, 2], a[:, 4])
    p['xte_expected'] = a[:, 5]     # 27 Dec: 0 without the column (every line before today)
    return p


def make_path(x, y, yaw=None, kappa=None, closed=True):
    x, y = np.asarray(x, float), np.asarray(y, float)
    seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    if not closed:
        seg[-1] = 0.0
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    if yaw is None:
        yaw = np.arctan2(np.roll(y, -1) - np.roll(y, 1), np.roll(x, -1) - np.roll(x, 1))
        if not closed:
            yaw[0] = math.atan2(y[1] - y[0], x[1] - x[0])
            yaw[-1] = math.atan2(y[-1] - y[-2], x[-1] - x[-2])
    if kappa is None:
        kappa = np.zeros_like(x)
    return dict(x=x, y=y, yaw=np.asarray(yaw, float), s=s, kappa=np.asarray(kappa, float), seg=seg,
                length=float(seg.sum()), closed=closed, n=len(x))


def speed_profile(path, v_max, a_lat, a_accel, a_brake):
    """Port of moatasem_speed_profile.build (sim repo): v = min(v_max, sqrt(a_lat/|kappa|)), then forward
    (acceleration) and backward (braking) passes around the closed loop until converged. The curvature is the
    path's own column (race_path.py already smoothed it)."""
    seg, n = path['seg'], path['n']
    v = np.minimum(v_max, np.sqrt(a_lat / np.maximum(np.abs(path['kappa']), 1e-4)))
    for _ in range(200):
        old = v.copy()
        for i in range(n if path['closed'] else n - 1):
            j = (i + 1) % n
            v[j] = min(v[j], math.sqrt(v[i] ** 2 + 2 * a_accel * seg[i]))
        for i in range((n if path['closed'] else n - 1) - 1, -1, -1):
            j = (i + 1) % n
            v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2 * a_brake * seg[i]))
        if np.max(np.abs(v - old)) < 1e-9:
            break
    vv = 0.5 * (v + np.roll(v, -1))
    lap = float(np.sum(seg / np.maximum(vv, 1e-3)))
    return v, dict(lap_time_s=round(lap, 2), v_min=round(float(v.min()), 3), v_max=round(float(v.max()), 3))


PLAN_LENGTH_M = 3.5      # 23 Dec: 3.5 (was 3.0: the 3.0 m/s guard row is 2.3 m + the mux's v x age shift); 17 Dec (P3): /pure_pursuit/plan = the path from the closest point forward this far,
PLAN_SPACING_M = 0.05    # every this many metres, in base_link (the mux's guard_path_source plan)


def plan_points(path, k, pose, length=PLAN_LENGTH_M, spacing=PLAN_SPACING_M):
    """17 Dec (P3): path points from index k (closest) forward `length` m of arc every `spacing` m, in the base_link
    frame of `pose` (x, y, yaw map) -> (px, py). Closed path wraps. (= guard_compare.plan_points; f1tenth_pure_pursuit_cpp
    pp_core plan_points gives the same numbers.)"""
    s, L = path['s'], path['length']
    su = s[k] + np.arange(0.0, length + 1e-9, spacing)
    ss = np.concatenate([s, [L]])
    xx = np.concatenate([path['x'], [path['x'][0]]])
    yy = np.concatenate([path['y'], [path['y'][0]]])
    su = np.mod(su, L)
    gx, gy = np.interp(su, ss, xx), np.interp(su, ss, yy)
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = gx - pose[0], gy - pose[1]
    return c * dx + sn * dy, -sn * dx + c * dy


# ---------------------------------------------------------------- pose composition (pure)

def compose(a, b):
    """a * b for planar poses (x, y, yaw)"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def correction(amcl_pose, odom_at_amcl):
    """map <- odom correction from an AMCL pose and the odometry pose at the same stamp"""
    return compose(amcl_pose, inverse(odom_at_amcl))


# ---------------------------------------------------------------- tracker (pure; node, sim and replay share it)

class PlayInverse:
    """26 Dec mpc_play_rad: the inverse of the free play between the servo and the wheels. The wheels only follow once
    the servo has crossed the play, so after a change of direction the command goes play / 2 past the wanted angle on
    that side. A change of the wanted angle smaller than the dead band keeps the last command (no hunting on noise).
    call(want) -> (command to send, angle the wheels then have; both in command units, before the steering gain)"""

    def __init__(self, play, deadband, lo, hi):
        self.h, self.db, self.lo, self.hi = 0.5 * play, deadband, lo, hi
        self.reset(0.0)

    def reset(self, cmd):
        self.cmd = self.wheel = min(self.hi, max(self.lo, float(cmd)))

    def __call__(self, want):
        d = want - self.wheel
        if abs(d) > self.db:
            self.cmd = min(self.hi, max(self.lo, want + math.copysign(self.h, d)))
        self.wheel = min(max(self.wheel, self.cmd - self.h), self.cmd + self.h)
        return self.cmd, self.wheel


class Tracker:
    def __init__(self, path, params, wheelbase=None):
        self.p = validate(params)
        self.path = path
        self.L = float(wheelbase if wheelbase is not None else vp.get(vp.load(), 'vehicle.wheelbase_m'))
        self.idx = None
        self.active_since = None
        self.profile, self.profile_info = (speed_profile(path, self.p.v_max_mps, self.p.a_lat_mps2,
                                                          self.p.a_accel_mps2, self.p.a_brake_mps2)
                                           if self.p.speed_profile else (None, None))
        self.events = {}
        self.moving_since, self.stand_since = None, None
        self.last_steer = 0.0                       # 11 Dec: curvature for steer_delay_s
        self.box = None                             # 21 Dec: reactive box speed
        self.box_prev = (None, 0.0)
        if self.p.box_speed != 'off':
            from box_speed_core import BoxSpeed
            from map_core import load_map
            self.box = BoxSpeed(path, self.p.box, load_map(self.p.box_map_yaml) if self.p.box_map_yaml else None)
        self.mpc = None
        if self.p.controller in ('mpc', 'mpc_shadow', 'ann'):   # 16 Dec; 24 Dec: ann = ann_steer.py in the MPC's place
            p = self.p
            v = self.profile if self.profile is not None else np.full(path['n'], p.speed_mps)
            self.mpc_gl = p.mpc_steer_gain                                    # 23 Dec: left (and right if no right)
            self.mpc_gr = p.mpc_steer_gain_right or p.mpc_steer_gain
            lf = p.mpc_cg_front_m or self.L / 2                               # 26 Dec: centre of mass (0 = middle)
            model = dict(mpc_core.CAR, lf=lf, lr=self.L - lf,                 # base_link = rear axle (car)
                         ref_x=-(self.L - lf) if p.mpc_ref_x_m == -1.0 else p.mpc_ref_x_m)
            dt = 1.0 / p.publish_hz
            kap = np.asarray(path['kappa'], float)
            if not np.any(kap):                     # a path without a curvature column: from the heading
                dyaw = np.diff(np.unwrap(np.append(path['yaw'], path['yaw'][0])))
                kap = np.convolve(dyaw / np.maximum(path['seg'], 1e-6), np.ones(5) / 5, mode='same')
            line = mpc_core.Path(path['x'], path['y'], path['yaw'], kap, v)
            if p.controller == 'ann':
                from ann_steer import AnnSteer
                self.mpc = AnnSteer(line, dt=dt, delay=p.mpc_delay_s, tau=p.mpc_tau_s, wheelbase=self.L,
                                    steer_left=p.max_steer_left_rad * self.mpc_gl,
                                    steer_right=p.max_steer_right_rad * self.mpc_gr, bias_max=p.mpc_offset_max_rad)
            else:
                self.mpc = mpc_core.MPC(line, p=model, delay=p.mpc_delay_s, dt=dt, N=int(round(p.mpc_horizon_s / dt)),
                                    tau=p.mpc_tau_s, steer_left=p.max_steer_left_rad * self.mpc_gl,
                                    steer_right=p.max_steer_right_rad * self.mpc_gr, xte_stop=1e9, herr_stop=1e9,
                                    bias_max=p.mpc_offset_max_rad, max_age=p.max_pose_age_s,
                                    **dict(mpc_core.CAR_TUNING, r_du=p.mpc_r_du, q_e=p.mpc_q_e))
            self.play = PlayInverse(p.mpc_play_rad, p.mpc_play_deadband_rad, -p.max_steer_right_rad,
                                    p.max_steer_left_rad) if p.mpc_play_rad > 0 else None        # 26 Dec
        self.fuzzy = None                           # 23 Dec (AI project): fuzzy speed supervisor
        if self.p.fuzzy_speed != 'off':
            from fuzzy_speed import FuzzySpeed
            self.fuzzy = FuzzySpeed()
            kap = np.asarray(path['kappa'], float)
            if not np.any(kap):                     # as the MPC: a path without a curvature column
                dyaw = np.diff(np.unwrap(np.append(path['yaw'], path['yaw'][0])))
                kap = np.convolve(dyaw / np.maximum(path['seg'], 1e-6), np.ones(5) / 5, mode='same')
            vplan = self.profile if self.profile is not None else np.full(path['n'], self.p.speed_mps)
            self.a_plan = np.asarray(vplan, float) ** 2 * np.abs(kap)     # sideways acceleration the plan asks for
            self.mpc_v0 = None if self.mpc is None else np.array(self.mpc.ln.v, float)

    def motion_age(self, v, now):
        """seconds since the current motion started (None while standing); a motion ends only after STAND_RESET_S
        at |v| <= MOVING_MPS, so a speed sample dipping for a tick does not restart the clock"""
        if abs(v) > MOVING_MPS:
            self.stand_since = None
            if self.moving_since is None:
                self.moving_since = now
        else:
            if self.stand_since is None:
                self.stand_since = now
            if now - self.stand_since >= STAND_RESET_S:
                self.moving_since = None
        return None if self.moving_since is None else now - self.moving_since

    def nearest(self, x, y):
        P = self.path
        n = P['n']
        if self.idx is None:
            j = np.arange(n)
        else:                                            # forward window (-1 m .. +3 m of arc)
            back, fwd = int(1.0 / max(np.mean(P['seg']), 1e-3)), int(3.0 / max(np.mean(P['seg']), 1e-3))
            j = np.arange(self.idx - back, self.idx + fwd + 1)
            j = j % n if P['closed'] else np.clip(j, 0, n - 1)
        d2 = (P['x'][j] - x) ** 2 + (P['y'][j] - y) ** 2
        k = int(j[int(np.argmin(d2))])
        if self.idx is not None and d2.min() > 1.0:      # lost the window (relocalised): global search
            j = np.arange(n)
            k = int(np.argmin((P['x'] - x) ** 2 + (P['y'] - y) ** 2))
        self.idx = k
        return k

    def target(self, k, Ld):
        """point Ld of arc ahead of path index k (interpolated)"""
        P = self.path
        n = P['n']
        acc, i = 0.0, k
        for _ in range(n):
            j = (i + 1) % n if P['closed'] else min(i + 1, n - 1)
            if j == i:
                return P['x'][i], P['y'][i]
            seg = P['seg'][i]
            if acc + seg >= Ld:
                f = (Ld - acc) / max(seg, 1e-9)
                return P['x'][i] + f * (P['x'][j] - P['x'][i]), P['y'][i] + f * (P['y'][j] - P['y'][i])
            acc += seg
            i = j
        return P['x'][k], P['y'][k]

    def kappa_ahead(self, k, dist):
        """14 Dec H1: max |curvature| of the path from index k over the next dist metres of arc"""
        P = self.path
        n = P['n']
        best, acc, i = abs(float(P['kappa'][k])), 0.0, k
        for _ in range(n):
            j = (i + 1) % n if P['closed'] else min(i + 1, n - 1)
            if j == i:
                break
            acc += P['seg'][i]
            best = max(best, abs(float(P['kappa'][j])))
            if acc >= dist:
                break
            i = j
        return best

    def demand_ahead(self, k, dist):
        """23 Dec fuzzy_speed: max sideways acceleration the plan asks for (v_plan^2 |kappa|) from index k over the next
        dist metres of arc"""
        P = self.path
        n = P['n']
        best, acc, i = float(self.a_plan[k]), 0.0, k
        for _ in range(n):
            j = (i + 1) % n if P['closed'] else min(i + 1, n - 1)
            if j == i:
                break
            acc += P['seg'][i]
            best = max(best, float(self.a_plan[j]))
            if acc >= dist:
                break
            i = j
        return best

    def checks(self, pose_age, xte, herr, std_xy, std_yaw_deg, amcl_age, v):
        p = self.p
        if pose_age is None:
            return 'NO_POSE'
        if pose_age > p.max_pose_age_s:
            return 'POSE_STALE'
        if std_xy is not None and (std_xy > p.max_xy_std_m or std_yaw_deg > p.max_yaw_std_deg):
            return 'AMCL_COVARIANCE_TOO_LARGE'
        if amcl_age is not None and amcl_age > p.max_amcl_age_s and abs(v) > MOVING_MPS:
            return 'AMCL_STALE'
        if abs(xte) > p.max_xte_m:
            return 'XTE_TOO_LARGE'
        if abs(math.degrees(herr)) > p.max_heading_err_deg:
            return 'HEADING_ERROR_TOO_LARGE'
        return None

    def step(self, pose, v_meas, now, pose_age=0.0, std_xy=None, std_yaw_deg=None, amcl_age=None,
             mux_mode='AUTO_ACTIVE', mux_fresh=True, yaw_rate=None):
        """-> dict(publish, speed, steer, reason, xte, heading_err, Ld, target, v_target, idx)
        yaw_rate: gyro z [rad/s] or None (controller mpc only)"""
        p, P = self.p, self.path
        pose_meas = pose
        m_age = self.motion_age(abs(v_meas) if v_meas is not None else 0.0, now)
        if pose is None:
            return dict(publish=False, reason='NO_POSE', speed=0.0, steer=0.0)
        x, y, th = pose
        k = self.nearest(x, y)
        nx, ny = -math.sin(P['yaw'][k]), math.cos(P['yaw'][k])
        xte = (x - P['x'][k]) * nx + (y - P['y'][k]) * ny
        herr = wrap(th - P['yaw'][k])
        v = abs(v_meas) if v_meas is not None else 0.0
        Ld = min(p.lookahead_max_m, max(p.lookahead_min_m, p.lookahead_base_m + p.lookahead_gain_s * v))
        Ld_base, kap = Ld, self.kappa_ahead(k, Ld)            # 14 Dec: status / replay; Ld unchanged unless opted in
        if p.lookahead_curv_k > 0:                             # H1
            Ld = max(p.lookahead_min_m, Ld_base / (1.0 + p.lookahead_curv_k * kap))
        if p.lookahead_min_from_xte:                           # H2
            Ld = max(Ld, math.sqrt(2.0) * abs(xte))
        proj = None
        if p.steer_delay_s > 0 and v > 0:            # 11 Dec: steer from where the car will be when it acts
            proj = project_pose((x, y, th), v, self.last_steer, p.steer_delay_s, self.L)
            x, y, th = proj
            k_meas, k = k, self.nearest(x, y)
            self.idx = k_meas                        # progress keeps following the measured pose
        tx, ty = self.target(k, Ld)
        dx, dy = tx - x, ty - y
        c, s = math.cos(th), math.sin(th)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        d = max(math.hypot(lx, ly), 1e-6)
        alpha = math.atan2(ly, lx)
        steer = math.atan2(2.0 * self.L * math.sin(alpha), d)
        steer = max(-p.max_steer_right_rad, min(p.max_steer_left_rad, steer))
        self.last_steer = steer
        if proj is not None:
            k = k_meas
        v_target = float(self.profile[k]) if self.profile is not None else p.speed_mps
        if amcl_age is not None and p.amcl_age_from_motion_start and m_age is not None:
            amcl_age = min(amcl_age, m_age)
        reason = self.checks(pose_age, xte, herr, std_xy, std_yaw_deg, amcl_age, v)
        active = mux_fresh and mux_mode == 'AUTO_ACTIVE'
        if not active:
            self.active_since = None
        elif self.active_since is None:
            self.active_since = now
        fz = {}
        if self.fuzzy is not None:                  # 23 Dec (AI project): fuzzy speed supervisor (fuzzy_speed.py)
            if active and reason is None:
                a_dem = self.demand_ahead(k, max(0.5, v * FUZZY_LOOKAHEAD_S))
                # 27 Dec: a line corrected from the car's own laps is moved on purpose; its usual, wanted offset is not an
                # error (column xte_expected_m of the path CSV; 0 = as before)
                e_fz = xte - (float(P['xte_expected'][k]) if 'xte_expected' in P else 0.0)
                scale = self.fuzzy.update(a_dem, abs(e_fz), std_xy if std_xy is not None else 0.0, now)
            else:
                a_dem, scale = None, self.fuzzy.reset()
            fz = dict(fuzzy_speed=p.fuzzy_speed, fuzzy_scale=round(scale, 3), fuzzy_raw=round(self.fuzzy.raw, 3),
                      fuzzy_demand=None if a_dem is None else round(a_dem, 2), fuzzy_rule=self.fuzzy.top_rule())
            if p.fuzzy_speed == 'on':
                v_cap = p.v_max_mps if self.profile is not None else p.speed_mps
                v_target = min(v_target * scale, v_cap)
                if self.mpc is not None:
                    self.mpc.ln.v = np.minimum(self.mpc_v0 * scale, v_cap)
        speed = min(v_target, p.accel_mps2 * (now - self.active_since)) if active else 0.0
        extra = dict(fz)
        if self.mpc is not None:                    # 16 Dec: MPC steering, PP's everything else
            steer_pp = steer
            steer_mpc = None
            if active and reason is None:
                out, _, _ = self.mpc(pose_meas[0], pose_meas[1], pose_meas[2], v, vy=None, r=yaw_rate,
                                     age=max(0.0, pose_age or 0.0))
                # 23 Dec: the MPC's angle is what the car gets; the command = that / the gain of that side (1.0: unchanged)
                u = float(out[0])
                steer_mpc = max(-p.max_steer_right_rad, min(p.max_steer_left_rad, u / (self.mpc_gl if u > 0 else self.mpc_gr)))
                if p.controller in ('mpc', 'ann'):
                    steer = steer_mpc
                    if self.play is not None:       # 26 Dec: steering play taken up before the command is sent
                        steer, wheel = self.play(steer_mpc)
                        self.mpc.correct_last(wheel * (self.mpc_gl if wheel > 0 else self.mpc_gr))
                else:                               # mpc_shadow: PP drives, the MPC is told what was really sent
                    self.mpc.correct_last(steer * (self.mpc_gl if steer > 0 else self.mpc_gr))
            else:
                self.mpc.reset()                    # its delay pipe only knows commands the car really got
                if self.play is not None:
                    self.play.reset(steer)
            self.last_steer = steer
            extra.update(controller=p.controller, steer_pp=steer_pp, steer_mpc=steer_mpc,
                         mpc_offset_rad=round(self.mpc.bias, 4), yaw_rate=yaw_rate)
            if self.play is not None:               # 26 Dec: the wheel angle the play model expects (command units)
                extra.update(steer_wheel=self.play.wheel)
        if self.box is not None:                    # 21 Dec: lowers the speed only; steering untouched
            vcap, binfo = self.box.cap(k, v, now)
            binfo['box_speed'] = p.box_speed
            binfo['box_capped'] = bool(vcap < speed)
            if p.box_speed == 'on':
                # pull away gently once the box is gone: the command rises at most a_accel_mps2 (the profile's own
                # acceleration) from the last one, so 0 -> race speed is a ramp, not a step
                prev_t, prev_v = self.box_prev
                if prev_t is not None:
                    speed = min(speed, prev_v + p.a_accel_mps2 * max(0.0, now - prev_t))
                speed = min(speed, vcap)
            extra.update(binfo)
        if self.box is not None:
            self.box_prev = (now, speed if (reason is None and active) else 0.0)
        return dict(publish=reason is None, reason=reason, speed=speed if reason is None else 0.0, steer=steer,
                    **extra, xte=xte, heading_err=herr, Ld=Ld, Ld_base=Ld_base, kappa_ahead=kap, target=(tx, ty),
                    v_target=v_target, idx=k, active=active,
                    amcl_age_eff=amcl_age, projected=None if proj is None else [round(q, 4) for q in proj])

    def log_events(self, reason, log, now=None):
        """log each stop reason once when it starts and once when it clears"""
        for r in STOPS:
            on = reason == r
            if on and r not in self.events:
                self.events[r] = now
                log('STOP PUBLISHING: %s' % r)
            elif not on and r in self.events:
                del self.events[r]
                log('cleared: %s' % r)


# ---------------------------------------------------------------- kinematic bicycle simulation

def simulate(path, params, wheelbase, T=None, laps=2.0, dt_ctrl=0.05, steer_delay_s=0.1, steer_tau_s=0.08,
             speed_tau_s=0.3, start=(0.0, 0.0, 0.0), noise=None, dropout=None, seed=0, steer_offset=0.0, steer_gain=1.0, steer_gain_right=None,
             plant=None, amcl_std=None):
    """Kinematic bicycle (rear axle), integration 5 ms, control every dt_ctrl, steering: transport delay
    steer_delay_s + first-order lag steer_tau_s; speed: first-order lag speed_tau_s.
    start = (along m, left m, yaw deg) offset from path point 0. noise = (xy_std m, yaw_std deg, corr s): Gauss-Markov
    pose error (AMCL-like). dropout = (t0, t1): no pose in [t0, t1).
    plant (23 Dec, AI project): a steering model with step(command, v, dt) -> turn rate, called every integration step
    with the driver's command, in place of the delay / lag / gain / offset above (steer_nn.NNPlant = the learned car,
    the digital twin; steer_nn.PhysPlant = the best physics model). None = unchanged.
    amcl_std (23 Dec): (xy m, yaw deg), or a function of t giving it, reported to the tracker as the AMCL covariance
    (its checks and fuzzy_speed see it); None = no covariance, as before. -> dict of arrays + metrics"""
    rng = np.random.default_rng(seed)
    tr = Tracker(path, params, wheelbase)
    P = path
    x0, y0, th0 = P['x'][0], P['y'][0], P['yaw'][0]
    x = x0 + start[0] * math.cos(th0) - start[1] * math.sin(th0)
    y = y0 + start[0] * math.sin(th0) + start[1] * math.cos(th0)
    th = wrap(th0 + math.radians(start[2]))
    v, delta = 0.0, 0.0
    dt = 0.005
    nsub = int(round(dt_ctrl / dt))
    qdelay = [0.0] * max(0, int(round(steer_delay_s / dt_ctrl)))
    if T is None:
        T = laps * P['length'] / max(0.1, (params.get('v_max_mps', 1.0) if params.get('speed_profile') else
                                          params.get('speed_mps', 0.3)) * 0.6) + 5.0
    cmd_speed, cmd_steer = 0.0, 0.0
    last_pub = 0.0
    nerr = np.zeros(3)
    out = dict(t=[], x=[], y=[], th=[], v=[], delta=[], cmd_steer=[], pub=[], xte_true=[], reason=[], s=[])
    progress, prev_k = 0.0, None
    t = 0.0
    while t < T:
        if noise is not None:
            a = math.exp(-dt_ctrl / noise[2])
            nerr = a * nerr + math.sqrt(1 - a * a) * rng.normal(0, 1, 3) * np.array(
                [noise[0], noise[0], math.radians(noise[1])])
        meas = (x + nerr[0], y + nerr[1], wrap(th + nerr[2]))
        if dropout is not None and dropout[0] <= t < dropout[1]:
            age = t - dropout[0] + dt_ctrl
        else:
            age = 0.02
        if amcl_std is None:
            r = tr.step(meas, v, t, pose_age=age, yaw_rate=v * math.tan(delta) / wheelbase)
        else:
            sd = amcl_std(t) if callable(amcl_std) else amcl_std
            r = tr.step(meas, v, t, pose_age=age, std_xy=sd[0], std_yaw_deg=sd[1], yaw_rate=v * math.tan(delta) / wheelbase)
        if r['publish']:
            cmd_speed, cmd_steer = r['speed'], r['steer']
            last_pub = t
        elif t - last_pub > 0.22:                       # the mux's command TTL: stop (and latch) without commands
            cmd_speed = 0.0
        qdelay.append(cmd_steer)
        c_ = qdelay.pop(0)                                   # 16 Dec: a steering offset (the car's drift); 23 Dec:
        #   steer_gain = road-wheel angle per radian commanded (22 Dec bags: about 1.10), steer_gain_right for
        #   right turns (None = steer_gain)
        target_delta = (steer_gain if c_ > 0 or steer_gain_right is None else steer_gain_right) * c_ + steer_offset
        for _ in range(nsub):
            if plant is not None:                            # 23 Dec: the turn rate from a steering model (steer_nn)
                v += (cmd_speed - v) * dt / speed_tau_s
                yr = plant.step(cmd_steer, v, dt)
                delta = math.atan(yr * wheelbase / v) if v > 0.05 else 0.0     # its bicycle angle (logs, gyro)
                x += v * math.cos(th) * dt
                y += v * math.sin(th) * dt
                th = wrap(th + yr * dt)
                continue
            delta += (target_delta - delta) * dt / steer_tau_s
            v += (cmd_speed - v) * dt / speed_tau_s
            x += v * math.cos(th) * dt
            y += v * math.sin(th) * dt
            th = wrap(th + v * math.tan(delta) / wheelbase * dt)
        t += dt_ctrl
        # true cross-track and progress
        k = int(np.argmin((P['x'] - x) ** 2 + (P['y'] - y) ** 2))
        nx, ny = -math.sin(P['yaw'][k]), math.cos(P['yaw'][k])
        if prev_k is not None:
            dk = P['s'][k] - P['s'][prev_k]
            if P['closed'] and dk < -0.5 * P['length']:
                dk += P['length']
            elif P['closed'] and dk > 0.5 * P['length']:
                dk -= P['length']
            progress += dk
        prev_k = k
        for key, val in (('t', t), ('x', x), ('y', y), ('th', th), ('v', v), ('delta', delta), ('cmd_steer', cmd_steer),
                         ('pub', r['publish']), ('xte_true', (x - P['x'][k]) * nx + (y - P['y'][k]) * ny),
                         ('reason', r['reason']), ('s', progress)):
            out[key].append(val)
        if not P['closed'] and k >= P['n'] - 2:
            break
        if P['closed'] and progress >= laps * P['length']:
            break
    for key in out:
        if key != 'reason':
            out[key] = np.array(out[key])
    return out, tr


def metrics(o, p, settle_m=1.0, length=None):
    """XTE RMS / max after settle_m of progress, longest time with the command at a steering clamp, lap times"""
    m = o['s'] >= settle_m
    e = np.abs(o['xte_true'][m])
    cl = (np.abs(o['cmd_steer'] - p['max_steer_left_rad']) < 1e-6) | (np.abs(o['cmd_steer'] + p['max_steer_right_rad']) < 1e-6)
    longest, run = 0.0, 0.0
    for c in cl:
        run = run + 0.05 if c else 0.0
        longest = max(longest, run)
    r = dict(xte_rms=round(float(np.sqrt(np.mean(e ** 2))), 4) if e.size else None,
             xte_max=round(float(e.max()), 4) if e.size else None, clamp_s=round(longest, 2),
             v_max=round(float(o['v'].max()), 3))
    if length:
        laps = []
        for n in (1, 2):
            i = np.nonzero(o['s'] >= n * length)[0]
            if i.size:
                laps.append(float(o['t'][i[0]]))
        if laps:
            r['lap1_s'] = round(laps[0], 2)
        if len(laps) > 1:
            r['lap2_s'] = round(laps[1] - laps[0], 2)
    return r


def test_paths(path=None):
    """straight (10 m, open), circle R 1.5 m (left), and the real path when given"""
    out = {}
    xs = np.arange(0, 10.0, 0.05)
    out['straight'] = make_path(xs, np.zeros_like(xs), closed=False)
    a = np.arange(0, 2 * math.pi, 0.05 / 1.5)
    out['circle_R1.5'] = make_path(1.5 * np.sin(a), 1.5 - 1.5 * np.cos(a), kappa=np.full(a.size, 1 / 1.5))
    if path is not None:
        out['path'] = path
    return out


def oval_path(S, R, ds=0.05):
    """closed oval (self-test, 11 Dec): straights S m, bends of radius R m, counter-clockwise"""
    pts = [(x, 0.0) for x in np.arange(0.0, S, ds)]
    pts += [(S + R * math.sin(a), R - R * math.cos(a)) for a in np.arange(0.0, math.pi, ds / R)]
    pts += [(x, 2 * R) for x in np.arange(S, 0.0, -ds)]
    pts += [(-R * math.sin(a), R + R * math.cos(a)) for a in np.arange(0.0, math.pi, ds / R)]
    p = np.array(pts)
    return make_path(p[:, 0], p[:, 1])


def sim_report(path_csv, out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    wheelbase = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    path = load_path(path_csv)
    rows = []
    cases = [('const %.1f' % v, dict(speed_mps=v)) for v in (0.3, 0.5, 0.7, 1.0)]
    cases += [('profile vmax %.1f' % vm, dict(speed_profile=True, v_max_mps=vm)) for vm in (1.0, 1.5)]
    traces = {}
    for pname, P in test_paths(path).items():
        for cname, prm in cases:
            if pname != 'path' and cname.startswith('profile'):
                continue
            o, tr = simulate(P, prm, wheelbase, laps=2.0 if P['closed'] else 1.0)
            mt = metrics(o, dict(DEFAULTS, **prm), length=P['length'] if P['closed'] else None)
            if pname == 'path':
                mt['PASS'] = bool(mt['xte_rms'] <= 0.08 and mt['xte_max'] <= 0.20 and mt['clamp_s'] <= 0.5)
                if tr.profile_info:
                    mt['profile_lap_s'] = tr.profile_info['lap_time_s']
                traces[cname] = o
            rows.append(dict(path=pname, case=cname, **mt))
    # robustness on the real path at 0.5 m/s
    rob = []
    o, _ = simulate(path, dict(speed_mps=0.5), wheelbase, laps=1.0, start=(0.0, 0.3, 15.0))
    rob.append(dict(test='start 0.3 m left, +15 deg', **metrics(o, DEFAULTS, settle_m=3.0),
                    first_pub=bool(o['pub'][0]), xte_after_2m=round(float(np.abs(o['xte_true'][o['s'] > 2.0][:5]).max()), 3)))
    for v in (0.5, 1.0):
        o, _ = simulate(path, dict(speed_mps=v), wheelbase, laps=1.0, noise=(0.03, 1.0, 0.5))
        rob.append(dict(test='AMCL-like pose noise 3 cm / 1 deg (0.5 s corr.), %.1f m/s' % v, **metrics(o, DEFAULTS)))
    o, _ = simulate(path, dict(speed_mps=0.7), wheelbase, laps=1.0, T=15.0, dropout=(6.0, 6.5))
    w = (o['t'] > 6.0) & (o['t'] <= 6.5)
    first_stop = o['t'][w & ~o['pub']]
    rob.append(dict(test='0.5 s pose dropout at 6 s, 0.7 m/s', not_published_s=round(float((~o['pub'][w]).sum() * 0.05), 2),
                    first_unpublished_after_s=round(float(first_stop[0] - 6.0), 2) if first_stop.size else None,
                    v_at_6_6=round(float(np.interp(6.6, o['t'], o['v'])), 3),
                    reasons=sorted(set(r for r in np.array(o['reason'], dtype=object)[w] if r))))
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    json.dump(dict(rows=rows, robustness=rob), open(Path(out_dir) / 'pp_sim.json', 'w'), indent=1)
    fig, axs = plt.subplots(1, 2, figsize=(15, 6))
    ax = axs[0]
    ax.plot(path['x'], path['y'], color='#666666', lw=1, ls='--', label='path')
    cols = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#6a4ce2']
    for c, (k, o) in zip(cols, traces.items()):
        ax.plot(o['x'], o['y'], color=c, lw=1.2, label=k)
    ax.set_aspect('equal')
    ax.legend(fontsize=8)
    ax.set_title('kinematic bicycle (50 ms control, 0.1 s steering delay) on the race path')
    ax = axs[1]
    for c, (k, o) in zip(cols, traces.items()):
        ax.plot(o['s'], o['xte_true'], color=c, lw=1, label=k)
    ax.axhline(0.08, color='#666666', ls=':')
    ax.axhline(-0.08, color='#666666', ls=':')
    ax.set_xlabel('progress (m)')
    ax.set_ylabel('cross-track error (m)')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(Path(out_dir) / 'pp_sim.png', dpi=110)
    return rows, rob


# ---------------------------------------------------------------- offline open-loop replay

def motion_triggered(am, odom_at, min_d=0.025, min_a=0.03):
    """10 Dec: keep only the AMCL poses AMCL would publish without the 6 Dec nomotion-refresh loop: the first one,
    then one whenever the odometry moved >= min_d m or turned >= min_a rad since the last kept pose (the tuned
    config's update_min_d / update_min_a). Poses forced while standing are dropped."""
    keep, last = [], None
    for k in range(len(am)):
        o = odom_at(am[k, 0])
        if last is None or math.hypot(o[0] - last[0], o[1] - last[1]) >= min_d or abs(wrap(o[2] - last[2])) >= min_a:
            keep.append(k)
            last = o
    return am[keep]


def xte_split(t, v, xte, target, frac=0.9):
    """11 Dec: XTE without the standing start: from the first tick with |v| >= frac x target to the end.
    -> dict(target_mps, from_s, xte_rms, xte_max, ticks) or None when the speed never got there."""
    t, v, xte = np.asarray(t, float), np.abs(np.asarray(v, float)), np.asarray(xte, float)
    if not (target and target > 0):
        return None
    k = np.nonzero(v >= frac * target)[0]
    if not k.size:
        return None
    e = xte[k[0]:]
    return dict(target_mps=round(float(target), 3), frac=frac, from_s=round(float(t[k[0]]), 2),
                xte_rms=round(float(np.sqrt(np.mean(e ** 2))), 3), xte_max=round(float(np.abs(e).max()), 3),
                ticks=int(e.size))


def replay(folder, amcl_bag, path_csv, out_dir, params=None, no_refresh=False):
    """The run's odometry TF (odom -> base_link) + the AMCL record (/amcl_shadow/pose) -> composed pose at 20 Hz
    over the run's AUTO_ACTIVE time; the tracker's steering vs the car's /exploration/drive steering.
    no_refresh (10 Dec): drop the AMCL poses the refresh loop forced while standing (motion_triggered)."""
    import analyze
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    data = analyze.read_bag(str(Path(folder) / 'bag'))
    ob = []
    for t, m in data.get('/tf', []):
        for tf in m.transforms:
            if tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_link':
                q = tf.transform.rotation
                ob.append((tf.header.stamp.sec + 1e-9 * tf.header.stamp.nanosec, tf.transform.translation.x,
                           tf.transform.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
    ob = np.array(sorted(ob))
    am = []
    for t, m in analyze.read_bag(amcl_bag).get('/amcl_shadow/pose', []):
        q = m.pose.pose.orientation
        c = m.pose.covariance
        am.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position.x, m.pose.pose.position.y,
                   math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)), c[0], c[7], c[35]))
    am = np.array(am)
    vel = np.array([(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.twist.twist.linear.x)
                    for t, m in data.get('/odom_vesc_observe', [])])
    drv = np.array([(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.drive.speed, m.drive.steering_angle)
                    for t, m in data.get('/exploration/drive', [])])
    st = []
    for t, m in data.get('/control/status', []):
        try:
            st.append((t, json.loads(m.data).get('mode') == 'AUTO_ACTIVE'))
        except ValueError:
            pass
    st = np.array(st)
    act = st[st[:, 1] > 0, 0]
    t0, t1 = act.min(), act.max()
    unw = np.unwrap(ob[:, 3])

    def odom_at(t):
        return (float(np.interp(t, ob[:, 0], ob[:, 1])), float(np.interp(t, ob[:, 0], ob[:, 2])),
                wrap(float(np.interp(t, ob[:, 0], unw))))

    if no_refresh:
        n_all = len(am)
        am = motion_triggered(am, odom_at)
        print('no_refresh: kept %d of %d AMCL poses (motion-triggered only)' % (len(am), n_all))
    tr = Tracker(load_path(path_csv), params or {})
    rows = []
    for t in np.arange(t0, t1, 0.05):
        k = np.searchsorted(am[:, 0], t) - 1
        if k < 0:
            continue
        C = correction(tuple(am[k, 1:4]), odom_at(am[k, 0]))
        pose = compose(C, odom_at(t))
        v = float(np.interp(t, vel[:, 0], vel[:, 1])) if len(vel) else 0.0
        r = tr.step(pose, v, t, pose_age=0.02, std_xy=math.sqrt(max(am[k, 4], am[k, 5])),
                    std_yaw_deg=math.degrees(math.sqrt(am[k, 6])), amcl_age=t - am[k, 0])
        car = float(np.interp(t, drv[:, 0], drv[:, 2])) if len(drv) else float('nan')
        rows.append((t - t0, pose[0], pose[1], pose[2], r['steer'], car, r['xte'], math.degrees(r['heading_err']),
                     r['Ld'], int(r['publish']), r['reason'] or '', v, r['Ld_base'], r['kappa_ahead']))
    Path(out_dir).mkdir(parents=True, exist_ok=True)
    with open(Path(out_dir) / 'pp_replay.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'x', 'y', 'yaw', 'pp_steer', 'car_steer', 'xte', 'heading_err_deg', 'Ld', 'publish', 'reason', 'v_meas',
                    'Ld_base', 'kappa_ahead'])
        w.writerows(rows)
    a = np.array([r[:10] for r in rows], float)
    reasons, moving_reasons = {}, {}
    for r in rows:
        if r[10]:
            reasons[r[10]] = reasons.get(r[10], 0) + 1
            if abs(r[11]) > MOVING_MPS:
                moving_reasons[r[10]] = moving_reasons.get(r[10], 0) + 1
    vv = np.abs(np.array([r[11] for r in rows]))
    # 11 Dec: the run's target speed = the largest speed the car's driver commanded while AUTO_ACTIVE (the replay
    # tracker's own speed parameter is not the run's); else the tracker's
    cmd = drv[(drv[:, 0] >= t0) & (drv[:, 0] <= t1), 1] if len(drv) else np.array([])
    target = float(cmd.max()) if cmd.size and cmd.max() > 0 else (tr.p.v_max_mps if tr.p.speed_profile
                                                                    else tr.p.speed_mps)
    starts = int(np.sum((vv[1:] > MOVING_MPS) & (vv[:-1] <= MOVING_MPS)))
    st_starts = sum(1 for i in range(1, len(rows)) if rows[i][10] == 'AMCL_STALE' and rows[i - 1][10] != 'AMCL_STALE')
    s = dict(ticks=len(rows), duration_s=round(float(a[-1, 0]), 1),
             steer_diff_rms=round(float(np.sqrt(np.nanmean((a[:, 4] - a[:, 5]) ** 2))), 4),
             steer_corr=round(float(np.corrcoef(a[:, 4], a[:, 5])[0, 1]), 3),
             xte_rms=round(float(np.sqrt(np.mean(a[:, 6] ** 2))), 3), xte_max=round(float(np.abs(a[:, 6]).max()), 3),
             not_published_ticks=reasons, not_published_while_moving=moving_reasons,
             motion_starts=starts, amcl_stale_events=st_starts, no_refresh=bool(no_refresh),
             xte_moving=xte_split(a[:, 0], vv, a[:, 6], target),
             amcl_poses_used=int(len(am)), amcl_age_from_motion_start=bool(tr.p.amcl_age_from_motion_start))
    json.dump(s, open(Path(out_dir) / 'pp_replay.json', 'w'), indent=1)
    fig, axs = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    axs[0].plot(a[:, 0], a[:, 5], color='#257de0', lw=1.2, label='car (reactive wall driver) /exploration/drive')
    axs[0].plot(a[:, 0], a[:, 4], color='#f47230', lw=1.2, label='pure pursuit (open loop, same pose)')
    axs[0].set_ylabel('steering (rad, + left)')
    axs[0].legend(fontsize=8)
    axs[1].plot(a[:, 0], a[:, 6], color='#00b894', lw=1.2)
    axs[1].axhline(0.4, color='#ec4647', ls='--', lw=0.8)
    axs[1].axhline(-0.4, color='#ec4647', ls='--', lw=0.8)
    axs[1].set_ylabel('car line vs path XTE (m)')
    axs[2].plot(a[:, 0], a[:, 7], color='#6a4ce2', lw=1.2)
    axs[2].set_ylabel('heading error (deg)')
    axs[2].set_xlabel('time since AUTO_ACTIVE (s)')
    for ax in axs:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(Path(out_dir) / 'pp_replay.png', dpi=110)
    return s


# ---------------------------------------------------------------- self-test

def supervisor_fields(p):
    """6 Dec: the fields auto_supervisor.py --driver pure_pursuit checks (same keys as reactive_driver's status):
    speed_param = the top speed this driver can command (= the mux max_speed_mps it must match), limits = steering."""
    return dict(mode='pure_pursuit', speed_param=float(p.v_max_mps if p.speed_profile else p.speed_mps),
                limits=[float(p.max_steer_left_rad), -float(p.max_steer_right_rad)])


def self_test_14dec(wheelbase):
    """H1 lookahead_curv_k / H2 lookahead_min_from_xte: defaults = today's Ld and commands exactly"""
    for bad in (dict(lookahead_curv_k=-0.1), dict(lookahead_curv_k=11.0), dict(lookahead_curv_k=float('nan')),
                dict(lookahead_min_from_xte='yes')):
        try:
            validate(bad)
            raise AssertionError('accepted %r' % (bad,))
        except ValueError:
            pass
    S, R, ds = 4.0, 1.0, 0.05                          # oval with its curvature column (straights 0, bends 1 / R)
    arc = np.arange(0.0, math.pi, ds / R)
    st, back = np.arange(0.0, S, ds), np.arange(S, 0.0, -ds)
    pts = ([(x, 0.0) for x in st] + [(S + R * math.sin(a), R - R * math.cos(a)) for a in arc] +
           [(x, 2 * R) for x in back] + [(-R * math.sin(a), R + R * math.cos(a)) for a in arc])
    kap = [0.0] * st.size + [1 / R] * arc.size + [0.0] * back.size + [1 / R] * arc.size
    P = np.array(pts)
    path = make_path(P[:, 0], P[:, 1], kappa=kap)
    race = dict(lookahead_gain_s=0.8, lookahead_max_m=2.2)
    poses = [((x, 0.03, 0.02), 1.6) for x in np.arange(0.2, 3.9, 0.1)] + [((S + 0.5, 0.15, 0.9), 1.2)]
    base, zero, k1 = Tracker(path, race, wheelbase), Tracker(path, dict(race, lookahead_curv_k=0.0), wheelbase), \
        Tracker(path, dict(race, lookahead_curv_k=1.0), wheelbase)
    shorter = 0
    for i, (pose, v) in enumerate(poses):
        a, b, c = (t.step(pose, v, 0.05 * i) for t in (base, zero, k1))
        assert a == b, (a, b)                                                     # k = 0: identical, every field
        assert a['Ld'] == min(2.2, max(0.6, 0.3 + 0.8 * v))                      # = today's formula
        if a['kappa_ahead'] == 0.0:
            assert c['Ld'] == c['Ld_base'] == a['Ld'] and c['steer'] == a['steer']   # straight ahead: unchanged
        else:
            assert 0.6 <= c['Ld'] < c['Ld_base'] and abs(c['Ld'] - max(0.6, c['Ld_base'] / 2.0)) < 1e-12
            shorter += 1
    assert shorter >= 5, shorter
    # H2: Ld >= sqrt(2) |xte| (needs a low lookahead_min_m to matter)
    lo = dict(lookahead_base_m=0.1, lookahead_gain_s=0.0, lookahead_min_m=0.2, max_xte_m=0.5)
    r0 = Tracker(path, lo, wheelbase).step((1.0, 0.3, 0.0), 0.5, 0.0)
    r1 = Tracker(path, dict(lo, lookahead_min_from_xte=True), wheelbase).step((1.0, 0.3, 0.0), 0.5, 0.0)
    assert abs(r0['Ld'] - 0.2) < 1e-12 and abs(r1['Ld'] - math.sqrt(2) * abs(r1['xte'])) < 1e-12 and r1['Ld'] > 0.4
    r2 = Tracker(path, dict(race, lookahead_min_from_xte=True), wheelbase).step((1.0, 0.3, 0.0), 1.6, 0.0)
    r3 = Tracker(path, race, wheelbase).step((1.0, 0.3, 0.0), 1.6, 0.0)
    assert r2 == r3                                   # race settings: never binds (sqrt(2) x 0.3 < Ld 1.58)
    print('PASS: 14 Dec lookahead_curv_k 0 (default) = today (every step field, Ld = clamp(0.3 + 0.8 v)); k 1: Ld '
          'unchanged with a straight ahead, Ld_base / (1 + k kappa) >= min before / in the bend (%d poses); '
          'lookahead_min_from_xte: Ld >= sqrt(2) |xte| with a low minimum, no change at the race settings; '
          'bad values refused. publish_hz range (10, 50].' % shorter)


def self_test_16dec_mpc(wheelbase):
    """16 Dec: controller mpc (opt-in). Default pp unchanged; vendored core = the sim repo's. Oval R 1.0 m (the
    tightest bend of the race lines), kinematic car, steering 0.25 / 0.30 s late (15 Dec slides: 0.23-0.36 s) + 0.11 s
    servo lag + a 0.03 rad steering offset (the 15 Dec drift): the MPC finishes, beats PP (with and without its
    steer_delay_s 0.25) at 2 m/s and finds the offset."""
    import hashlib
    sha = hashlib.sha256((HERE / 'mpc_core.py').read_bytes()).hexdigest()[:12]
    assert MPC_CORE_SOURCE.endswith(sha), ('mpc_core.py is not the vendored copy', sha, MPC_CORE_SOURCE)
    assert validate({}).controller == 'pp'
    for bad in (dict(controller='lqr'), dict(mpc_delay_s=0.7), dict(mpc_tau_s=0.0), dict(mpc_horizon_s=5.0)):
        try:
            validate(bad)
            raise AssertionError('%r accepted' % bad)
        except ValueError:
            pass
    ov = oval_path(3.0, 1.0)
    ta, tb = Tracker(ov, {}, wheelbase), Tracker(ov, dict(controller='pp'), wheelbase)
    assert ta.mpc is None and tb.mpc is None
    res = {}
    for late in (0.25, 0.30):
        # 20 Dec: this test keeps the configuration it was written for (16 Dec defaults: told 0.25 / 0.11, r_du 10);
        # the 20 Dec defaults are tested on the 20 Dec measured steering chain in self_test_20dec_mpc
        for name, prm in (('pp', {}), ('pp-comp', dict(steer_delay_s=0.25)),
                          ('mpc', dict(controller='mpc', mpc_delay_s=0.25, mpc_tau_s=0.11, mpc_r_du=10.0))):
            for v in (1.0, 2.0):
                o, tr = simulate(ov, dict(speed_mps=v, max_xte_m=0.6, max_heading_err_deg=60.0, **prm), wheelbase,
                                 laps=3.0, steer_delay_s=late, steer_tau_s=0.11, steer_offset=0.03)
                m = metrics(o, dict(DEFAULTS, speed_mps=v), settle_m=ov['length'])     # from lap 2
                m['done'] = bool(o['s'][-1] >= 2.99 * ov['length'])
                m['offset'] = None if tr.mpc is None else round(tr.mpc.bias, 4)
                res[(late, name, v)] = m
    for late in (0.25, 0.30):
        for v in (1.0, 2.0):
            m = res[(late, 'mpc', v)]
            assert m['done'] and m['xte_max'] <= 0.26 and m['xte_rms'] <= 0.09, (late, v, m)
            assert abs(m['offset'] - 0.03) < 0.012, (late, v, m)
        for name in ('pp', 'pp-comp'):
            mp = res[(late, name, 2.0)]
            assert res[(late, 'mpc', 2.0)]['xte_rms'] < mp['xte_rms'] or not mp['done'], (late, name, mp)
    tr = Tracker(ov, dict(controller='mpc'), wheelbase)
    tr.step((0.0, 0.0, 0.0), 0.5, 0.0, mux_mode='AUTO_ACTIVE', yaw_rate=0.0)
    r = tr.step((0.0, 0.0, 0.0), 0.5, 0.05, mux_mode='ARMED', yaw_rate=0.0)
    assert r['controller'] == 'mpc' and 'steer_pp' in r and all(u == 0.0 for u in tr.mpc.sent)   # reset when not driving
    o_pp, _ = simulate(ov, dict(speed_mps=1.0), wheelbase, laps=1.0, steer_delay_s=0.25, steer_tau_s=0.11)
    o_sh, tr = simulate(ov, dict(speed_mps=1.0, controller='mpc_shadow'), wheelbase, laps=1.0, steer_delay_s=0.25,
                        steer_tau_s=0.11)
    assert np.array_equal(o_pp['cmd_steer'], o_sh['cmd_steer'])           # shadow: the car gets PP's steering only
    assert all(u == c for u, c in zip(tr.mpc.sent, o_sh['cmd_steer'][-tr.mpc.D:]))   # and the MPC knows it
    print('PASS 16 Dec controller mpc: default pp unchanged; mpc_shadow sends exactly PP\'s steering; mpc_core sha %s; oval R 1.0 m, 0.03 rad steering offset, '
          'from lap 2, XTE RMS / max m: %s' % (sha, '; '.join(
              'steering %.2f s late, %.0f m/s: PP %.3f / %.3f, PP steer_delay_s 0.25 %.3f / %.3f, MPC %.3f / %.3f '
              '(offset found %.3f rad)' % ((late, v) + tuple(res[(late, n, v)][k] for n in ('pp', 'pp-comp', 'mpc')
                                                             for k in ('xte_rms', 'xte_max'))
                                           + (res[(late, 'mpc', v)]['offset'],))
              for late in (0.25, 0.30) for v in (1.0, 2.0))))


def self_test_20dec_mpc(wheelbase):
    """20 Dec: the MPC defaults (mpc_delay_s 0.10, mpc_tau_s 0.12, mpc_r_du 30) on the real 20 Dec line
    (testdata/path_20261220_odom.csv, race lookahead 0.8 / 2.2, Gauss-Markov pose noise), the two steering chains
    fitted on the 20 Dec bags (0.20 s + 0.08 s, 0.10 s + 0.12 s), 1.0 m/s and the 2.0 m/s speed profile: the MPC
    finishes, stays within 0.12 m and has a lower XTE RMS than PP."""
    assert validate({}).mpc_delay_s == 0.10 and validate({}).mpc_tau_s == 0.12 and validate({}).mpc_r_du == 30.0
    for bad in (dict(mpc_r_du=0.5), dict(mpc_r_du=500.0)):
        try:
            validate(bad)
            raise AssertionError('%r accepted' % bad)
        except ValueError:
            pass
    path = load_path(HERE / 'testdata/path_20261220_odom.csv')
    out = []
    for late, tau in ((0.20, 0.08), (0.10, 0.12)):
        for v, prof in ((1.0, False), (2.0, True)):
            r = {}
            for name, prm in (('pp', {}), ('mpc', dict(controller='mpc'))):
                q = dict(speed_mps=v, lookahead_gain_s=0.8, lookahead_max_m=2.2, max_xte_m=0.6,
                         max_heading_err_deg=60.0, **prm)
                if prof:
                    q.update(speed_profile=True, v_max_mps=v)
                o, _ = simulate(path, q, wheelbase, T=200.0, laps=3.0, steer_delay_s=late, steer_tau_s=tau,
                                steer_offset=0.005, noise=(0.015, 0.3, 0.3))
                m = metrics(o, dict(DEFAULTS, **{k: x for k, x in q.items() if k in DEFAULTS}), settle_m=path['length'])
                m['done'] = bool(o['s'][-1] >= 2.99 * path['length'])
                r[name] = m
            assert r['mpc']['done'] and r['mpc']['xte_max'] <= 0.12, (late, tau, v, r['mpc'])
            assert r['mpc']['xte_rms'] < r['pp']['xte_rms'], (late, tau, v, r)
            out.append('chain %.2f + %.2f s, %.1f m/s%s: PP %.3f / %.3f, MPC %.3f / %.3f' % (
                late, tau, v, ' profile' if prof else '', r['pp']['xte_rms'], r['pp']['xte_max'],
                r['mpc']['xte_rms'], r['mpc']['xte_max']))
    print('PASS 20 Dec MPC defaults (0.10 / 0.12, r_du 30) on the real 20 Dec line, XTE RMS / max m: ' + '; '.join(out))


def self_test_23dec_gain(wheelbase):
    """23 Dec mpc_steer_gain: default 1.0 sends exactly what the MPC sent before; on the 22 Dec GA line
    (testdata/path_20261222_ga.csv) with GA-5's settings (3.0 m/s profile, a_lat 2.0, accel 1.5, lookahead 0.8 / 2.2)
    and the steering fitted to the 22 Dec bags (delay 0.18 s + lag 0.12 s, the car gets 1.10 x the command),
    mpc_steer_gain 1.10 has a lower XTE RMS and max than 1.0; on the chain the MPC assumes (0.10 + 0.12 s, gain 1.00)
    it still stays within 0.12 m."""
    assert validate({}).mpc_steer_gain == 1.0 and validate({}).mpc_steer_gain_right == 0.0
    for bad in (dict(mpc_steer_gain=0.5), dict(mpc_steer_gain=1.5), dict(mpc_steer_gain_right=0.5),
                dict(mpc_steer_gain_right=1.5), dict(mpc_steer_gain_right=float('nan'))):
        try:
            validate(bad)
            raise AssertionError('%r accepted' % bad)
        except ValueError:
            pass
    path = load_path(HERE / 'testdata/path_20261222_ga.csv')
    q0 = dict(controller='mpc', speed_mps=3.0, accel_mps2=1.5, speed_profile=True, v_max_mps=3.0, a_lat_mps2=2.0,
              a_accel_mps2=1.5, lookahead_gain_s=0.8, lookahead_max_m=2.2, max_xte_m=0.6, max_heading_err_deg=45.0)

    def run(gain, chain, laps=3.0, right=None, plant_right=None, **kw):
        q = dict(q0, **kw)
        if gain is not None:
            q['mpc_steer_gain'] = gain
        if right is not None:
            q['mpc_steer_gain_right'] = right
        o, _ = simulate(path, q, wheelbase, laps=laps, steer_delay_s=chain[0], steer_tau_s=chain[1],
                        steer_gain=chain[2], steer_gain_right=plant_right, noise=(0.015, 0.3, 0.3), seed=0)
        m = metrics(o, dict(DEFAULTS, **{k: x for k, x in q.items() if k in DEFAULTS}), settle_m=0.3 * path['length'])
        m['done'] = bool(o['s'][-1] >= (laps - 0.01) * path['length'])
        return o, m

    o_def, _ = run(None, (0.18, 0.12, 1.10), laps=1.0)
    o_one, _ = run(1.0, (0.18, 0.12, 1.10), laps=1.0)
    assert np.array_equal(o_def['cmd_steer'], o_one['cmd_steer'])           # 1.0 = today's MPC, bit for bit
    _, today = run(1.0, (0.18, 0.12, 1.10))
    _, fixed = run(1.10, (0.18, 0.12, 1.10))
    _, other = run(1.10, (0.10, 0.12, 1.00))
    assert today['done'] and fixed['done'] and other['done'], (today, fixed, other)
    assert fixed['xte_rms'] < today['xte_rms'] and fixed['xte_max'] < today['xte_max'], (today, fixed)
    assert other['xte_max'] <= 0.12, other
    o_sym, _ = run(1.10, (0.18, 0.12, 1.10), laps=1.0, right=1.10)
    o_r0, _ = run(1.10, (0.18, 0.12, 1.10), laps=1.0)
    assert np.array_equal(o_sym['cmd_steer'], o_r0['cmd_steer'])           # right 0 = the same gain both sides
    # a car that turns 1.055 x left and 1.24 x right (gains fitted per side on the 22 Dec bags), a_lat 2.5
    _, both = run(1.10, (0.18, 0.12, 1.055), plant_right=1.24, a_lat_mps2=2.5)
    _, sides = run(1.055, (0.18, 0.12, 1.055), right=1.24, plant_right=1.24, a_lat_mps2=2.5)
    assert sides['done'] and sides['xte_max'] < both['xte_max'], (both, sides)
    print('PASS 23 Dec mpc_steer_gain (default 1.0 = the 22 Dec MPC exactly; GA line, GA-5 settings, measured chain '
          '0.18 + 0.12 s gain 1.10: XTE RMS / max %.3f / %.3f m at 1.0 -> %.3f / %.3f m at 1.10; chain 0.10 + 0.12 s '
          'gain 1.00: %.3f / %.3f m; car left 1.055 / right 1.24 at a_lat 2.5: one gain 1.10 %.3f / %.3f m, '
          'mpc_steer_gain 1.055 + mpc_steer_gain_right 1.24 %.3f / %.3f m)' % (
              today['xte_rms'], today['xte_max'], fixed['xte_rms'], fixed['xte_max'], other['xte_rms'], other['xte_max'],
              both['xte_rms'], both['xte_max'], sides['xte_rms'], sides['xte_max']))


def self_test_26dec_play(wheelbase):
    """26 Dec mpc_play_rad: the inverse puts the wheels on the wanted angle; the defaults send exactly the commands of
    explicit zeros; on a car with the steering fitted to run 20261226_140456 (delay 0.107 s, lag 0.055 s, play 0.051 rad,
    gain 1.04) the compensated MPC has a lower XTE RMS and max than the settings of that run, also when the real play is
    0.03 / 0.07 rad."""
    from steer_nn import PhysPlant
    for bad in (dict(mpc_play_rad=-0.01), dict(mpc_play_rad=0.1), dict(mpc_play_deadband_rad=0.05), dict(mpc_q_e=0.0),
                dict(mpc_cg_front_m=0.3)):
        try:
            validate(bad)
            raise AssertionError('%r accepted' % bad)
        except ValueError:
            pass
    inv, pos = PlayInverse(0.05, 0.004, -0.315, 0.349), 0.0
    for i in range(200):                                    # the wheels of a car with 0.05 rad play follow the wish
        want = 0.15 * math.sin(0.13 * i)
        cmd, wheel = inv(want)
        pos = min(max(pos, cmd - 0.025), cmd + 0.025)
        assert abs(pos - want) <= 0.004 + 1e-9 and abs(pos - wheel) < 1e-9, (i, want, pos, wheel)
    assert inv(1.0)[0] == 0.349 and inv(-1.0)[0] == -0.315   # never past the car's lock
    path = load_path(HERE / 'testdata/path_20261222_ga.csv')
    q0 = dict(controller='mpc', speed_mps=3.0, accel_mps2=1.5, speed_profile=True, v_max_mps=3.0, a_lat_mps2=2.0,
              a_accel_mps2=1.5, lookahead_gain_s=0.8, lookahead_max_m=2.2, max_xte_m=0.6, max_heading_err_deg=45.0)
    old = dict(mpc_steer_gain=1.055, mpc_steer_gain_right=1.24)
    new = dict(mpc_steer_gain=1.04, mpc_steer_gain_right=1.04, mpc_play_rad=0.05, mpc_delay_s=0.05, mpc_tau_s=0.06)

    def run(kw, play, laps=2.0):
        q = dict(q0, **kw)
        o, _ = simulate(path, q, wheelbase, laps=laps, noise=(0.015, 0.3, 0.3), seed=0,
                        plant=PhysPlant(0.107, 0.055, 1.04, play_rad=play, grip_mps2=3.8, wheelbase=wheelbase))
        m = metrics(o, dict(DEFAULTS, **q), settle_m=0.3 * path['length'])
        assert o['s'][-1] >= (laps - 0.01) * path['length'], (kw, play, m)
        return o, m

    a, b = run({}, 0.051, 1.0)[0], run(dict(mpc_play_rad=0.0, mpc_q_e=10.0), 0.051, 1.0)[0]
    assert np.array_equal(a['cmd_steer'], b['cmd_steer'])
    out = []
    for play in (0.03, 0.051, 0.07):
        m0, m1 = run(old, play)[1], run(new, play)[1]
        assert m1['xte_rms'] < m0['xte_rms'] and m1['xte_max'] < m0['xte_max'], (play, m0, m1)
        out.append('%.3f rad %.3f / %.3f -> %.3f / %.3f' % (play, m0['xte_rms'], m0['xte_max'], m1['xte_rms'], m1['xte_max']))
    print('PASS 26 Dec mpc_play_rad (default 0 = the MPC as before; the wheels follow within the dead band; 22 Dec GA line, '
          '3 m/s, XTE RMS / max m, run settings of 20261226_140456 -> with play compensation, car play %s)' % '; '.join(out))


def self_test_23dec_fuzzy(wheelbase):
    """23 Dec fuzzy_speed (AI project): off (default) builds no supervisor; shadow computes it and puts it in the status
    but sends exactly what off sends; on, on the 22 Dec GA line with GA-5's settings, mpc_steer_gain 1.15, base a_lat
    2.5 and the learned car as the plant (steer_nn.NNPlant, the digital twin): 3 laps without a stop, max XTE below
    fixed a_lat 2.5's, lap faster than fixed a_lat 2.0's, never above v_max_mps."""
    import steer_nn
    assert validate({}).fuzzy_speed == 'off' and Tracker(oval_path(4.0, 1.5), {}, wheelbase).fuzzy is None
    # ROS parses -p fuzzy_speed:=on / off as YAML booleans
    assert validate(dict(fuzzy_speed=True)).fuzzy_speed == 'on' and validate(dict(fuzzy_speed=False)).fuzzy_speed == 'off'
    for bad in ('maybe', 'ON', 1):
        try:
            validate(dict(fuzzy_speed=bad))
            raise AssertionError('fuzzy_speed %r accepted' % (bad,))
        except ValueError:
            pass
    path = load_path(HERE / 'testdata/path_20261222_ga.csv')
    q0 = dict(controller='mpc', speed_mps=3.0, accel_mps2=1.5, speed_profile=True, v_max_mps=3.0, a_lat_mps2=2.5,
              a_accel_mps2=1.5, lookahead_gain_s=0.8, lookahead_max_m=2.2, max_xte_m=0.6, max_heading_err_deg=45.0,
              mpc_steer_gain=1.15)

    def run(fz, a_lat, laps=3.0):
        q = dict(q0, a_lat_mps2=a_lat, fuzzy_speed=fz)
        o, tr = simulate(path, q, wheelbase, laps=laps, plant=steer_nn.NNPlant(wheelbase=wheelbase),
                         noise=(0.015, 0.3, 0.3), seed=0)
        L = path['length']
        m = o['s'] >= 0.3 * L
        laps_t = [float(o['t'][np.nonzero(o['s'] >= n * L)[0][0]]) for n in (1, 2, 3) if np.any(o['s'] >= n * L)]
        return o, tr, dict(done=bool(o['s'][-1] >= (laps - 0.01) * L), stops=sum(1 for r in o['reason'] if r),
                           mx=float(np.abs(o['xte_true'][m]).max()), lap=float(np.mean(np.diff(laps_t))),
                           vmax=float(o['v'].max()))

    o_off, _, _ = run('off', 2.5, laps=1.0)
    o_sh, tr_sh, _ = run('shadow', 2.5, laps=1.0)
    assert np.array_equal(o_off['cmd_steer'], o_sh['cmd_steer']) and np.array_equal(o_off['v'], o_sh['v'])
    r = tr_sh.step((float(path['x'][40]), float(path['y'][40]), float(path['yaw'][40])), 2.0, 100.0)
    assert r['fuzzy_speed'] == 'shadow' and 0.6 <= r['fuzzy_scale'] <= 1.05 and r['fuzzy_rule'] is not None, r
    _, _, f25 = run('off', 2.5)
    _, _, f20 = run('off', 2.0)
    o_on, _, fz = run('on', 2.5)
    assert fz['done'] and fz['stops'] == 0 and fz['vmax'] <= 3.0 + 1e-6, fz
    assert fz['mx'] < f25['mx'] and fz['lap'] < f20['lap'], (fz, f25, f20)
    print('PASS 23 Dec fuzzy_speed (off = no supervisor, shadow = the same commands; GA line, GA-5 settings, gain 1.15, '
          'learned car: fixed a_lat 2.0 lap %.2f s max XTE %.3f m; fixed 2.5 %.2f s %.3f m; fuzzy on 2.5 %.2f s %.3f m)'
          % (f20['lap'], f20['mx'], f25['lap'], f25['mx'], fz['lap'], fz['mx']))


def self_test_24dec_ann(wheelbase):
    """24 Dec controller ann (AI project, simulation only): the steering network of ann_steer.py + fuzzy_speed on, on the
    22 Dec GA line it never saw, with GA-5's settings on the learned car: 3 laps without a stop, max XTE and lap time
    close to the MPC's; pp stays the default."""
    import ann_steer
    import steer_nn
    ann_steer.self_test()
    assert validate({}).controller == 'pp' and Tracker(oval_path(4.0, 1.5), {}, wheelbase).mpc is None
    path = load_path(HERE / 'testdata/path_20261222_ga.csv')
    L, r = path['length'], {}
    for c in ('mpc', 'ann'):
        q = dict(controller=c, speed_mps=3.0, accel_mps2=1.5, speed_profile=True, v_max_mps=3.0, a_lat_mps2=2.5,
                 a_accel_mps2=1.5, lookahead_gain_s=0.8, lookahead_max_m=2.2, max_xte_m=0.6, max_heading_err_deg=45.0,
                 mpc_steer_gain=1.15, fuzzy_speed='on')
        o, _ = simulate(path, q, wheelbase, laps=3.0, plant=steer_nn.NNPlant(wheelbase=wheelbase),
                        noise=(0.015, 0.3, 0.3), seed=0)
        t = [float(o['t'][np.nonzero(o['s'] >= n * L)[0][0]]) for n in (1, 3) if np.any(o['s'] >= n * L)]
        assert o['s'][-1] >= 2.99 * L and not any(o['reason']) and len(t) == 2, (c, o['s'][-1] / L)
        r[c] = ((t[1] - t[0]) / 2, float(np.abs(o['xte_true'][o['s'] >= 0.3 * L]).max()))
    assert r['ann'][1] < r['mpc'][1] + 0.04 and abs(r['ann'][0] - r['mpc'][0]) < 0.3, r
    print('PASS 24 Dec controller ann (network steers, fuzzy sets the speed, 22 Dec GA line, learned car: lap %.2f s max '
          'XTE %.3f m; MPC + fuzzy %.2f s %.3f m)' % (r['ann'] + r['mpc']))


def self_test_21dec_box(wheelbase, verbose=True):
    """21 Dec box_speed: oval (straights 12 m), box (0.30 m) on the line at x 8; car already at race speed at x 0.
    on: PP and MPC at 1.0 / 2.0 / 3.0 m/s brake to rest before the box (range 6 m above 2 m/s); steering unchanged;
    shadow: speed unchanged, cap in the status; off: no box keys; box 0.8 m beside the line: no slow-down."""
    from box_speed_core import fake_scan
    P = oval_path(12.0, 1.5)
    out = []

    def drive(ctrl, vr, mode, box=(8.0, 0.0), rng=4.0, T=8.0, dt=0.05, remove_at=None):
        tr = Tracker(P, dict(speed_profile=True, v_max_mps=vr, a_lat_mps2=4.0, controller=ctrl, box_speed=mode,
                             box_range_m=rng, max_xte_m=0.6), wheelbase)
        tr.active_since = -100.0
        x, y, th, v, delta, t = 0.0, 0.0, 0.0, vr, 0.0, 0.0
        gap_min, capped, keys, vmax_seen, dv_max, last_cmd = math.inf, False, set(), 0.0, 0.0, None
        while t < T:
            gone = remove_at is not None and t >= remove_at
            r_, a0, ai = fake_scan((x, y, th), [] if gone else [(box[0], box[1], 0.15)])
            if tr.box is not None:
                tr.box.update(r_, a0, ai, 0.02, 30.0, (x, y, th), t)
            r = tr.step((x, y, th), v, t, pose_age=0.02, yaw_rate=v * math.tan(delta) / wheelbase)
            keys |= set(k for k in r if k.startswith('box_'))
            capped |= bool(r.get('box_capped'))
            vc = r['speed'] if r['publish'] else 0.0
            if gone and last_cmd is not None:
                dv_max = max(dv_max, vc - last_cmd)
            last_cmd = vc
            v = max(vc, v - 2.4 * dt) if vc < v else min(vc, v + 2.0 * dt)
            delta = r['steer']
            for _ in range(5):
                x += v * math.cos(th) * dt / 5
                y += v * math.sin(th) * dt / 5
                th = wrap(th + v * math.tan(delta) / wheelbase * dt / 5)
            vmax_seen = max(vmax_seen, v)
            if abs(y - box[1]) < 0.3 and x < box[0]:
                gap_min = min(gap_min, box[0] - 0.15 - (x + 0.35))
            t += dt
        return dict(gap=gap_min, v_end=v, x_end=x, capped=capped, keys=keys, dv_max=dv_max)

    for ctrl in ('pp', 'mpc'):
        for vr in (1.0, 2.0, 3.0):
            rng = 4.0 if vr <= 2.0 else 6.0
            d = drive(ctrl, vr, 'on', rng=rng)
            out.append((ctrl, vr, rng, d))
            assert d['v_end'] < 0.05 and 0.3 < d['gap'] < 1.5 and d['x_end'] < 8.0, (ctrl, vr, d)
    d = drive('mpc', 2.0, 'on', T=14.0, remove_at=7.0)     # stopped, box taken away -> ramps back up
    assert d['x_end'] > 9.0 and d['dv_max'] <= 0.5 * 0.05 + 1e-6, d
    d = drive('pp', 2.0, 'shadow', T=3.0)
    assert d['capped'] and d['x_end'] > 5.0 and 'box_cap_mps' in d['keys'], d     # shadow: computed, not applied
    d = drive('pp', 2.0, 'off', T=2.0)
    assert not d['keys'], d
    d = drive('pp', 2.0, 'on', box=(8.0, 0.8), T=6.0)
    assert not d['capped'] and d['x_end'] > 9.0, d
    for bad in (dict(box_speed='fast'), dict(box_speed='on', box_a_brake_mps2=0.0)):
        try:
            validate(bad)
            raise AssertionError('accepted %r' % bad)
        except ValueError:
            pass
    if verbose:
        for ctrl, vr, rng, d in out:
            print('  box_speed on, %s %.1f m/s (range %.0f m): rest %.2f m before the box' % (ctrl, vr, rng, d['gap']))
    print('PASS 21 Dec box_speed (pp and mpc 1-3 m/s stop before a box on the line; shadow logs only; off unchanged; '
          'box beside the line ignored; box removed -> pulls away at <= a_accel_mps2)')


def self_test():
    wheelbase = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    self_test_14dec(wheelbase)
    self_test_16dec_mpc(wheelbase)
    self_test_20dec_mpc(wheelbase)
    self_test_21dec_box(wheelbase)
    self_test_23dec_gain(wheelbase)
    self_test_26dec_play(wheelbase)
    self_test_23dec_fuzzy(wheelbase)
    self_test_24dec_ann(wheelbase)
    # parameters
    try:
        validate(dict(speed_mps=3.01))
        raise AssertionError('speed above the ceiling accepted')
    except ValueError:
        pass
    try:
        validate(dict(speed_profile=True, v_max_mps=3.01))
        raise AssertionError('v_max_mps above the ceiling accepted')
    except ValueError:
        pass
    assert validate(dict(speed_profile=True, v_max_mps=2.0)).v_max_mps == 2.0 and SPEED_CEILING == 3.0   # 17 Dec
    assert validate(dict(speed_profile=True, v_max_mps=3.0)).v_max_mps == 3.0 and validate(dict(speed_mps=2.5)).speed_mps == 2.5
    try:
        validate(dict(lookahead_min_m=2.0, lookahead_max_m=1.0))
        raise AssertionError('min > max lookahead accepted')
    except ValueError:
        pass
    # pose composition: C * O(t) recovers the AMCL pose; later odometry moves it rigidly
    P, O = (1.0, 2.0, 0.5), (0.3, -0.2, -0.4)
    C = correction(P, O)
    q = compose(C, O)
    assert max(abs(q[0] - P[0]), abs(q[1] - P[1]), abs(wrap(q[2] - P[2]))) < 1e-12
    O2 = compose(O, (0.5, 0.0, 0.1))
    q2 = compose(C, O2)
    exp = compose(P, (0.5, 0.0, 0.1))
    assert max(abs(q2[0] - exp[0]), abs(q2[1] - exp[1]), abs(wrap(q2[2] - exp[2]))) < 1e-12
    # speed profile: straight-ish loop with a tight bend -> slow in the bend, brake pass ahead of it
    a = np.arange(0, 2 * math.pi, 0.05 / 1.5)
    circ = make_path(1.5 * np.sin(a), 1.5 - 1.5 * np.cos(a), kappa=np.full(a.size, 1 / 1.5))
    v, inf = speed_profile(circ, 1.5, 1.5, 0.5, 1.0)
    assert abs(v.max() - math.sqrt(1.5 * 1.5)) < 1e-6 and abs(v.min() - v.max()) < 1e-6, inf
    kap = np.zeros(400)
    kap[200:230] = 1.0
    xs = np.arange(400) * 0.05
    line = make_path(xs, np.zeros(400), kappa=kap, closed=False)
    v, _ = speed_profile(line, 1.5, 1.0, 0.5, 1.0)
    assert abs(v[210] - 1.0) < 1e-6 and v[100] > 1.49 and abs(v[195] - math.sqrt(1.0 + 2 * 1.0 * 0.25)) < 1e-6
    assert all(v[i] ** 2 - v[i + 1] ** 2 <= 2 * 1.0 * 0.05 + 1e-9 for i in range(399))     # braking limit
    # tracking: straight, circle; pass bounds on both at 0.3..1.0 m/s
    paths = test_paths()
    for name, P_ in paths.items():
        for vv in (0.3, 0.7, 1.0):
            o, _ = simulate(P_, dict(speed_mps=vv), wheelbase, laps=1.0)
            m = metrics(o, dict(DEFAULTS, speed_mps=vv))
            assert m['xte_rms'] <= 0.08 and m['xte_max'] <= 0.2 and m['clamp_s'] <= 0.5, (name, vv, m)
    # robustness: 0.3 m / 15 deg start offset converges; a 0.5 s pose dropout stops publishing within 0.2 s + 1 tick
    o, _ = simulate(paths['circle_R1.5'], dict(speed_mps=0.5), wheelbase, laps=1.0, start=(0.0, 0.3, 15.0))
    assert o['pub'][0] and np.abs(o['xte_true'][o['s'] > 2.0]).max() < 0.08
    o, _ = simulate(paths['circle_R1.5'], dict(speed_mps=0.7), wheelbase, laps=1.0, T=10.0, dropout=(5.0, 5.5))
    w = (o['t'] > 5.0) & (o['t'] <= 5.5)
    off = o['t'][w & ~o['pub']]
    assert off.size and off[0] - 5.0 <= 0.25 + 1e-6 and (~o['pub'][(o['t'] > 5.3) & (o['t'] <= 5.5)]).all()
    assert o['pub'][o['t'] > 5.6].all()
    # stop checks: each reason, logged once per event
    tr = Tracker(paths['circle_R1.5'], {}, wheelbase)
    r = tr.step((0.0, 0.5, 0.0), 0.5, 0.0)
    assert r['reason'] == 'XTE_TOO_LARGE' and not r['publish']
    tr = Tracker(paths['circle_R1.5'], {}, wheelbase)
    assert tr.step((0.0, 0.0, math.radians(40)), 0.5, 0.0)['reason'] == 'HEADING_ERROR_TOO_LARGE'
    assert tr.step((0.0, 0.0, 0.0), 0.5, 0.0, pose_age=0.25)['reason'] == 'POSE_STALE'
    assert tr.step((0.0, 0.0, 0.0), 0.5, 0.0, std_xy=0.3, std_yaw_deg=1.0)['reason'] == 'AMCL_COVARIANCE_TOO_LARGE'
    legacy = Tracker(paths['circle_R1.5'], dict(amcl_age_from_motion_start=False), wheelbase)   # the 6 Dec rule
    assert legacy.step((0.0, 0.0, 0.0), 0.5, 0.0, std_xy=0.05, std_yaw_deg=1.0, amcl_age=1.5)['reason'] == 'AMCL_STALE'
    assert tr.step((0.0, 0.0, 0.0), 0.0, 0.0, std_xy=0.05, std_yaw_deg=1.0, amcl_age=30.0)['publish']   # standing
    # 10 Dec: AMCL age counted from the motion start. Car stood 30 s with one AMCL pose (stamp -30 s), then moves
    # at t = 0: published for the first max_amcl_age_s of motion, AMCL_STALE after it unless an update arrives.
    amcl_t = -30.0

    def run(tr_, seq):
        """seq of (t, v, new amcl stamp or None) -> reasons"""
        nonlocal amcl_t
        out = []
        for t, v, upd in seq:
            if upd is not None:
                amcl_t = upd
            out.append(tr_.step((0.0, 0.0, 0.0), v, t, std_xy=0.05, std_yaw_deg=1.0, amcl_age=t - amcl_t)['reason'])
        return out
    tr = Tracker(paths['circle_R1.5'], {}, wheelbase)
    amcl_t = -30.0
    r = run(tr, [(-1.0, 0.0, None), (0.0, 0.3, None), (0.5, 0.3, None), (0.95, 0.3, None), (1.05, 0.3, None)])
    assert r == [None, None, None, None, 'AMCL_STALE'], r            # no update within 1.0 s of the start -> stop
    tr = Tracker(paths['circle_R1.5'], {}, wheelbase)
    amcl_t = -30.0
    r = run(tr, [(0.0, 0.3, None), (0.3, 0.3, 0.25), (1.2, 0.3, None), (1.3, 0.3, None), (2.0, 0.3, 1.9),
                 (2.85, 0.3, None), (2.95, 0.3, None)])
    assert r == [None, None, None, 'AMCL_STALE', None, None, 'AMCL_STALE'], r   # while moving: 1.0 s from each update
    legacy = Tracker(paths['circle_R1.5'], dict(amcl_age_from_motion_start=False), wheelbase)
    amcl_t = -30.0
    assert run(legacy, [(0.0, 0.3, None)]) == ['AMCL_STALE']           # the 6 Dec start failure, reproduced
    # a speed dip shorter than STAND_RESET_S does not restart the clock; a real stand does
    tr = Tracker(paths['circle_R1.5'], {}, wheelbase)
    amcl_t = -30.0
    r = run(tr, [(0.0, 0.3, None), (0.6, 0.0, None), (0.8, 0.3, None), (1.05, 0.3, None)])
    assert r == [None, None, None, 'AMCL_STALE'], r
    tr = Tracker(paths['circle_R1.5'], {}, wheelbase)
    amcl_t = -30.0
    r = run(tr, [(0.0, 0.3, None), (0.6, 0.0, None), (1.2, 0.0, None), (1.3, 0.3, None), (2.2, 0.3, None),
                 (2.35, 0.3, None)])
    assert r == [None, None, None, None, None, 'AMCL_STALE'], r
    # replay helper: forced standing poses are dropped, motion-triggered ones kept
    am_ = np.array([[0.0, 0, 0, 0, 0, 0, 0], [0.5, 0, 0, 0, 0, 0, 0], [1.0, 0, 0, 0, 0, 0, 0], [2.0, 0, 0, 0, 0, 0, 0]])
    keep = motion_triggered(am_, lambda t: (0.0 if t < 1.5 else 0.03, 0.0, 0.0))
    assert list(keep[:, 0]) == [0.0, 2.0], keep
    r = tr.step((0.0, 0.0, 0.0), 0.5, 0.0, mux_mode='ARMED')
    assert r['publish'] and r['speed'] == 0.0                     # not AUTO_ACTIVE: zero speed, still published
    logs = []
    for reason in ('POSE_STALE', 'POSE_STALE', None, 'XTE_TOO_LARGE', 'XTE_TOO_LARGE'):
        tr.log_events(reason, logs.append)
    assert logs == ['STOP PUBLISHING: POSE_STALE', 'cleared: POSE_STALE', 'STOP PUBLISHING: XTE_TOO_LARGE'], logs
    # steering clamp: per side
    tr = Tracker(paths['circle_R1.5'], {}, wheelbase)
    r = tr.step((0.0, -0.3, -0.5), 0.0, 0.0)
    assert abs(r['steer'] - 0.349) < 1e-12, r['steer']
    # 11 Dec: steer_delay_s (default 0 = the old output); oval R 1.0 m (the 10 Dec line's tightest ~1.0 m) at 1.0 m/s
    for bad in (-0.1, 0.7, float('nan')):
        try:
            validate(dict(steer_delay_s=bad))
            raise AssertionError('steer_delay_s %r accepted' % bad)
        except ValueError:
            pass
    assert validate({}).steer_delay_s == 0.0
    assert np.allclose(project_pose((1.0, 2.0, 0.3), 1.0, 0.2, 0.0, wheelbase), (1.0, 2.0, 0.3), atol=1e-12)
    q = project_pose((0.0, 0.0, 0.0), 1.0, 0.0, 0.25, wheelbase)
    assert abs(q[0] - 0.25) < 1e-12 and abs(q[1]) < 1e-12 and q[2] == 0.0, q
    Rt = wheelbase / math.tan(0.3)
    q = project_pose((0.0, 0.0, 0.0), 1.0, 0.3, Rt * math.pi / 2, wheelbase)
    assert abs(q[0] - Rt) < 1e-9 and abs(q[1] - Rt) < 1e-9 and abs(q[2] - math.pi / 2) < 1e-9, (q, Rt)
    ta, tb = Tracker(paths['circle_R1.5'], {}, wheelbase), Tracker(paths['circle_R1.5'], dict(steer_delay_s=0.0),
                                                                     wheelbase)
    tc = Tracker(paths['circle_R1.5'], dict(steer_delay_s=0.25), wheelbase)
    for i, pose in enumerate(((0.0, 0.05, 0.02), (0.1, 0.06, 0.08), (0.2, 0.06, 0.15))):
        ra, rb, rc = ta.step(pose, 0.7, 0.05 * i), tb.step(pose, 0.7, 0.05 * i), tc.step(pose, 0.7, 0.05 * i)
        assert ra['steer'] == rb['steer'] and ra.get('projected') is None and rc.get('projected') is not None
        assert rc['xte'] == ra['xte'], (ra, rc)                    # XTE / heading checks stay on the measured pose
    ov = oval_path(3.0, 1.0)
    dl = {}
    for plant, comp in ((0.15, 0.0), (0.35, 0.0), (0.35, 0.25)):
        o, _ = simulate(ov, dict(speed_mps=1.0, steer_delay_s=comp), wheelbase, laps=2.0, steer_delay_s=plant)
        dl[(plant, comp)] = metrics(o, dict(DEFAULTS, speed_mps=1.0))
    m = dl[(0.15, 0.0)]
    assert m['xte_rms'] <= 0.08 and m['xte_max'] <= 0.2 and m['clamp_s'] <= 0.5, m
    m = dl[(0.35, 0.0)]
    assert m['xte_max'] > 0.2 or m['clamp_s'] > 0.5, ('0.35 s late without compensation should fail the bounds', m)
    m = dl[(0.35, 0.25)]
    assert m['xte_rms'] <= 0.05 and m['xte_max'] <= 0.12 and m['clamp_s'] == 0.0, m
    # 11 Dec: XTE without the standing start (replay / judge): from v >= 0.9 x target on
    tt = np.arange(0.0, 10.0, 0.05)
    vv_ = np.minimum(1.0, 0.5 * np.maximum(0.0, tt - 1.0))           # stands 1 s, 0.5 m/s^2 to 1.0 at t = 3 s
    xe = np.where(tt < 2.8, 0.25, 0.03 * np.sin(tt))                 # 0.25 m off the line at the start
    xs = xte_split(tt, vv_, xe, 1.0)
    assert abs(xs['from_s'] - 2.8) < 0.051 and xs['xte_max'] <= 0.03 + 1e-9, xs
    assert np.abs(xe).max() == 0.25                                  # the full-run number keeps the start
    assert xte_split(tt, 0.5 * vv_, xe, 1.0) is None and xte_split(tt, vv_, xe, 0.0) is None
    # 6 Dec: supervisor fields (auto_supervisor --driver pure_pursuit)
    assert supervisor_fields(validate({})) == dict(mode='pure_pursuit', speed_param=0.3, limits=[0.349, -0.315])
    assert supervisor_fields(validate(dict(speed_profile=True, v_max_mps=1.5)))['speed_param'] == 1.5
    # 17 Dec P3 (23 Dec: 3.5 m, 71 points): the plan from the closest point forward every 0.05 m in base_link; wraps
    ov = oval_path(2.0, 1.0)
    k0 = 10
    pose0 = (float(ov['x'][k0]), float(ov['y'][k0]) + 0.1, float(ov['yaw'][k0]) + 0.05)
    px_, py_ = plan_points(ov, k0, pose0)
    assert len(px_) == 71 and abs(px_[0] - (math.cos(pose0[2]) * 0.0 + math.sin(pose0[2]) * -0.1)) < 1e-9
    arc = np.sum(np.hypot(np.diff(px_), np.diff(py_)))
    assert abs(arc - 3.5) < 0.02, arc                                      # chords of a 3.5 m arc
    pw, _ = plan_points(ov, ov['n'] - 3, pose0)                            # wraps past the end of the CSV
    assert len(pw) == 71 and np.all(np.isfinite(pw))
    print('PASS: pure_pursuit_driver 17 Dec P3: /pure_pursuit/plan = 71 points, closest point forward 3.5 m every '
          '0.05 m (chord sum %.3f m), base_link of the pose, wraps at the CSV end.' % arc)
    print('PASS: pure_pursuit_driver: parameters checked; AMCL x odometry composition exact; speed profile '
          '(sqrt(a_lat/|k|), accel + brake passes); straight and R 1.5 m circle at 0.3/0.7/1.0 m/s XTE RMS <= 0.08, '
          'max <= 0.20 m, clamp <= 0.5 s (0.1 s steering delay); 0.3 m / 15 deg start converges; 0.5 s pose dropout '
          'stops publishing within 0.25 s and resumes; each stop reason (pose stale, XTE, heading, AMCL covariance, '
          'AMCL stale while moving) logged once per event; AMCL age counted from the motion start (stand 30 s, move: '
          'published 1.0 s, then AMCL_STALE unless updated; 1.0 s from every update while moving; dips < 0.5 s do not '
          'restart it; the 6 Dec rule reproduces the start failure); zero speed unless AUTO_ACTIVE; clamp left 0.349 '
          '/ right 0.315 rad; steer_delay_s (default 0 = identical steering; projection exact on a line and an arc; '
          'oval R 1.0 m at 1.0 m/s: steering 0.15 s late XTE RMS %.3f / max %.3f m; 0.35 s late without compensation '
          'max %.3f m, clamp %.2f s; with steer_delay_s 0.25 RMS %.3f / max %.3f m, clamp %.2f s); replay XTE without '
          'the standing start (from v >= 0.9 x target; never reached -> none). No ROS.' % (
              dl[(0.15, 0.0)]['xte_rms'], dl[(0.15, 0.0)]['xte_max'], dl[(0.35, 0.0)]['xte_max'],
              dl[(0.35, 0.0)]['clamp_s'], dl[(0.35, 0.25)]['xte_rms'], dl[(0.35, 0.25)]['xte_max'],
              dl[(0.35, 0.25)]['clamp_s']))


# ---------------------------------------------------------------- ROS node

def main_node():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry, Path as PathMsg
    from sensor_msgs.msg import Imu, LaserScan
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from std_msgs.msg import Float32, String
    from tf2_ros import Buffer, TransformException, TransformListener

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def stamp_s(st):
        return st.sec + 1e-9 * st.nanosec

    class PurePursuit(Node):
        def __init__(self):
            super().__init__('pure_pursuit_driver')
            vals = {}
            for k, v in DEFAULTS.items():
                # 23 Dec: ROS reads -p fuzzy_speed:=on / off as a YAML bool; validate() turns it into 'on' / 'off'
                if isinstance(v, float) or k == 'fuzzy_speed':
                    self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=True))
                else:
                    self.declare_parameter(k, v)
                vals[k] = self.get_parameter(k).value
                if isinstance(v, float) and isinstance(vals[k], int) and not isinstance(vals[k], bool):
                    vals[k] = float(vals[k])
            if not vals['path_csv']:
                raise SystemExit('pure_pursuit_driver: -p path_csv:=<race_path.py CSV> is required')
            if vals['controller'] == 'ann':          # 24 Dec: never on the car: tested in simulation only
                raise SystemExit('pure_pursuit_driver: controller:=ann is for simulation only (sim_ann_fuzzy.py)')
            self.tr = Tracker(load_path(vals['path_csv']), vals)
            p = self.tr.p
            self.tfb = Buffer(cache_time=Duration(seconds=10.0))
            # 21 Dec: with box_speed the TF listener gets its own thread (the scan work must not delay the TF
            # callbacks: behaviour driver S1, 21 Dec); box_speed off = exactly as before
            self.tfl = TransformListener(self.tfb, self, spin_thread=p.box_speed != 'off')
            self.scan = None
            if p.box_speed != 'off':
                self.create_subscription(LaserScan, p.scan_topic, self.on_scan, 10)   # as behavior_driver.py
            self.C, self.amcl_stamp, self.std = None, None, (None, None)
            self.amcl_pending = None
            self.v, self.v_at, self.mux, self.mux_at = None, None, None, None
            self.source = None
            self.pub = self.create_publisher(AckermannDriveStamped, '/exploration/drive', 10)
            self.st_pub = self.create_publisher(String, '/pure_pursuit/status', 10)
            self.la_pub = self.create_publisher(PointStamped, '/pure_pursuit/lookahead', 10)
            self.xte_pub = self.create_publisher(Float32, '/pure_pursuit/xte', 10)
            self.ld_pub = self.create_publisher(Float32, '/pure_pursuit/lookahead_m', 10)
            self.vt_pub = self.create_publisher(Float32, '/pure_pursuit/target_speed', 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.path_pub = self.create_publisher(PathMsg, '/pure_pursuit/path', latched)
            self.plan_pub = self.create_publisher(PathMsg, '/pure_pursuit/plan', 10)     # 17 Dec P3
            self.pose_stamp = None
            # 10 Dec: TRANSIENT_LOCAL + reliable, depth 1 = what amcl offers on its pose topic (6 Dec bag metadata):
            # PP started after AMCL still gets AMCL's latched pose (6 Dec 155059 sat in NO_POSE for the whole run)
            amcl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                  reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(PoseWithCovarianceStamped, p.amcl_pose_topic, self.on_amcl, amcl_qos)
            self.create_subscription(Odometry, p.speed_topic, self.on_speed, 20)
            self.wz, self.wz_at = None, None
            self.wz_sum, self.wz_n = 0.0, 0     # 20 Dec: gyro samples since the last tick (mean = anti-alias)
            if p.controller != 'pp' and p.yaw_rate_topic != p.speed_topic:   # 16 Dec: gyro yaw rate for the MPC
                self.create_subscription(Imu, p.yaw_rate_topic, self.on_imu, 50)
            self.create_subscription(String, '/control/status', self.on_status, 10)
            self.create_timer(1.0 / p.publish_hz, self.tick)
            pm = PathMsg()
            pm.header.frame_id = p.map_frame
            P = self.tr.path
            for i in range(P['n']):
                ps = PoseStamped()
                ps.header.frame_id = p.map_frame
                ps.pose.position.x, ps.pose.position.y = float(P['x'][i]), float(P['y'][i])
                ps.pose.orientation.z, ps.pose.orientation.w = math.sin(P['yaw'][i] / 2), math.cos(P['yaw'][i] / 2)
                pm.poses.append(ps)
            self.path_pub.publish(pm)
            prof = ('profile ON: v_max %.2f, a_lat %.2f, accel %.2f, brake %.2f m/s^2 (lap %.1f s)' % (
                p.v_max_mps, p.a_lat_mps2, p.a_accel_mps2, p.a_brake_mps2, self.tr.profile_info['lap_time_s'])
                if p.speed_profile else 'constant %.2f m/s' % p.speed_mps)
            self.get_logger().warn(
                'pure_pursuit_driver -> /exploration/drive at %.0f Hz, path %s (%d points, %.2f m), %s, AUTO_ACTIVE '
                'only; steering left %.3f / right %.3f rad; Ld clamp(%.2f + %.2f v, %.2f, %.2f); stops publishing on '
                'pose > %.2f s, XTE > %.2f m, heading > %.0f deg, AMCL std > %.2f m / %.0f deg. Pose: TF %s -> %s if '
                'present, else %s composed with TF %s -> %s. Not a safety system: the mux gates, the PS4 hold and the '
                'physical cutoff stay in charge.%s' % (
                    p.publish_hz, p.path_csv, P['n'], P['length'], prof, p.max_steer_left_rad, p.max_steer_right_rad,
                    p.lookahead_base_m, p.lookahead_gain_s, p.lookahead_min_m, p.lookahead_max_m, p.max_pose_age_s,
                    p.max_xte_m, p.max_heading_err_deg, p.max_xy_std_m, p.max_yaw_std_deg, p.map_frame, p.base_frame,
                    p.amcl_pose_topic, p.odom_frame, p.base_frame,
                    '' if p.controller == 'pp' else
                    ' STEERING = %s (16 Dec, %s): delay %.2f s, servo lag %.2f s, horizon %.1f s, offset estimate '
                    'from %s (max %.3f rad), steering gain left %.3f / right %.3f; status: steer_pp, steer_mpc, mpc_offset_rad.' % (
                        'MPC' if p.controller == 'mpc' else 'PP, MPC IN SHADOW (computed, not sent)',
                        MPC_CORE_SOURCE, p.mpc_delay_s, p.mpc_tau_s, p.mpc_horizon_s, p.yaw_rate_topic,
                        p.mpc_offset_max_rad, p.mpc_steer_gain, p.mpc_steer_gain_right or p.mpc_steer_gain)
                    + (' Steering play %.3f rad compensated.' % p.mpc_play_rad if p.mpc_play_rad > 0 else '')))

        def on_scan(self, msg):                     # 21 Dec: newest scan only; the work is done in tick()
            self.scan = msg

        def on_amcl(self, msg):
            self.amcl_pending = msg
            self.apply_amcl()

        def apply_amcl(self):
            """use the newest AMCL pose; if no odometry TF exists yet (PP just started and the latched pose came
            first) keep it and retry next tick, else AMCL's one-shot start pose would be lost until the car moves"""
            msg = self.amcl_pending
            if msg is None:
                return
            p = self.tr.p
            q = msg.pose.pose
            try:
                tf = self.tfb.lookup_transform(p.odom_frame, p.base_frame, Time.from_msg(msg.header.stamp))
            except TransformException:
                try:
                    tf = self.tfb.lookup_transform(p.odom_frame, p.base_frame, Time())
                except TransformException:
                    return
            self.amcl_pending = None
            o = (tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation))
            self.C = correction((q.position.x, q.position.y, yaw_of(q.orientation)), o)
            self.amcl_stamp = stamp_s(msg.header.stamp)
            c = msg.pose.covariance
            self.std = (math.sqrt(max(c[0], c[7], 0.0)), math.degrees(math.sqrt(max(c[35], 0.0))))

        def on_speed(self, msg):
            self.v, self.v_at = msg.twist.twist.linear.x, time.monotonic()
            if self.tr.p.controller != 'pp' and self.tr.p.yaw_rate_topic == self.tr.p.speed_topic:
                self.wz, self.wz_at = msg.twist.twist.angular.z, self.v_at

        def on_imu(self, msg):
            self.wz, self.wz_at = msg.angular_velocity.z, time.monotonic()
            self.wz_sum += msg.angular_velocity.z
            self.wz_n += 1

        def on_status(self, msg):
            try:
                self.mux = json.loads(msg.data)
            except ValueError:
                return
            self.mux_at = time.monotonic()

        def pose(self, now_s):
            """-> (pose, age s, source, amcl age s or None)"""
            p = self.tr.p
            try:
                tf = self.tfb.lookup_transform(p.map_frame, p.base_frame, Time())
                age = now_s - stamp_s(tf.header.stamp)
                if age <= p.max_pose_age_s:
                    self.pose_stamp = tf.header.stamp
                    return ((tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)),
                            age, 'tf', None)
            except TransformException:
                pass
            if self.C is None:
                return None, None, 'none', None
            try:
                tf = self.tfb.lookup_transform(p.odom_frame, p.base_frame, Time())
            except TransformException:
                return None, None, 'none', None
            o = (tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation))
            self.pose_stamp = tf.header.stamp
            return compose(self.C, o), now_s - stamp_s(tf.header.stamp), 'amcl+odom', now_s - self.amcl_stamp

        def tick(self):
            p = self.tr.p
            self.apply_amcl()
            mono = time.monotonic()
            now_s = self.get_clock().now().nanoseconds * 1e-9
            mux_mode = (self.mux or {}).get('mode')
            fresh = self.mux_at is not None and mono - self.mux_at < p.status_ttl_s
            v = self.v if self.v_at is not None and mono - self.v_at < p.speed_ttl_s else 0.0
            pose, age, src, amcl_age = self.pose(now_s)
            std_xy, std_yaw = self.std if src == 'amcl+odom' else (None, None)
            wz = self.wz if self.wz_at is not None and mono - self.wz_at < p.yaw_rate_ttl_s else None
            # 20 Dec: the MEAN of the gyro samples since the last tick (100 Hz IMU, 20 Hz tick), not the newest
            # sample alone: 20 Dec bags, 2-10 Hz gyro vibration aliased into the MPC's steering
            if wz is not None and self.wz_n > 0:
                wz = self.wz_sum / self.wz_n
            self.wz_sum, self.wz_n = 0.0, 0
            if self.tr.box is not None and self.scan is not None:     # 21 Dec: one scan per tick at most
                sc, self.scan = self.scan, None
                self.tr.box.update(sc.ranges, sc.angle_min, sc.angle_increment, sc.range_min, sc.range_max, pose, mono)
            r = self.tr.step(pose, v, mono, pose_age=age, std_xy=std_xy, std_yaw_deg=std_yaw, amcl_age=amcl_age,
                             mux_mode=mux_mode, mux_fresh=fresh, yaw_rate=wz)
            self.tr.log_events(r['reason'], self.get_logger().warn)
            if src != self.source:
                self.get_logger().warn('pose source: %s' % src)
                self.source = src
            if r['publish']:
                out = AckermannDriveStamped()
                out.header.stamp = self.get_clock().now().to_msg()
                out.header.frame_id = 'base_link'
                out.drive.speed = float(r['speed'])
                out.drive.steering_angle = float(r['steer'])
                self.pub.publish(out)
            if 'target' in r:
                pt = PointStamped()
                pt.header.stamp = self.get_clock().now().to_msg()
                pt.header.frame_id = p.map_frame
                pt.point.x, pt.point.y = float(r['target'][0]), float(r['target'][1])
                self.la_pub.publish(pt)
                self.xte_pub.publish(Float32(data=float(r['xte'])))
                self.ld_pub.publish(Float32(data=float(r['Ld'])))
                self.vt_pub.publish(Float32(data=float(r['v_target'])))
                # 17 Dec P3: the plan from the closest point (measured pose), base_link, stamped with the pose time
                px, py = plan_points(self.tr.path, r['idx'], pose)
                pl = PathMsg()
                pl.header.stamp = self.pose_stamp
                pl.header.frame_id = p.base_frame
                for qx, qy in zip(px, py):
                    ps = PoseStamped()
                    ps.header = pl.header
                    ps.pose.position.x, ps.pose.position.y = float(qx), float(qy)
                    ps.pose.orientation.w = 1.0
                    pl.poses.append(ps)
                self.plan_pub.publish(pl)
            st = {k: (round(v_, 4) if isinstance(v_, float) else v_) for k, v_ in r.items() if k != 'target'}
            st.update(source=src, pose_age_s=None if age is None else round(age, 3),
                      amcl_age_s=None if amcl_age is None else round(amcl_age, 2),
                      amcl_age_from_motion_start=p.amcl_age_from_motion_start, mux_mode=mux_mode, mux_fresh=fresh,
                      v_meas=round(v, 3), std_xy=std_xy, std_yaw_deg=std_yaw, **supervisor_fields(p), impl='python')
            self.st_pub.publish(String(data=json.dumps(st, default=str)))

    rclpy.init()
    node = PurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def node_args_problem(args):
    """-> None (start the node), 'help', or the refusal text (as reactive_driver.py)"""
    pre = args[:args.index('--ros-args')] if '--ros-args' in args else list(args)
    if '-h' in pre or '--help' in pre:
        return 'help'
    if pre:
        return ('pure_pursuit_driver.py: unknown argument(s) %s; node not started. Use --self-test, --sim <csv>, '
                '--replay <run> --amcl <bag> --path <csv> or --ros-args -p path_csv:=<csv> ...' % ' '.join(pre))
    return None


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    if '--sim' in sys.argv:
        ap = argparse.ArgumentParser()
        ap.add_argument('--sim', required=True, metavar='PATH_CSV')
        ap.add_argument('--out', default=None)
        a = ap.parse_args()
        out = a.out or str(Path(a.sim).parent / 'pp_sim')
        rows, rob = sim_report(a.sim, out)
        for r in rows:
            print(json.dumps(r))
        for r in rob:
            print(json.dumps(r))
        print('-> %s/pp_sim.json, pp_sim.png' % out)
        return 0
    if '--replay' in sys.argv:
        ap = argparse.ArgumentParser()
        ap.add_argument('--replay', required=True)
        ap.add_argument('--amcl', required=True, help='bag with /amcl_shadow/pose (amcl_shadow.launch.py record)')
        ap.add_argument('--path', required=True)
        ap.add_argument('--out', required=True)
        ap.add_argument('--no-refresh', action='store_true',
                        help='drop the AMCL poses forced while standing (as without the 6 Dec refresh loop)')
        ap.add_argument('--param', action='append', default=[], metavar='K=V',
                        help='tracker parameter override, e.g. amcl_age_from_motion_start=false')
        a = ap.parse_args()
        pp = {}
        for kv in a.param:
            k, v = kv.split('=', 1)
            if k not in DEFAULTS:
                raise SystemExit('--param %s: unknown parameter' % k)
            d = DEFAULTS[k]
            pp[k] = (v.lower() in ('1', 'true', 'yes')) if isinstance(d, bool) else type(d)(v)
        print(json.dumps(replay(a.replay, a.amcl, a.path, a.out, params=pp, no_refresh=a.no_refresh), indent=1))
        return 0
    bad = node_args_problem(sys.argv[1:])
    if bad == 'help':
        print(__doc__)
        print('parameters (-p k:=v) and defaults:\n' + '\n'.join('  %s = %r' % kv for kv in DEFAULTS.items()))
        return 0
    if bad:
        raise SystemExit(bad)
    main_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
