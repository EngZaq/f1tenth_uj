#!/usr/bin/env python3
"""Behaviour driver (Ahmad, 9 Dec; F16c / N3c of f1tenth_uj_sim behavior/ahmad): ONE driver for physical_drive_mux
AUTO that follows the team's race_path.py path, goes around a box when the lane allows it, stops when it does not,
and falls back to Follow-the-Gap when the AMCL pose cannot be trusted. Publishes /exploration/drive only (never
/drive, /commands/*, TF or the map), exactly like reactive_driver.py and pure_pursuit_driver.py. The mux stays in
charge (caps, swept-path guard, hold); the supervisor starts it with --driver behavior.

Per tick (publish_hz, default 20 Hz), all in vendored, byte-identical copies of Ahmad's sim code
(tools/real_car_tests/behavior/, BEHAVIOR_SOURCES below; edit them in f1tenth_uj_sim first):
  1. pose: as pure_pursuit_driver (TF map -> base_link if fresh, else the AMCL pose composed with odometry); the pose
     at the scan stamp (odometry TF at the scan stamp) places the boxes;
  2. boxes: obstacle detector (car rules: silent neighbours = cannot tell) -> map frame -> map filter (map_yaml) ->
     confirmed in 2 scans -> kept 2 s -> Frenet (s, d) on the path;
  3. local plan: sideways shifts of the path that the car can steer, limited to the room to the walls (map) or the
     lane (lane_width_m), clear of the boxes by 0.10 m; none free = BLOCKED;
  4. follow: pure_pursuit_driver.Tracker (this repo) on the chosen local path; then reactive_driver.select (the
     mux's own swept_path_guard) keeps, shifts or refuses (DEAD_END) the steering;
  5. FTG: reactive_driver.Driver(mode ftg) runs every tick on the same scan (ftg_* parameters as reactive_driver);
  6. behaviour FSM: FOLLOW / AVOID / RETURN = the planner's command; FALLBACK = FTG's (pose not ok >= 0.3 s; back
     after 1 s of good pose and a free plan within 0.30 m of the line); STOP = speed 0 (blocked by a box, no scan).
     blocked_action: stop (default: wait; on the car the mux latches STOP when the box is inside its 0.8 m check, so
     the operator re-arms) or ftg (hand over to FTG after 3 s blocked).
     obstacle_action (15 Dec): planner (default) or ftg (FTG drives while a box is on the path; decision 012 says
     planner: in the sim FTG passed a box at 0.02-0.04 m, the planner at 0.16 m).
  7. moving objects (16 Dec, -p moving:=true, default OFF): the boxes of each scan go to a constant-velocity Kalman
     tracker (tracker_core); each track is classed STATIC / SAME / ONCOMING / CROSSING in the path frame and
     predicted 1.5 s ahead (motion_core). An object going the same way in the car's corridor ahead -> TRAIL (speed
     limited to keep moving_gap_min_m + moving_time_gap_s x its speed); a crossing / oncoming one whose prediction
     enters the corridor -> YIELD (speed 0 until 0.5 s after the conflict is gone). Moving tracks are not boxes for
     the planner (it would swerve around a moving box as if it stood still). Only the planner's speed is limited;
     FTG and the mux are unchanged.
  pose ok = pose <= max_pose_age_s old, AMCL xy std <= max_xy_std_m, yaw std <= max_yaw_std_deg, AMCL update <=
  max_amcl_age_s old while moving (pure_pursuit_driver's limits).
Speed: 0 unless /control/status says AUTO_ACTIVE (fresh); ramps at accel_mps2; v_avoid_mps while off the line.
Status: /behavior_driver/status (JSON): state, source, planner state, offset, pose reason, moving action, + supervisor
fields.

  python3 behavior_driver.py --ros-args -p path_csv:=<race_path.py CSV> [-p speed_mps:=0.3 ...]   node
  python3 behavior_driver.py --self-test
  python3 behavior_driver.py --replay <run folder> <out dir> -p path_csv:=... [-p map_yaml:=... -p moving:=true]
"""
import hashlib
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

# 25 Dec: numpy with one thread, as pure_pursuit_driver (20 Dec). It must be set before numpy is imported: here numpy came
# first, so the limit never reached the planner. An explicit value in the environment wins.
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
VENDOR = HERE / 'behavior'
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(VENDOR))
import pure_pursuit_driver as ppd  # noqa: E402
import reactive_driver as rd  # noqa: E402
from behavior_driver_core import BehaviorDriver, BehaviorDriverParams, PoseLimits  # noqa: E402  (vendored)
from behavior_driver_core import pose_ok as pose_ok_fn  # noqa: E402  (vendored)
from frenet_core import _build, xy_to_sd  # noqa: E402  (vendored)
from swerve_core import WallDist  # noqa: E402  (vendored)
from planner_driver_core import PlanDriver, PlanDriverParams  # noqa: E402  (vendored)
from map_core import lane_room, load_map  # noqa: E402  (vendored)
from guard_lite import guard_lite  # noqa: E402
import physical_path_guard as _g  # noqa: E402  (27 Dec AC: brake-table length for the planner's guard pre-check)
ppg_load_brake_table = _g.load_brake_table
from motion_core import MovingParams  # noqa: E402  (vendored)
from off_map_core import OffMapDetector, OffMapParams  # noqa: E402  (vendored)

# Vendored from EngZaq/f1tenth_uj_sim behavior/ahmad tools/behavior/ (byte-identical; checked by the self-test here
# and by f1tenth_uj_sim tests/behavior/test_car_contract.py). Change them there first, copy, update these lines.
BEHAVIOR_SOURCES = {
    'behavior_core.py': '16954fa5cfb6',
    'behavior_driver_core.py': '895abd362df2',
    'follow_core.py': '4af4ea0af463',
    'frenet_core.py': '2f279695f792',
    'map_core.py': 'efef98223fef',
    'local_planner_core.py': 'af0fdb26ef47',
    'off_map_core.py': '156dd07c4e03',
    'obstacle_detector_core.py': '853d8791a331',
    'planner_driver_core.py': '2ba9433f3019',
    'swerve_core.py': '99d0704d4f74',
    'tracker_core.py': 'f5cfb3c1bf92',
    'motion_core.py': '65ea3fb1a80a',
}
SPEED_CEILING = 1.5      # = reactive_driver's ceiling (the FTG fallback refuses more); the mux cap is the real limit
# m, room_check 'path'; 23 Dec: out to 1.2 m (the GA line runs near a wall: the free side is wider than 0.6 m)
FINE_OFFSETS = tuple([-1.2, -1.1, -1.0, -0.9, -0.8, -0.7] + [round(0.05 * k, 2) for k in range(-12, 13)]
                     + [0.7, 0.8, 0.9, 1.0, 1.1, 1.2])
RACE_CEILING = 3.0       # 22 Dec: speed_mps above 1.0 (up to 3.0) only with speed_profile + box speed + fallback stop
FTG_MAX_MPS = 1.0        # 22 Dec: the FTG fallback never above this, whatever the race speed
STEER_CEILING = 0.40     # = mux MAX_STEER_CEILING
# 16 Dec: the FTG fallback takes reactive_driver's ftg_* parameters (same names, same defaults), so the fallback can
# run the 15 Dec car setup (-p ftg_pursuit_max_dist_m:=0.6 -p ftg_wall_push_m:=1.0 ...).
FTG_KEYS = tuple(k for k in rd.DEFAULTS if k.startswith('ftg_') and k != 'ftg_unknown_speed_mps')
MPC_KEYS = ('controller', 'mpc_delay_s', 'mpc_tau_s', 'mpc_horizon_s', 'mpc_offset_max_rad', 'mpc_r_du',
            'mpc_ref_x_m', 'yaw_rate_topic', 'yaw_rate_ttl_s',
            'mpc_steer_gain', 'mpc_steer_gain_right',      # 25 Dec: Zaid's steering gains (1.0 / 0.0 = off, as in the PP driver)
            'mpc_play_rad', 'mpc_cg_front_m')              # 26 Dec: Zaid's steering play compensation (0.0 = off)
DEFAULTS = dict(
    path_csv='', map_frame='amcl_map', odom_frame='odom', base_frame='base_link',
    amcl_pose_topic='/amcl_shadow/pose', speed_topic='/odom_vesc_observe', scan_topic='/scan',
    speed_mps=0.3, v_avoid_mps=0.3, accel_mps2=0.5, lane_width_m=1.1, blocked_action='stop',
    max_steer_left_rad=0.349, max_steer_right_rad=0.315,
    lookahead_base_m=0.3, lookahead_gain_s=0.5, lookahead_min_m=0.6, lookahead_max_m=1.6,
    max_pose_age_s=0.2, max_xte_m=0.4, max_heading_err_deg=35.0, max_xy_std_m=0.20, max_yaw_std_deg=10.0,
    max_amcl_age_s=1.0, publish_hz=20.0, status_ttl_s=0.5, speed_ttl_s=0.3, scan_ttl_s=0.25,
    # 11 Dec (Moatasem's review): map filter + per-side room from the saved map, wall margin, 85 % steering,
    # FTG fallback crawl speed
    map_yaml='', map_tol_m=0.10, wall_margin_m=0.13, steer_fraction=0.85, ftg_unknown_speed_mps=0.0,
    # 16 Dec: who drives for a box (decision 012: planner), moving objects (default OFF)
    obstacle_action='planner', fallback_action='ftg', moving=False, moving_corridor_half_m=0.40, moving_gap_min_m=1.0,
    moving_time_gap_s=1.0, moving_clear_s=0.5,
    # 22 Dec (opt-in; defaults = the old constant speed): race on the speed profile up to speed_mps (<= 3.0), slow
    # down for a box on the line (box_a_brake_mps2 > 0: down to v_avoid_mps box_d_res_m before it), go around it,
    # speed back up at accel_up_mps2. Above 1.0 m/s it needs speed_profile, box_a_brake_mps2 > 0, fallback_action stop.
    speed_profile=False, a_lat_mps2=1.5, a_accel_mps2=0.5, a_brake_mps2=1.0,
    box_a_brake_mps2=0.0, box_d_res_m=1.0, accel_up_mps2=0.0,
    # 22 Dec (opt-in, both need map_yaml): box_detector 'map' = a box is what the scan sees and the map does not
    # (off_map_core; sees a box that stands at a wall), 'shape' = as before. room_check 'path' = wall room checked at
    # the points of each candidate with 0.05 m offset steps, 'window' = as before (smallest room of the next 5 m).
    box_detector='shape', box_wall_tol_m=0.15, room_check='window',
    box_align=False,          # 23 Dec: fit each scan to the map's walls before looking for boxes (box_detector map)
    # 23 Dec evening: scan-to-map fit for a large pose error (R2: walls 0.18-0.28 m off became boxes, BLOCKED 20 %).
    # 'boxes' = place the boxes with it; 'drive' = the planner also uses the corrected pose for the car itself
    pose_fit='off',
    free_line='plan',         # 23 Dec: 'race' = no box near the line: follow the race line itself (S2: AVOID in a hairpin)
    box_on_line='stop',       # 23 Dec: 'around' = a box in the MIDDLE of the line is passed too (swerve_core)
    # 24 Dec: 3 = a remembered box the laser looks straight through in 3 scans in a row is forgotten; 0 = as before
    # (every box is kept 2 s, also a wall that looked like a box for a moment)
    box_clear_scans=0,
    # 27 Dec AC: guard_brake_a > 0 = the planner's guard pre-check looks as far ahead as the mux (brake table at this
    # current, SESSION_GUARD_LENGTH=brake_table; the car uses 15); 0 = guard_lite's fixed 0.80 m as before
    guard_brake_a=0.0,
    # 27 Dec AC: true = when the planner's steering sees only silent beams (no return) in its swept path and nothing
    # measured, keep that steering (the mux lets such a path pass too) instead of searching every other steering first;
    # a measured obstacle is searched around as before. 26 Dec bags: 51-61 % of planner steps, 5.3-6.5 checks per step,
    # 7-11 % of the steering replaced by another angle. false = as before
    guard_keep_unknown=False,
    blocked_extra_m=0.0,      # 23 Dec: 0.05 = no stop-and-go at a gap that is just too small
    # 22 Dec: controller mpc = the team's MPC (pure_pursuit_driver's Tracker, same tuning) steers on the planner's path
    # (the race line shifted by the planned offset), PP stays the default. The gyro yaw rate (yaw_rate_topic) feeds
    # its steering-offset estimate, as in pure_pursuit_driver.
    **{k: ppd.DEFAULTS[k] for k in MPC_KEYS},
    # 25 Dec (opt-in): with controller mpc: 'pp' = the MPC steers only on the free race line, Pure Pursuit steers around a
    # box and back to the line; 'mpc' = as before (the MPC steers everywhere, on the planner's own path: it fails, see
    # anchored_shift); 'anchor' (25 Dec evening) = the MPC steers everywhere, around a box on a shift tied to the race line
    # and the box, not to the car; Pure Pursuit only where that shift would not clear the box. 'pp' / 'anchor' need
    # free_line race.
    mpc_box='mpc',
    # 25 Dec night (opt-in): speed at a box. 'fixed' = v_avoid_mps, as before; 'space' = from the free room beside the car, the
    # bend of the path, the braking distance and the wall check (planner_driver_core.space_cap), up to box_v_max_mps.
    box_speed_mode='fixed', box_v_max_mps=3.0,
    **{k: rd.DEFAULTS[k] for k in FTG_KEYS},
)
TRACKER_KEYS = ('speed_mps', 'accel_mps2', 'max_steer_left_rad', 'max_steer_right_rad', 'lookahead_base_m',
                'lookahead_gain_s', 'lookahead_min_m', 'lookahead_max_m', 'max_pose_age_s', 'max_xte_m',
                'max_heading_err_deg', 'max_xy_std_m', 'max_yaw_std_deg', 'max_amcl_age_s', 'publish_hz',
                'status_ttl_s', 'speed_ttl_s',
                # 22 Dec: MPC steering on the planned path (controller mpc); the MPC options are pure_pursuit_driver's
                'controller', 'mpc_delay_s', 'mpc_tau_s', 'mpc_horizon_s', 'mpc_offset_max_rad', 'mpc_r_du',
                'mpc_ref_x_m', 'mpc_steer_gain', 'mpc_steer_gain_right', 'mpc_play_rad', 'mpc_cg_front_m')


def way_found(r):
    """26 Dec: did the planner find a way in this step (not BLOCKED / DEAD_END / STOP, no fallback)?"""
    return r['state'] in ('FOLLOW', 'AVOID', 'RETURN') and r.get('planner') in ('FOLLOW', 'AVOID') \
        and r.get('used') == 'planner'


def plan_in_base(plan_xy, pose, length=2.0):
    """26 Dec (auto-resume with the planner): the planner's path (map points) from the point nearest the car forward
    `length` m, in the base_link frame of `pose` -> (px, py) or None. Only read by the supervisor while the car stands."""
    if plan_xy is None or pose is None:
        return None
    x, y = np.asarray(plan_xy[0], float), np.asarray(plan_xy[1], float)
    if x.size < 2:
        return None
    k = int(np.argmin(np.hypot(x - pose[0], y - pose[1])))
    x, y = x[k:], y[k:]
    if x.size < 2:
        return None
    n = int(np.searchsorted(np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))]), length)) + 1
    dx, dy = x[:n] - pose[0], y[:n] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy, -s * dx + c * dy


class AmclAge:
    """21 Dec (S1 on the car: POSE_STALE / NO_POSE with a healthy AMCL): the age of the AMCL correction the way
    pure_pursuit_driver counts it (amcl_age_from_motion_start, 10 Dec). AMCL publishes once after the seed and then
    only after motion, so at standstill its stamp grows old although the pose is still right. The age is counted from
    the later of the AMCL stamp and the start of the current motion (|v| > ppd.MOVING_MPS; a motion ends only after
    ppd.STAND_RESET_S at |v| <= MOVING_MPS). While moving an update must still arrive within max_amcl_age_s."""

    def __init__(self):
        self.moving_since, self.stand_since = None, None

    def __call__(self, amcl_stamp, v, now):
        if abs(v or 0.0) > ppd.MOVING_MPS:
            self.stand_since = None
            if self.moving_since is None:
                self.moving_since = now
        else:
            if self.stand_since is None:
                self.stand_since = now
            if now - self.stand_since >= ppd.STAND_RESET_S:
                self.moving_since = None
        if amcl_stamp is None:
            return None
        age = now - amcl_stamp
        return age if self.moving_since is None else min(age, now - self.moving_since)


def sha12(fn):
    return hashlib.sha256(Path(fn).read_bytes()).hexdigest()[:12]


def map_sha12(map_yaml):
    """sha256 (12 hex) of the map image the YAML names (the plan's map check: compare with Moatasem's map_clean.pgm)"""
    if not map_yaml:
        return None
    y = Path(map_yaml).expanduser()
    img = [ln.split(':', 1)[1].strip() for ln in y.read_text().splitlines() if ln.strip().startswith('image:')]
    return sha12(y.with_name(img[0])) if img else None


def sources_problems():
    """-> list of vendored files whose content differs from BEHAVIOR_SOURCES (empty = all identical)."""
    return ['%s: %s != %s' % (n, sha12(VENDOR / n) if (VENDOR / n).exists() else 'MISSING', h)
            for n, h in BEHAVIOR_SOURCES.items() if not (VENDOR / n).exists() or sha12(VENDOR / n) != h]


def validate(p):
    """Parameter dict -> dict; ValueError naming the bad one. Tracker keys are checked by ppd.validate, ftg_* keys by
    rd.validate."""
    q = dict(DEFAULTS)
    q.update(p)
    if q['blocked_action'] not in ('stop', 'ftg'):
        raise ValueError('blocked_action must be stop or ftg, got %r' % (q['blocked_action'],))
    if q['obstacle_action'] not in ('planner', 'ftg'):
        raise ValueError('obstacle_action must be planner or ftg, got %r' % (q['obstacle_action'],))
    if q['fallback_action'] not in ('ftg', 'stop'):
        raise ValueError('fallback_action must be ftg or stop, got %r' % (q['fallback_action'],))
    if not isinstance(q['moving'], bool):
        if str(q['moving']).lower() in ('true', 'false'):         # --replay -p moving:=true arrives as text
            q['moving'] = str(q['moving']).lower() == 'true'
        else:
            raise ValueError('moving must be true or false, got %r' % (q['moving'],))
    if q['controller'] not in ('pp', 'mpc'):                               # 22 Dec
        raise ValueError('controller must be pp or mpc, got %r' % (q['controller'],))
    if q['mpc_box'] not in ('mpc', 'pp', 'anchor'):                                  # 25 Dec
        raise ValueError('mpc_box must be mpc, pp or anchor, got %r' % (q['mpc_box'],))
    if q['mpc_box'] != 'mpc' and not (q['controller'] == 'mpc' and q['free_line'] == 'race'):
        raise ValueError('mpc_box pp / anchor needs controller mpc and free_line race')
    if q['box_speed_mode'] not in ('fixed', 'space'):                       # 25 Dec
        raise ValueError('box_speed_mode must be fixed or space, got %r' % (q['box_speed_mode'],))
    if q['box_speed_mode'] == 'space' and not (q['controller'] == 'mpc' and q['mpc_box'] == 'anchor' and q['box_on_line'] == 'around' and
                                               q['free_line'] == 'race' and q['box_a_brake_mps2'] > 0):
        raise ValueError('box_speed_mode space needs controller mpc, mpc_box anchor, box_on_line around, free_line race and '
                         'box_a_brake_mps2 > 0 (with Pure Pursuit 1 of 40 simulated laps touched a wall, 25 Dec)')
    ga = float(q['guard_brake_a'])                                          # 27 Dec AC
    if not (math.isfinite(ga) and 0.0 <= ga <= 40.0):
        raise ValueError('guard_brake_a must be 0 (off) or the brake current in A, got %r' % (q['guard_brake_a'],))
    q['guard_brake_a'] = ga
    if not isinstance(q['guard_keep_unknown'], bool):
        raise ValueError('guard_keep_unknown must be true or false, got %r' % (q['guard_keep_unknown'],))
    if not 0.5 <= float(q['box_v_max_mps']) <= RACE_CEILING:
        raise ValueError('box_v_max_mps %r outside 0.5..%g' % (q['box_v_max_mps'], RACE_CEILING))
    if not isinstance(q['box_align'], bool):
        if str(q['box_align']).lower() not in ('true', 'false'):
            raise ValueError('box_align must be true or false, got %r' % (q['box_align'],))
        q['box_align'] = str(q['box_align']).lower() == 'true'
    if q['pose_fit'] not in ('off', 'boxes', 'drive'):
        raise ValueError("pose_fit must be off, boxes or drive, got %r" % (q['pose_fit'],))
    if q['pose_fit'] != 'off' and not (q['box_detector'] == 'map' and q['box_align']):
        raise ValueError('pose_fit needs box_detector map and box_align true')
    if q['free_line'] not in ('plan', 'race'):
        raise ValueError("free_line must be 'plan' or 'race', got %r" % (q['free_line'],))
    for k, allowed in (('box_on_line', ('stop', 'around')), ('box_detector', ('shape', 'map')), ('room_check', ('window', 'path'))):
        if q[k] not in allowed:
            raise ValueError('%s must be one of %s, got %r' % (k, allowed, q[k]))
        if q[k] != allowed[0] and not q['map_yaml']:
            raise ValueError('%s %s needs map_yaml' % (k, q[k]))
    if q['box_on_line'] == 'around' and not (q['box_detector'] == 'map' and q['room_check'] == 'path'):
        raise ValueError('box_on_line around needs box_detector map and room_check path')
    if not isinstance(q['speed_profile'], bool):
        if str(q['speed_profile']).lower() in ('true', 'false'):
            q['speed_profile'] = str(q['speed_profile']).lower() == 'true'
        else:
            raise ValueError('speed_profile must be true or false, got %r' % (q['speed_profile'],))
    for k, lo, hi in (('box_a_brake_mps2', 0.0, 4.0), ('box_wall_tol_m', 0.05, 0.30), ('blocked_extra_m', 0.0, 0.20), ('box_d_res_m', 0.3, 3.0), ('accel_up_mps2', 0.0, 3.0),
                      ('a_lat_mps2', 0.1, 10.0), ('a_accel_mps2', 0.1, 5.0), ('a_brake_mps2', 0.1, 5.0)):
        v = float(q[k])
        if not (math.isfinite(v) and lo <= v <= hi):
            raise ValueError('%s %r outside [%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    n = float(q['box_clear_scans'])                                        # 24 Dec
    if n not in (0, 2, 3, 4, 5, 6, 7, 8, 9, 10):
        raise ValueError('box_clear_scans %r must be 0 (off) or 2 to 10' % (q['box_clear_scans'],))
    q['box_clear_scans'] = int(n)
    v = float(q['speed_mps'])                                              # 22 Dec: race speeds
    if v > FTG_MAX_MPS:
        if v > RACE_CEILING:
            raise ValueError('speed_mps %r above %g' % (v, RACE_CEILING))
        if not (q['speed_profile'] and q['box_a_brake_mps2'] > 0 and q['fallback_action'] == 'stop'):
            raise ValueError('speed_mps %g > %g needs speed_profile true, box_a_brake_mps2 > 0 and fallback_action '
                             'stop (the FTG fallback never races)' % (v, FTG_MAX_MPS))
    for k, lo, hi in (('speed_mps', 0.0, RACE_CEILING), ('v_avoid_mps', 0.0, FTG_MAX_MPS),
                      ('lane_width_m', 0.6, 4.0), ('scan_ttl_s', 0.05, 1.0), ('map_tol_m', 0.0, 0.5),
                      ('steer_fraction', 0.5, 1.0), ('moving_corridor_half_m', 0.2, 1.0),
                      ('moving_gap_min_m', 0.8, 5.0), ('moving_time_gap_s', 0.0, 3.0)):
        v = float(q[k])
        if not (math.isfinite(v) and lo < v <= hi):
            raise ValueError('%s %r outside (%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    for k, lo, hi in (('wall_margin_m', 0.13, 0.5), ('ftg_unknown_speed_mps', 0.0, SPEED_CEILING),
                      ('moving_clear_s', 0.0, 1.0)):
        v = float(q[k])                     # wall margin >= 0.13 m: the guard keeps 8 cm, plus AMCL error
        if not (math.isfinite(v) and lo <= v <= hi):
            raise ValueError('%s %r outside [%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    if q['map_yaml'] and not Path(q['map_yaml']).expanduser().exists():
        raise ValueError('map_yaml %r does not exist' % (q['map_yaml'],))
    ppd.validate({k: q[k] for k in TRACKER_KEYS})
    rd.validate(ftg_dict(q))
    return q


def ftg_dict(q):
    """reactive_driver parameters of the FTG fallback"""
    return dict(mode='ftg', speed_mps=min(q['speed_mps'], FTG_MAX_MPS), accel_mps2=q['accel_mps2'],
                max_steer_left_rad=q['max_steer_left_rad'], max_steer_right_rad=q['max_steer_right_rad'],
                ftg_unknown_speed_mps=q['ftg_unknown_speed_mps'], **{k: q[k] for k in FTG_KEYS})


def moving_params(q):
    """MovingParams from the node parameters, or None (moving off)"""
    if not q['moving']:
        return None
    return MovingParams(corridor_half=q['moving_corridor_half_m'], gap_min=q['moving_gap_min_m'],
                        time_gap=max(q['moving_time_gap_s'], 1e-6), clear_s=q['moving_clear_s'])


class NoFtg:
    """stands in for Follow-the-Gap when fallback_action is stop (BehaviorDriver replaces its command by speed 0)"""
    latch = None

    def decide(self, scan, now, mux_mode=None, mux_fresh=True):
        return dict(speed=0.0, steer=0.0, latch=None, stop=None, selection='OFF')


def around_params(pp, grid):
    """box_on_line around (23 Dec): swerve_core's search + sizes nearer to the real car and box. The planner used 0.155 m
    half-width (car: 0.0985) + 0.07 m on every box + circles of up to 0.35 m around it, which left no
    way past a 0.30 m box on the line in most places. Now 0.125 + 0.04 + circles of 0.12 m; planned margin 0.13 m to a box, 0.22 m
    from the line of travel to a wall, a swerve under way may be finished with 0.03 m of the margin left."""
    pp.swerve, pp.wall_dist = True, WallDist(grid)
    pp.half_width, pp.wall_margin, pp.inflate = 0.125, 0.095, 0.04
    pp.margin, pp.swerve_margin_min, pp.swerve_ld = 0.13, 0.03, 0.5
    pp.off_map.p.chunk_m = 0.12


def plan_selector(rdp, guard, keep_unknown):
    """the planner's guard pre-check: reactive_driver.select, or with keep_unknown (27 Dec AC) the wanted steering itself
    when its swept path holds only silent beams and nothing measured (else select as before)"""
    if not keep_unknown:
        return lambda scan, speed, d0: rd.select(scan, speed, d0, rdp, guard)

    def sel(scan, speed, d0):
        g0 = guard(scan, speed, d0)
        if g0.get('ready'):
            return d0, 'GUARD_PASS', g0, 1
        if g0.get('reason') != rd.MEASURED and 'nearest_obstacle_m' in g0 and g0.get('relevant_ray_count') is not None:
            return d0, 'UNKNOWN_ONLY', g0, 1
        return rd.select(scan, speed, d0, rdp, guard)
    return sel


def build(q, path_x, path_y, closed=True, wheelbase=None):
    """Parameters + path -> BehaviorDriver (planner with this repo's Tracker and guard selection, FTG = this repo's
    reactive_driver in mode ftg, the FSM, the moving layer when moving is on)."""
    path = _build(path_x, path_y, np.full(len(path_x), np.nan), closed)
    trk = ppd.Tracker(ppd.make_path(path_x, path_y, closed=closed), {k: q[k] for k in TRACKER_KEYS},
                      wheelbase=wheelbase)
    rdp = rd.validate(dict(speed_mps=min(q['speed_mps'], FTG_MAX_MPS), max_steer_left_rad=q['max_steer_left_rad'],
                           max_steer_right_rad=q['max_steer_right_rad']))
    grid = load_map(Path(q['map_yaml']).expanduser()) if q['map_yaml'] else None
    f = q['steer_fraction']
    pp = PlanDriverParams(speed_mps=q['speed_mps'], v_avoid=q['v_avoid_mps'], lane_half=q['lane_width_m'] / 2.0,
                          max_steer=min(q['max_steer_left_rad'], q['max_steer_right_rad']), wheelbase=trk.L,
                          lidar_x=rd.LIDAR_X_M, latch_blocked=False, wall_margin=q['wall_margin_m'],
                          kappa_left=f * math.tan(q['max_steer_left_rad']) / trk.L,
                          kappa_right=f * math.tan(q['max_steer_right_rad']) / trk.L, feas_margin=0.0,
                          room=None if grid is None else lane_room(grid, path), wall_map=grid,
                          map_tol=q['map_tol_m'], room_check=q['room_check'],
                          blocked_extra=q['blocked_extra_m'],
                          offsets=FINE_OFFSETS if q['room_check'] == 'path' else None,
                          off_map=OffMapDetector(grid, OffMapParams(wall_tol=q['box_wall_tol_m'], align=q['box_align'],
                                                                     strong=q['pose_fit'] != 'off'))
                          if q['box_detector'] == 'map' else None,
                          v_profile=race_profile(trk, q), box_a_brake=q['box_a_brake_mps2'],
                          box_d_res=q['box_d_res_m'], accel_up=q['accel_up_mps2'])
    pp.free_line = q['free_line'] == 'race'
    pp.pose_fix = q['pose_fit'] == 'drive'
    pp.clear_scans = q['box_clear_scans']
    pp.mpc_box_pp = q['mpc_box'] == 'pp'
    pp.mpc_anchor = q['mpc_box'] == 'anchor'
    pp.space_speed, pp.space_v_max, pp.space_a_lat = q['box_speed_mode'] == 'space', q['box_v_max_mps'], q['a_lat_mps2']
    if q['box_on_line'] == 'around':
        around_params(pp, grid)
    gsel = guard_lite
    if q['guard_brake_a'] > 0:
        # 27 Dec AC (opt-in): the planner's guard pre-check looks at least as far ahead as the mux (SESSION_GUARD_LENGTH=
        # brake_table: brake table at guard_brake_a, 0.85 / 1.10 / 1.50 m at 2.0 / 2.5 / 3.0 m/s at 15 A), and never less
        # than guard_lite's old fixed 0.80 m (below 2 m/s that is longer than the mux's 0.20-0.50 m: a margin beside a box,
        # kept). Before, it always looked 0.80 m ahead, so above 2 m/s the planner passed steering that the mux then
        # stopped (and its slower retry before a DEAD_END changed nothing). 0 = as before.
        gtab = ppg_load_brake_table(Path(__file__).resolve().parents[2] / 'config' / 'real_car' / 'brake_table.yaml')
        if float(q['guard_brake_a']) not in gtab:
            raise ValueError('guard_brake_a %r: brake_table.yaml has rows for %s A' % (q['guard_brake_a'], sorted(gtab)))

        def gsel(scan, speed, steer, _t=gtab, _a=float(q['guard_brake_a'])):
            L = max(_g.LOOKAHEAD_TRAVEL_M, _g.brake_table_length(_t, _a, speed, speed)['length_m'])
            return guard_lite(scan, speed, steer, lookahead_travel_m=L,
                              unknown_end_m=max(_g.UNKNOWN_END_M, L + _g.SPEED_TRAVEL_ZONE_EXTRA_M))
    planner = PlanDriver(path, pp, trk, ppd.make_path, plan_selector(rdp, gsel, q['guard_keep_unknown']))
    # 22 Dec: with fallback_action stop FTG's command is never used, so it is not computed (~40 % of the tick)
    ftg = NoFtg() if q['fallback_action'] == 'stop' else rd.Driver(ftg_dict(q))
    lim = PoseLimits(q['max_xy_std_m'], q['max_yaw_std_deg'], q['max_amcl_age_s'], q['max_pose_age_s'])
    return BehaviorDriver(planner, ftg, BehaviorDriverParams(blocked_action=q['blocked_action'],
                                                             scan_timeout=q['scan_ttl_s'], pose=lim,
                                                             obstacle_action=q['obstacle_action'],
                                                             fallback_action=q['fallback_action'],
                                                             moving=moving_params(q)))


def race_profile(trk, q):
    """22 Dec: (s, v) of pure_pursuit_driver's speed profile on the path (v_max = speed_mps), or None (flat)"""
    if not q['speed_profile']:
        return None
    P = dict(trk.path)
    kap = np.asarray(P['kappa'], float)
    if not np.any(kap):     # 22 Dec: make_path from x, y has no curvature -> the profile was flat (bends at v_max)
        kap = path_kappa(P)
    P['kappa'] = kap
    v, _ = ppd.speed_profile(P, q['speed_mps'], q['a_lat_mps2'], q['a_accel_mps2'], q['a_brake_mps2'])
    return np.asarray(P['s'], float), np.asarray(v, float)


def path_kappa(P):
    """curvature from the heading along a closed path (5-point mean), as pure_pursuit_driver's MPC set-up does"""
    dyaw = np.diff(np.unwrap(np.append(P['yaw'], P['yaw'][0])))
    k = dyaw / np.maximum(np.asarray(P['seg'], float), 1e-6)
    return np.convolve(np.concatenate([k[-2:], k, k[:2]]), np.ones(5) / 5, mode='valid')


def supervisor_fields(q):
    """the fields auto_supervisor.py --driver behavior checks (same keys as the other drivers)"""
    return dict(mode='behavior', speed_param=float(q['speed_mps']),
                limits=[float(q['max_steer_left_rad']), -float(q['max_steer_right_rad'])])


# ---------------------------------------------------------------- self-test (synthetic, no ROS)

def _box(bx, by, b=0.125):
    c = [(bx - b, by - b), (bx + b, by - b), (bx + b, by + b), (bx - b, by + b)]
    return [(*c[i], *c[(i + 1) % 4]) for i in range(4)]


def _corridor(lane, length=12.0, box=None):
    h = lane / 2.0
    segs = [(-1.0, -h, length, -h), (-1.0, h, length, h), (-1.0, -h, -1.0, h), (length, -h, length, h)]
    if box is not None:
        segs += _box(box[0], box[1])
    return np.array(segs)


def self_test_22dec_race():
    """22 Dec race speed + box speed: defaults = constant speed_mps (no profile, no cap, no ramp); above 1.0 m/s only
    with profile + box cap + fallback stop; the cap brakes to v_avoid box_d_res m before a box on the line and ignores
    a box beside it; the FTG fallback never above 1.0 m/s"""
    xs = np.arange(0.0, 30.0, 0.05)
    b0 = build(validate(dict(speed_mps=0.5)), xs, np.zeros_like(xs), closed=False, wheelbase=0.26)
    assert b0.planner.p.v_profile is None and b0.planner.p.box_a_brake == 0.0 and b0.planner.p.accel_up == 0.0
    assert b0.planner.line_speed(1.0, np.array([3.0]), np.array([0.0]), np.array([0.2]), 0.5) == 0.5
    q = validate(dict(speed_mps=3.0, speed_profile=True, v_avoid_mps=0.5, box_a_brake_mps2=2.0, accel_up_mps2=0.5,
                      fallback_action='stop'))
    assert ftg_dict(q)['speed_mps'] == FTG_MAX_MPS
    b = build(q, xs, np.zeros_like(xs), closed=False, wheelbase=0.26)
    pl = b.planner
    assert abs(pl.line_speed(5.0, np.zeros(0), np.zeros(0), np.zeros(0), 3.0) - 3.0) < 1e-6      # straight: v_max
    caps = []
    for gap in (4.0, 2.0, 1.0):
        v = pl.line_speed(5.0, np.array([5.0 + gap + 0.2 + 0.35]), np.array([0.0]), np.array([0.2]), 3.0)
        caps.append(v)
    assert caps[0] > caps[1] > caps[2] and abs(caps[2] - 0.5) < 1e-6, caps    # v_avoid at box_d_res
    assert pl.line_speed(5.0, np.array([7.0]), np.array([0.9]), np.array([0.2]), 3.0) == 3.0      # beside the line
    for bad in (dict(speed_mps=2.0), dict(speed_mps=2.0, speed_profile=True, box_a_brake_mps2=2.0),
                dict(speed_mps=3.5, speed_profile=True, box_a_brake_mps2=2.0, fallback_action='stop'),
                dict(v_avoid_mps=1.5)):
        try:
            validate(bad)
            raise AssertionError('accepted %r' % bad)
        except ValueError:
            pass
    print('PASS 22 Dec race speed: defaults unchanged; 3.0 m/s needs profile + box cap + fallback stop; cap %s m/s '
          'at 4 / 2 / 1 m from a box on the line (v_avoid 0.5 at 1.0 m), none for a box beside it; FTG <= 1.0 m/s'
          % ' / '.join('%.2f' % c for c in caps))


def self_test_24dec_false_stop():
    """24 Dec: a remembered box is forgotten when the laser looks through it (box_clear_scans), kept when something hides
    it or the laser is silent; free_line race comes back from far beside the line instead of standing still"""
    assert validate({})['box_clear_scans'] == 0, 'box_clear_scans off by default'
    for bad in (1, -1, 11, 2.5):
        try:
            validate(dict(box_clear_scans=bad))
        except ValueError:
            continue
        raise AssertionError('accepted box_clear_scans %r' % bad)
    xs, pose, ghost = np.arange(-1.0, 12.0, 0.05), (0.0, 0.0, 0.0), (3.0, 0.0)

    def left(clear, after, silent=False):
        """boxes remembered 6 scans (0.3 s) after the box is replaced by `after`"""
        pl = build(validate(dict(speed_mps=0.3, lane_width_m=2.2, box_clear_scans=clear)), xs, np.zeros_like(xs),
                   closed=False, wheelbase=0.26).planner
        for k in range(10):
            sc = rd.raycast(_corridor(2.2, box=ghost if k < 4 else after), pose)
            if k >= 4 and silent:
                r = np.array(sc.ranges, float)
                r[np.abs(sc.angle_min + sc.angle_increment * np.arange(r.size)) < 0.15] = np.inf
                sc.ranges = r
            pl.update_boxes(sc, pose, 0.05 * k)
            assert k != 3 or pl.mem[0].size == 1, 'the box is remembered while it is there'
        return int((np.hypot(pl.mem[0] - ghost[0], pl.mem[1] - ghost[1]) < 0.4).sum())
    assert left(0, None) == 1, 'default: kept 2 s, as before'
    assert left(3, None) == 0, 'box_clear_scans 3: seen through = forgotten'
    assert left(3, ghost) == 1, 'a real box stays'
    assert left(3, (1.5, 0.0)) == 1, 'a box hidden behind another one is kept'
    assert left(3, None, silent=True) == 1, 'silent beams prove nothing: kept'

    def beside(d, **kw):
        bd = build(validate(dict(speed_mps=0.3, lane_width_m=2.2, fallback_action='stop', free_line='race', **kw)), xs,
                   np.zeros_like(xs), closed=False, wheelbase=0.26)
        for k in range(30):
            p = (0.0, d, 0.0)
            o = bd.step(rd.raycast(_corridor(2.2), p), 0.05 * k, p, p, 0.3, 0.05 * k, 'AUTO_ACTIVE', True, pose_age=0.02,
                        std_xy=0.05, std_yaw_deg=1.0, amcl_age=0.1)
        return o
    assert beside(0.05)['state'] == 'FOLLOW' and beside(0.05)['speed'] > 0.2
    o = beside(0.45)                       # more than max_xte_m 0.4 from the line
    assert o['speed'] > 0.1 and o['used'] == 'planner', ('0.45 m beside the line: stands still', o)
    print('PASS 24 Dec false stops: a box seen through is forgotten in 3 scans, a real / hidden / silent one is kept; '
          'free_line race drives back from 0.45 m beside the line (%s)' % o['state'])


def self_test_25dec_space_speed():
    """25 Dec night (patch Y): the speed at a box comes from the free room; off by default, only with the anchored MPC"""
    d = validate({})
    assert d['box_speed_mode'] == 'fixed' and not build(d, np.arange(-1.0, 12.0, 0.05), np.zeros(260), closed=False).planner.p.space_speed
    for bad in (dict(box_speed_mode='x'), dict(box_speed_mode='space'), dict(box_v_max_mps=0.2), dict(box_v_max_mps=3.5)):
        try:
            validate(bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % (bad,))
    xs = np.arange(-1.0, 12.0, 0.05)
    pl = build(d, xs, np.zeros_like(xs), closed=False, wheelbase=0.26).planner
    pl.p.box_a_brake, s0 = 1.0, 2.0
    s, none = s0 + np.arange(0.0, 7.0, 0.1), np.zeros(0)
    cap = lambda gap, ahead, dd=0.0: pl.space_cap(s0, dd, s, np.full(s.size, dd), np.array([s0 + ahead]), np.array([gap + dd]),
                                                  np.array([0.15]), 1.0)
    assert math.isinf(pl.space_cap(s0, 0.0, s, np.zeros(s.size), none, none, none, 1.0)), 'no box: no limit'
    v = [cap(g, 0.3) for g in (0.30, 0.45, 0.55, 0.65)]             # box centre beside the path
    assert v[0] == 0.5 and all(b > a for a, b in zip(v, v[1:])) and 0.9 < v[1] < 2.2 and v[3] <= 3.0, v
    assert cap(0.30, 3.0) > cap(0.30, 1.5) > cap(0.30, 0.3), 'far from the box: only slow enough to brake in time'


def self_test_27dec_guard():
    """27 Dec AC guard_brake_a: 0 = guard_lite exactly as before; 15 = the brake-table length (a wall 1.2 m ahead
    passes at 2.0 m/s and stops the check at 3.0 m/s, as in the mux); bad values refused."""
    from types import SimpleNamespace
    for bad in (dict(guard_brake_a=-1.0), dict(guard_brake_a=float('nan')), dict(guard_brake_a=50.0)):
        try:
            validate(bad)
            raise AssertionError('accepted %r' % (bad,))
        except ValueError:
            pass
    assert validate({})['guard_brake_a'] == 0.0
    r = np.full(1081, 6.0)
    ang = -math.radians(135) + math.radians(0.25) * np.arange(1081)
    r[np.abs(ang) < math.radians(8)] = 1.2 + _g.LIDAR_X_M               # a wall 1.2 m ahead of the car
    sc = SimpleNamespace(ranges=r, angle_min=-math.radians(135), angle_increment=math.radians(0.25),
                         range_min=0.05, range_max=30.0)
    tab = ppg_load_brake_table(Path(__file__).resolve().parents[2] / 'config' / 'real_car' / 'brake_table.yaml')
    def g15(v):
        L = max(_g.LOOKAHEAD_TRAVEL_M, _g.brake_table_length(tab, 15.0, v, v)['length_m'])
        return guard_lite(sc, v, 0.0, lookahead_travel_m=L, unknown_end_m=max(_g.UNKNOWN_END_M, L + _g.SPEED_TRAVEL_ZONE_EXTRA_M))
    assert guard_lite(sc, 3.0, 0.0)['ready'], 'old: fixed 0.80 m does not see a wall 1.2 m ahead'
    assert g15(2.0)['ready'] and not g15(3.0)['ready'], (g15(2.0)['reason'], g15(3.0)['reason'])
    r2 = r.copy()
    r2[np.abs(ang) < math.radians(12)] = 0.7 + _g.LIDAR_X_M             # 0.7 m ahead: the old 0.80 m margin stays at 0.5 m/s
    sc.ranges = r2
    assert not g15(0.5)['ready'] and not guard_lite(sc, 0.5, 0.0)['ready']
    # guard_keep_unknown: silent beams straight ahead, walls far at the sides -> the wanted steering, one check
    rdp = rd.validate(dict(speed_mps=1.0))
    for v_ in (True, 'yes', 1):
        if v_ is not True:
            try:
                validate(dict(guard_keep_unknown=v_))
                raise AssertionError('accepted %r' % (v_,))
            except ValueError:
                pass
    r3 = np.full(1081, 3.0)
    r3[np.abs(ang) < math.radians(20)] = np.inf
    sc.ranges = r3
    old, new = plan_selector(rdp, guard_lite, False)(sc, 1.0, 0.05), plan_selector(rdp, guard_lite, True)(sc, 1.0, 0.05)
    assert new[0] == 0.05 and new[1] == 'UNKNOWN_ONLY' and new[3] == 1, new[:2]
    assert old[3] > 1, old[1:4:2]
    sc.ranges = r2                                                       # measured obstacle: searched as before
    assert plan_selector(rdp, guard_lite, True)(sc, 0.5, 0.0)[:2] == plan_selector(rdp, guard_lite, False)(sc, 0.5, 0.0)[:2]
    print('PASS 27 Dec guard_brake_a (0 = guard_lite as before; 15 A: max(0.80 m, brake table): wall 1.2 m ahead clear at 2.0, blocks at 3.0 m/s, as the mux; 0.7 m ahead still blocks at 0.5 m/s; guard_keep_unknown keeps the wanted steering on silent beams in 1 check, searches a measured obstacle as before)')


def self_test_25dec():
    """25 Dec: unknown -p names are refused; Zaid's steering gains reach the planner's MPC; mpc_box pp = the MPC steers on
    the free line and Pure Pursuit around a box; defaults unchanged"""
    a = ['--ros-args', '-r', '__node:=x', '-p', 'path_csv:=/a.csv', '-p', 'free_line:=race', '-p', 'use_sim_time:=true']
    assert unknown_ros_params(a) == [] and unknown_ros_params(a + ['-p', 'fre_line:=race']) == ['fre_line']
    assert unknown_ros_params(['--ros-args', '-p', 'behavior_driver:speed_mps:=1.0']) == []
    d = validate({})
    assert d['controller'] == 'pp' and d['mpc_box'] == 'mpc' and d['mpc_steer_gain'] == 1.0 and d['mpc_steer_gain_right'] == 0.0
    for bad in (dict(mpc_box='x'), dict(mpc_box='pp'), dict(mpc_box='pp', controller='mpc')):
        try:
            validate(bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % (bad,))
    xs = np.arange(-1.0, 12.0, 0.05)

    def drive(box, **kw):
        bd = build(validate(dict(speed_mps=0.3, lane_width_m=2.2, free_line='race', fallback_action='stop', **kw)), xs,
                   np.zeros_like(xs), closed=False, wheelbase=0.26)
        by = []
        for k in range(20):
            o = bd.step(rd.raycast(_corridor(2.2, box=box), (0.0, 0.05, 0.0)), 0.05 * k, (0.0, 0.05, 0.0), (0.0, 0.05, 0.0),
                        0.3, 0.05 * k, 'AUTO_ACTIVE', True, pose_age=0.02, std_xy=0.05, std_yaw_deg=1.0, amcl_age=0.1)
            by.append(bd.planner.steer_by)
        return bd, by[-1], o
    bd, by, o = drive(None, controller='mpc', mpc_box='pp', mpc_steer_gain=1.055, mpc_steer_gain_right=1.24)
    assert by == 'mpc' and o['speed'] > 0 and (bd.planner.tracker.mpc_gl, bd.planner.tracker.mpc_gr) == (1.055, 1.24), (by, o)
    bd, by, o = drive((3.0, -0.3), controller='mpc', mpc_box='pp')
    assert by == 'pp' and o['state'] == 'AVOID' and o['used'] == 'planner', (by, o)
    steer = o['steer']
    assert abs(drive((3.0, -0.3))[2]['steer'] - steer) < 1e-9, 'around a box: exactly the Pure Pursuit command'
    assert drive((3.0, -0.3), controller='mpc')[1] == 'mpc', 'mpc_box mpc: as before'
    # anchor: the MPC steers around the box too, and its path does not move with the car
    bd = build(validate(dict(speed_mps=0.3, lane_width_m=2.2, free_line='race', fallback_action='stop', controller='mpc',
                             mpc_box='anchor')), xs, np.zeros_like(xs), closed=False, wheelbase=0.26)
    top, sh = [], None
    for k in range(40):
        y = 0.05 if k < 20 else -0.10                     # the car is suddenly 0.15 m further from the detour
        o = bd.step(rd.raycast(_corridor(2.2, box=(3.0, -0.3)), (0.0, y, 0.0)), 0.05 * k, (0.0, y, 0.0), (0.0, y, 0.0), 0.3,
                    0.05 * k, 'AUTO_ACTIVE', True, pose_age=0.02, std_xy=0.05, std_yaw_deg=1.0, amcl_age=0.1)
        sh = bd.planner.shift
        if k in (19, 39):
            assert o['used'] == 'planner' and bd.planner.steer_by == 'mpc' and sh and sh['d'] > 0.05, (o, sh)
            top.append((sh['s2'], sh['s3'], sh['d']))
    assert max(abs(a - b) for a, b in zip(*top)) < 0.10, ('the shift moved with the car', top)
    print('PASS 25 Dec: unknown parameters refused; MPC gains reach the planner; mpc_box pp: MPC on the free line, Pure '
          'Pursuit around a box; mpc_box anchor: the MPC steers around the box, its path stays when the car moves sideways')


def self_test():
    # 26 Dec: the path for the supervisor's auto-resume
    px, py = plan_in_base((np.arange(-1.0, 6.0, 0.1), np.zeros(70)), (1.0, 0.2, math.pi / 2), length=2.0)
    assert abs(px[0] + 0.2) < 1e-6 and abs(py[0]) < 0.051 and -2.2 < py[-1] < -1.9, (px[0], py[0], py[-1])
    assert plan_in_base((np.zeros(0), np.zeros(0)), (0.0, 0.0, 0.0)) is None and plan_in_base(None, (0.0, 0.0, 0.0)) is None
    ok_ = dict(state='AVOID', planner='AVOID', used='planner')
    assert way_found(ok_) and not way_found(dict(ok_, planner='BLOCKED')) and not way_found(dict(ok_, state='STOP')) \
        and not way_found(dict(ok_, used='ftg'))
    probs = sources_problems()
    assert not probs, 'vendored behaviour files differ from BEHAVIOR_SOURCES: %s' % probs
    self_test_22dec_race()
    q = validate(dict(speed_mps=0.3))
    assert supervisor_fields(q) == dict(mode='behavior', speed_param=0.3, limits=[0.349, -0.315])
    assert q['moving'] is False and q['obstacle_action'] == 'planner', 'moving off / planner for boxes by default'
    assert all(q[k] == rd.DEFAULTS[k] for k in FTG_KEYS), 'FTG fallback defaults = reactive_driver defaults'
    for bad in (dict(blocked_action='swerve'), dict(speed_mps=2.0), dict(lane_width_m=0.2), dict(wall_margin_m=0.05),
                dict(steer_fraction=1.2), dict(map_yaml='/nonexistent/map.yaml'), dict(obstacle_action='swerve'),
                dict(moving='yes'), dict(moving=True, moving_gap_min_m=0.5), dict(moving_clear_s=2.0),
                dict(ftg_unknown_speed_mps=0.5)):
        try:
            validate(bad)
        except ValueError:
            pass
        else:
            raise AssertionError('accepted %r' % bad)
    assert validate(dict(moving='true'))['moving'] is True
    b = build(validate(dict(speed_mps=0.3, ftg_unknown_speed_mps=0.2, ftg_pursuit_max_dist_m=0.6)),
              np.arange(0.0, 5.0, 0.05), np.zeros(100), closed=False, wheelbase=0.26)
    assert b.ftg.p.ftg_unknown_speed_mps == 0.2 and b.planner.p.wall_margin == 0.13, 'FTG crawl / wall margin'
    assert b.ftg.p.ftg_pursuit_max_dist_m == 0.6, 'ftg_* parameters reach the FTG fallback'
    assert abs(b.planner.p.kappa_right - 0.85 * math.tan(0.315) / 0.26) < 1e-9, 'per-side 85 % steering'
    assert b.moving is None, 'moving layer off by default'
    xs = np.arange(-1.0, 12.0, 0.05)

    def drive(segs, steps, lane=1.1, pose_fn=lambda t: (0.0, 0.0, 0.0), std=lambda t: 0.05, **kw):
        bd = build(validate(dict(speed_mps=0.3, lane_width_m=lane, **kw)), xs, np.zeros_like(xs), closed=False,
                   wheelbase=0.26)
        outs = []
        for k in range(steps):
            t = 0.05 * k
            pose = pose_fn(t)
            sg = segs(t) if callable(segs) else segs
            sc = rd.raycast(sg, pose)
            outs.append(bd.step(sc, t, pose, pose, 0.3, t, 'AUTO_ACTIVE', True, pose_age=0.02, std_xy=std(t),
                                std_yaw_deg=1.0, amcl_age=0.1))
        return outs
    o = drive(_corridor(1.1), 30)
    assert o[-1]['state'] == 'FOLLOW' and o[-1]['source'] == 'planner' and 0.25 < o[-1]['speed'] <= 0.3, o[-1]
    assert abs(o[-1]['steer']) < 0.02, o[-1]
    assert 'moving' not in o[-1], 'no moving fields while moving is off'
    o = drive(_corridor(1.1), 30, std=lambda t: 0.5 if t >= 0.5 else 0.05)
    assert o[-1]['state'] == 'FALLBACK' and o[-1]['source'] == 'ftg' and o[-1]['pose_reason'] == \
        'AMCL_COVARIANCE_TOO_LARGE', o[-1]
    o = drive(_corridor(1.1, box=(3.0, 0.0)), 10)
    assert o[-1]['state'] == 'STOP' and o[-1]['speed'] == 0.0 and o[-1]['planner'] == 'BLOCKED', o[-1]
    o = drive(_corridor(2.2, box=(4.0, 0.0)), 10, lane=2.2)
    assert o[-1]['state'] == 'AVOID' and o[-1]['source'] == 'planner', o[-1]
    o = drive(_corridor(1.1, box=(3.0, 0.0)), 80, blocked_action='ftg')
    assert o[-1]['state'] == 'FALLBACK' and o[-1]['source'] == 'ftg', o[-1]
    o = drive(_corridor(2.2, box=(4.0, 0.0)), 10, lane=2.2, obstacle_action='ftg')
    assert o[-1]['state'] == 'FALLBACK' and o[-1]['used'] == 'ftg', ('obstacle_action ftg', o[-1])
    # 21 Dec: fallback_action stop: pose lost -> FALLBACK, but speed 0 with the wheels kept, never FTG's command
    o = drive(_corridor(1.1), 30, std=lambda t: 0.5 if t >= 0.5 else 0.05, fallback_action='stop')
    assert o[-1]['state'] == 'FALLBACK' and o[-1]['used'] == 'none' and o[-1]['speed'] == 0.0, o[-1]
    assert str(o[-1]['reason']).startswith('FALLBACK_STOP'), o[-1]
    assert not any(r['used'] == 'ftg' for r in o), 'fallback_action stop let FTG drive'
    # and the hand-back: pose good again near the line -> the planner drives again
    o = drive(_corridor(1.1), 80, std=lambda t: 0.5 if 0.5 <= t < 1.5 else 0.05, fallback_action='stop')
    assert o[-1]['state'] == 'FOLLOW' and o[-1]['used'] == 'planner' and o[-1]['speed'] > 0.1, o[-1]
    assert not any(r['used'] == 'ftg' for r in o), 'fallback_action stop let FTG drive (hand-back)'
    # 22 Dec: the box options need the map; off_map_core sees a box that stands at a wall
    import off_map_core
    off_map_core.self_test()
    assert q['box_detector'] == 'shape' and q['room_check'] == 'window', 'new box options off by default'
    import guard_lite as _gl
    _gl.self_test()
    import swerve_core
    swerve_core.self_test()
    assert q['blocked_extra_m'] == 0.0 and q['box_align'] is False, 'new 23 Dec options off by default'
    assert q['pose_fit'] == 'off' and q['free_line'] == 'plan' and q['box_on_line'] == 'stop', 'new 23 Dec options off by default'
    for bad in (dict(box_detector='map'), dict(room_check='path'), dict(box_detector='x'), dict(room_check='x'),
                dict(box_on_line='around'), dict(box_on_line='x'), dict(free_line='x'), dict(pose_fit='x'),
                dict(pose_fit='drive'), dict(box_on_line='around', map_yaml='m.yaml')):
        try:
            validate(bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % (bad,))
    self_test_24dec_false_stop()
    self_test_25dec()
    self_test_25dec_space_speed()
    self_test_27dec_guard()                 # 27 Dec AC
    for bad in (dict(fallback_action='wall'),):
        try:
            validate(bad)
            raise AssertionError('accepted %r' % (bad,))
        except ValueError:
            pass
    # 16 Dec, moving on: a still corridor stays FOLLOW with action NONE
    o = drive(_corridor(2.2), 30, lane=2.2, moving=True)
    assert o[-1]['state'] == 'FOLLOW' and o[-1]['moving'] == 'NONE' and o[-1]['speed'] > 0.25, o[-1]
    # a box crossing the lane 2.5 m ahead at 0.4 m/s (right to left): YIELD, speed 0 while it crosses, then go again
    walls = _corridor(2.2)

    def crossing(t):
        y = -1.6 + 0.4 * t
        return walls if abs(y) > 1.6 else np.vstack([walls, _box(2.5, y)])
    o = drive(crossing, 200, lane=2.2, moving=True)
    yld = [k for k, r in enumerate(o) if r['moving'] == 'YIELD']
    assert yld, 'crossing box never made the car yield'
    assert all(o[k]['speed'] == 0.0 for k in yld), 'speed not 0 while yielding'
    t_car = (1.6 - 0.155 - 0.125) / 0.4             # the box edge would reach the car's own width here (3.3 s)
    assert 0.05 * yld[0] < t_car - 0.2, 'yield too late: %.2f s' % (0.05 * yld[0])
    assert o[-1]['moving'] == 'NONE' and o[-1]['speed'] > 0.2 and o[-1]['state'] == 'FOLLOW', o[-1]
    t_go = 0.05 * (yld[-1] + 1)
    print('  crossing box: YIELD %.2f-%.2f s (box in the lane |y| < 1.1 m: %.2f-%.2f s, would reach the car\'s width at '
          '%.2f s), driving again at %.2f s' % (0.05 * yld[0], 0.05 * yld[-1], (1.6 - 1.1) / 0.4, (1.6 + 1.1) / 0.4,
                                               t_car, t_go))
    # 21 Dec (S1 on the car): AMCL stamps that only change while the car moves
    ag = AmclAge()
    assert ag(0.0, 0.0, 60.0) == 60.0, 'standing: plain age (not checked by pose_ok while standing)'
    assert pose_ok_fn((0, 0, 0), 0.02, 0.05, 1.0, ag(0.0, 0.0, 60.1), 0.0)[0], 'standing with an old AMCL stamp = ok'
    a1 = ag(0.0, 0.5, 61.0)                                  # motion starts 61 s after the last AMCL update
    assert a1 == 0.0 and pose_ok_fn((0, 0, 0), 0.02, 0.05, 1.0, a1, 0.5)[0], ('motion start not stale', a1)
    a2 = ag(0.0, 0.5, 61.8)
    assert abs(a2 - 0.8) < 1e-9 and pose_ok_fn((0, 0, 0), 0.02, 0.05, 1.0, a2, 0.5)[0], a2
    a3 = ag(61.8, 0.5, 62.6)                                 # updates arrive while moving: age from the stamp
    assert abs(a3 - 0.8) < 1e-9, a3
    a4 = ag(61.8, 0.5, 63.0)                                 # no update for 1.2 s while moving: still caught
    assert pose_ok_fn((0, 0, 0), 0.02, 0.05, 1.0, a4, 0.5)[1] == 'AMCL_STALE', a4
    ag(61.8, 0.0, 63.1); ag(61.8, 0.0, 63.7)                 # stands >= 0.5 s: the motion ends
    assert abs(ag(61.8, 0.5, 70.0) - 0.0) < 1e-9, 'a new motion restarts the clock'
    assert ag(None, 0.5, 70.1) is None, 'no AMCL yet -> None'
    print('PASS behavior_driver self-test (sources identical, params, AMCL age from the motion start, FTG crawl + wall margin + 85 % steering + '
          'ftg_* passed, FOLLOW, pose lost -> FTG, box in 1.1 m lane -> STOP, box in 2.2 m lane -> AVOID, '
          'blocked_action ftg -> FTG after 3 s, obstacle_action ftg -> FTG, fallback_action stop -> speed 0 and back '
          'to the planner, never FTG, moving off by default, moving on: '
          'still lane NONE, crossing box YIELD at speed 0 then FOLLOW)')


# ---------------------------------------------------------------- replay (recorded run, no ROS node)

def _yaw_q(o):
    return math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y ** 2 + o.z ** 2))


def _pose_of(msg):
    p = msg.pose.pose
    return (p.position.x, p.position.y, _yaw_q(p.orientation))


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def stamped_odom(odom):
    """odom_at(t): odometry pose at a STAMP, interpolated, as the TF buffer gives it to the node"""
    st = np.array([_stamp(m) for _, m in odom])
    P = np.array([_pose_of(m) for _, m in odom])
    P[:, 2] = np.unwrap(P[:, 2])
    return lambda t: tuple(float(np.interp(t, st, P[:, k])) for k in range(3))


def replay_rows(data, q, path_x, path_y, odom_topic='/ekf/odom', every=1):
    """Step the behaviour driver on a recorded run (data = {topic: [(t, msg)]}) at every recorded AUTO_ACTIVE scan.
    Pose = the latest AMCL pose (q['amcl_pose_topic']) composed with the odometry (odom_topic) at the scan stamp, as
    the node does; speed = q['speed_topic']. Nothing latches (a replay shows every decision). -> (rows, driver)."""
    import bisect
    scans = data.get(q['scan_topic']) or []
    amcl = data.get(q['amcl_pose_topic']) or []
    odom = data.get(odom_topic) or []
    spd = data.get(q['speed_topic']) or []
    if not scans or not amcl or not odom:
        raise SystemExit('replay needs %s, %s and %s in the bag' % (q['scan_topic'], q['amcl_pose_topic'], odom_topic))
    # 23 Dec: the AMCL correction needs the odometry at the AMCL STAMP. The record time is 53-89 ms later (R1): at 1 m/s and
    # 1 rad/s that alone is 5-9 cm and 3-5 deg, and walls became boxes that the car never saw (R1: 16 % -> 0 %).
    at = [t for t, _ in amcl]
    vt = [t for t, _ in spd]
    st_t, st_v = rd.status_series(data)
    bd = build(q, path_x, path_y, closed=True)

    odom_at = stamped_odom(odom)
    corr = []
    for t, m in amcl:
        c = m.pose.covariance
        corr.append((ppd.correction(_pose_of(m), odom_at(_stamp(m))),
                     math.sqrt(max(c[0], c[7], 0.0)), math.degrees(math.sqrt(max(c[35], 0.0)))))
    rows, t0 = [], scans[0][0]
    amcl_age_of = AmclAge()
    for t, sc in scans[::every]:
        j = bisect.bisect_right(st_t, t) - 1
        if j < 0 or st_v[j]['mode'] != 'AUTO_ACTIVE' or t - st_t[j] > 0.5:
            continue
        k = bisect.bisect_right(at, t) - 1
        if k < 0:
            continue
        C, sxy, syaw = corr[k]
        pose = ppd.compose(C, odom_at(_stamp(sc)))
        i = bisect.bisect_right(vt, t) - 1
        v = spd[i][1].twist.twist.linear.x if i >= 0 else 0.0
        r = bd.step(sc, t, pose, pose, v, t, 'AUTO_ACTIVE', True, pose_age=0.02, std_xy=sxy, std_yaw_deg=syaw,
                    amcl_age=amcl_age_of(at[k], v, t))
        bd.ftg.latch = None
        bd.planner.latch = None
        mem = bd.planner.mem
        sd = xy_to_sd(bd.planner.path, pose[0], pose[1])
        rows.append(dict(t=round(t - t0, 3), x=round(pose[0], 3), y=round(pose[1], 3), yaw=round(pose[2], 4),
                         state=r['state'], used=r['used'], planner=r['planner'],
                         planner_reason=r['planner_reason'] or '',
                         pose_reason=r['pose_reason'] or '', speed=round(r['speed'], 3), steer=round(r['steer'], 4),
                         rec_speed=round(st_v[j]['speed'], 3), rec_steer=round(st_v[j]['steer'], 4),
                         s=round(float(sd[0]), 3), d=round(float(sd[1]), 3),
                         n_boxes=int(mem[0].size), n_on_wall=bd.planner.n_on_wall,
                         moving=r.get('moving', 'off'), moving_reason=r.get('moving_reason') or '',
                         n_moving=r.get('n_moving', 0),
                         boxes=';'.join('%.2f,%.2f,%.2f' % b for b in zip(mem[0], mem[1], mem[2]))))
    return rows, bd


def replay_summary(rows):
    n = len(rows)
    cnt = {}
    for r in rows:
        cnt[r['state']] = cnt.get(r['state'], 0) + 1
    mv = {}
    for r in rows:
        mv[r['moving']] = mv.get(r['moving'], 0) + 1
    why = {}
    for r in rows:
        if r['state'] not in ('FOLLOW',):
            k = '%s/%s/%s' % (r['state'], r['planner'], r['planner_reason'] or r['pose_reason'])
            why[k] = why.get(k, 0) + 1
    return dict(auto_scans=n, states={k: round(100.0 * v / max(1, n), 1) for k, v in sorted(cnt.items())},
                moving={k: round(100.0 * v / max(1, n), 1) for k, v in sorted(mv.items())},
                scans_with_boxes_pct=round(100.0 * sum(1 for r in rows if r['n_boxes']) / max(1, n), 1),
                not_follow_reasons=dict(sorted(why.items(), key=lambda kv: -kv[1])[:12]))


def read_topics(bag_dir, topics):
    """Read only `topics` from a recorded bag -> {topic: [(t_s, msg)]}. Like analyze.read_bag (same compressed-bag
    handling), but it never imports the message types of other topics: a laptop without vesc_msgs could not read
    /sensors/core and analyze.read_bag stopped there (Ahmad's laptop, 11 Dec)."""
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    meta = yaml.safe_load((Path(bag_dir) / 'metadata.yaml').read_text())
    info = meta['rosbag2_bagfile_information']
    compressed = str(info.get('compression_mode') or '').upper() not in ('', 'NONE')
    before = set(Path(bag_dir).glob('*.db3'))
    reader = rosbag2_py.SequentialCompressionReader() if compressed else rosbag2_py.SequentialReader()
    try:
        reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=info['storage_identifier']),
                    rosbag2_py.ConverterOptions('cdr', 'cdr'))
        avail = {x.name: x.type for x in reader.get_all_topics_and_types()}
        want = [t for t in topics if t in avail]
        try:
            reader.set_filter(rosbag2_py.StorageFilter(topics=want))
        except (AttributeError, TypeError):
            pass                        # no filter API: the other topics are read raw and skipped below
        types = {t: get_message(avail[t]) for t in want}
        data = {t: [] for t in want}
        while reader.has_next():
            topic, raw, t_ns = reader.read_next()
            if topic in types:
                data[topic].append((t_ns * 1e-9, deserialize_message(raw, types[topic])))
    finally:
        del reader
        if compressed:
            for f in set(Path(bag_dir).glob('*.db3')) - before:
                if f.with_name(f.name + '.zstd').exists():
                    f.unlink()
    return data


def replay(folder, out, sets=None, every=1, reader=None):
    """--replay <run folder> <out dir> [-p key:=value ...]: rows CSV + summary JSON + map plot.
    reader(bag_dir, topics) -> data; default read_topics (only the topics the replay uses)."""
    import csv
    folder = Path(folder).expanduser()
    bag = folder / 'bag' if (folder / 'bag' / 'metadata.yaml').exists() else folder
    q = validate(dict(sets or {}))
    if not q['path_csv']:
        raise SystemExit('replay: -p path_csv:=<race_path.py CSV of the map the run used> is required')
    P = ppd.load_path(q['path_csv'])
    topics = [q['scan_topic'], q['amcl_pose_topic'], '/ekf/odom', q['speed_topic'], '/control/status']
    rows, bd = replay_rows((reader or read_topics)(bag, topics), q, P['x'], P['y'], every=every)
    out = Path(out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    with open(out / 'behavior_replay.csv', 'w', newline='') as fp:
        w = csv.DictWriter(fp, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summ = dict(folder=str(folder), params={k: q[k] for k in sorted(q)}, **replay_summary(rows))
    (out / 'behavior_replay.json').write_text(json.dumps(summ, indent=1, default=str))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(9, 8))
        ax.plot(P['x'], P['y'], '-', color='0.7', lw=1, label='race path')
        col = dict(FOLLOW='tab:green', AVOID='tab:orange', RETURN='tab:olive', STOP='tab:red', FALLBACK='tab:blue')
        for stt, c in col.items():
            sel = [r for r in rows if r['state'] == stt]
            if sel:
                ax.scatter([r['x'] for r in sel], [r['y'] for r in sel], s=4, c=c, label='%s (%d)' % (stt, len(sel)))
        bx = [tuple(map(float, b.split(','))) for r in rows if r['boxes'] for b in r['boxes'].split(';')]
        if bx:
            ax.scatter([b[0] for b in bx], [b[1] for b in bx], s=6, marker='x', c='k', alpha=0.3,
                       label='remembered boxes (each scan)')
        ax.set_aspect('equal')
        ax.legend(loc='best', fontsize=8)
        ax.set_title('behaviour driver replay: %s' % folder.name[:15])
        plt.tight_layout()
        plt.savefig(out / 'behavior_replay.png', dpi=80)
    except ImportError:
        pass
    print(json.dumps({k: summ[k] for k in ('auto_scans', 'states', 'moving', 'scans_with_boxes_pct',
                                           'not_follow_reasons')}, indent=1))
    return summ


# ---------------------------------------------------------------- ROS node

def main_node():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from nav_msgs.msg import Path as PathMsg
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def stamp_s(st):
        return st.sec + 1e-9 * st.nanosec

    class BehaviorNode(Node):
        def __init__(self):
            super().__init__('behavior_driver')
            vals = {}
            for k, v in DEFAULTS.items():
                if isinstance(v, float):
                    self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=True))
                else:
                    self.declare_parameter(k, v)
                vals[k] = self.get_parameter(k).value
                if isinstance(v, float) and isinstance(vals[k], int) and not isinstance(vals[k], bool):
                    vals[k] = float(vals[k])
            if not vals['path_csv']:
                raise SystemExit('behavior_driver: -p path_csv:=<race_path.py CSV> is required')
            probs = sources_problems()
            if probs:
                raise SystemExit('behavior_driver: vendored files differ from BEHAVIOR_SOURCES: %s' % probs)
            self.q = q = validate(vals)
            P = ppd.load_path(q['path_csv'])
            self.bd = build(q, P['x'], P['y'], closed=True)
            self.map_sha = map_sha12(q['map_yaml'])
            self.tfb = Buffer(cache_time=Duration(seconds=10.0))
            # 21 Dec S1: TF on its own thread. With the TF callbacks on the node's own executor, slow ticks (planner
            # + FTG beside AMCL and MPC; the S1 shadow ran without nice) left the TF buffer behind: odom->base_link up
            # to 3.4 s old in the node while the bag shows it at 30 Hz, 11 ms late (PP's pose age p95 0.037 s).
            # 22 Dec S1 (FOLLOW 50 %, pose age up to 2.0 s): spin_thread=True on THIS node does nothing. rclpy.spin(node)
            # moves the whole node to the main executor (Node.executor setter -> remove_node on the TF thread's one),
            # so /tf was still read one message per loop: loop > 33 ms -> a backlog up to its queue, 100 messages =
            # 3.3 s. TF now has its own node + executor; use_global_arguments=False keeps -r __node off it.
            self.tf_node = Node('behavior_driver_tf', use_global_arguments=False, start_parameter_services=False,
                                enable_rosout=False)
            self.tfl = TransformListener(self.tfb, self.tf_node, spin_thread=False)
            self.tf_exec = SingleThreadedExecutor()
            self.tf_exec.add_node(self.tf_node)
            threading.Thread(target=self.spin_tf, daemon=True).start()
            self.C, self.amcl_stamp, self.std = None, None, (None, None)
            self.amcl_pending, self.amcl_age_of = None, AmclAge()
            self.tick_at = None
            self.v, self.v_at, self.mux, self.mux_at = None, None, None, None
            self.scan, self.scan_pose, self.scan_t = None, None, None
            self.state, self.mv_action = None, None
            self.pub = self.create_publisher(AckermannDriveStamped, '/exploration/drive', 10)
            self.st_pub = self.create_publisher(String, '/behavior_driver/status', 10)
            self.plan_pub = self.create_publisher(PathMsg, '/pure_pursuit/plan', 10)     # 26 Dec: auto-resume
            amcl_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                  reliability=ReliabilityPolicy.RELIABLE)       # = pure_pursuit_driver (latched pose)
            self.create_subscription(PoseWithCovarianceStamped, q['amcl_pose_topic'], self.on_amcl, amcl_qos)
            self.create_subscription(Odometry, q['speed_topic'], self.on_speed, 1)      # 22 Dec: newest only, no backlog
            self.create_subscription(String, '/control/status', self.on_status, 1)
            self.create_subscription(LaserScan, q['scan_topic'], self.on_scan, 1)
            self.wz, self.wz_at, self.wz_sum, self.wz_n = None, None, 0.0, 0
            if q['controller'] == 'mpc' and q['yaw_rate_topic'] != q['speed_topic']:   # 22 Dec: gyro for the MPC
                from sensor_msgs.msg import Imu
                self.create_subscription(Imu, q['yaw_rate_topic'], self.on_imu, 50)
            self.create_timer(1.0 / float(q['publish_hz']), self.tick)
            self.get_logger().warn(
                'behavior_driver -> /exploration/drive at %.0f Hz, path %s (%d points, %.2f m), %.2f m/s (%.2f off '
                'the line), lane %.2f m, blocked_action %s, obstacle_action %s, fallback_action %s, AUTO_ACTIVE only; steering left '
                '%.3f / right %.3f rad; FTG fallback when AMCL std > %.2f m / %.0f deg or pose > %.2f s old; map %s '
                '(pgm sha256 %s): map filter + per-side room %s; wall margin %.2f m; steering %.0f %% of the locks; '
                'FTG crawl %.2f m/s; moving objects %s. Not a safety system: the mux gates, the PS4 hold and the '
                'physical cutoff stay in charge.' % (
                    q['publish_hz'], q['path_csv'], P['n'], P['length'], q['speed_mps'], q['v_avoid_mps'],
                    q['lane_width_m'], q['blocked_action'], q['obstacle_action'], q['fallback_action'], q['max_steer_left_rad'],
                    q['max_steer_right_rad'], q['max_xy_std_m'], q['max_yaw_std_deg'], q['max_pose_age_s'],
                    q['map_yaml'] or 'none', self.map_sha or '-',
                    'ON' if q['map_yaml'] else 'OFF (lane_width_m for both sides)', q['wall_margin_m'],
                    100 * q['steer_fraction'], q['ftg_unknown_speed_mps'],
                    ('ON (corridor +-%.2f m, gap %.2f m + %.1f s x v, go %.1f s after clear)' % (
                        q['moving_corridor_half_m'], q['moving_gap_min_m'], q['moving_time_gap_s'],
                        q['moving_clear_s'])) if q['moving'] else 'OFF'))

        def spin_tf(self):
            try:
                self.tf_exec.spin()
            except ExternalShutdownException:
                pass

        def odom_at(self, stamp):
            q = self.q
            try:
                tf = self.tfb.lookup_transform(q['odom_frame'], q['base_frame'], stamp)
            except TransformException:
                return None, None
            return ((tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)),
                    stamp_s(tf.header.stamp))

        def on_amcl(self, msg):
            self.amcl_pending = msg
            self.apply_amcl()

        def apply_amcl(self):
            """the newest AMCL pose; with no odometry TF yet keep it and retry every tick (pure_pursuit_driver):
            otherwise AMCL's one latched start pose is lost until the car moves (NO_POSE at standstill)"""
            msg = self.amcl_pending
            if msg is None:
                return
            o, _ = self.odom_at(Time.from_msg(msg.header.stamp))
            if o is None:
                o, _ = self.odom_at(Time())
            if o is None:
                return
            self.amcl_pending = None
            p = msg.pose.pose
            self.C = ppd.correction((p.position.x, p.position.y, yaw_of(p.orientation)), o)
            self.amcl_stamp = stamp_s(msg.header.stamp)
            c = msg.pose.covariance
            self.std = (math.sqrt(max(c[0], c[7], 0.0)), math.degrees(math.sqrt(max(c[35], 0.0))))

        def on_speed(self, msg):
            self.v, self.v_at = msg.twist.twist.linear.x, time.monotonic()

        def on_imu(self, msg):                      # 22 Dec: as pure_pursuit_driver (mean of the samples per tick)
            self.wz, self.wz_at = msg.angular_velocity.z, time.monotonic()
            self.wz_sum += msg.angular_velocity.z
            self.wz_n += 1

        def on_status(self, msg):
            try:
                self.mux = json.loads(msg.data)
            except ValueError:
                return
            self.mux_at = time.monotonic()

        def map_pose(self, stamp):
            """map pose of base_link at stamp: TF map -> base_link if it exists, else AMCL correction * odometry"""
            q = self.q
            try:
                tf = self.tfb.lookup_transform(q['map_frame'], q['base_frame'], stamp)
                now_s = self.get_clock().now().nanoseconds * 1e-9
                if now_s - stamp_s(tf.header.stamp) <= q['max_pose_age_s'] or stamp != Time():
                    return ((tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)),
                            stamp_s(tf.header.stamp), 'tf')
                # 21 Dec: a map->odom TF that AMCL only refreshes on motion grows old at standstill (S1: pose age up
                # to 3.4 s): use the AMCL correction with the live odometry instead, as pure_pursuit_driver does
            except TransformException:
                pass
            if self.C is None:
                return None, None, 'none'
            o, t = self.odom_at(stamp)
            return (None, None, 'none') if o is None else (ppd.compose(self.C, o), t, 'amcl+odom')

        def on_scan(self, msg):
            pose, _, _ = self.map_pose(Time.from_msg(msg.header.stamp))      # pose at the scan stamp
            if pose is None:
                pose, _, _ = self.map_pose(Time())
            self.scan, self.scan_pose, self.scan_t = msg, pose, stamp_s(msg.header.stamp)

        def tick(self):
            q = self.q
            self.apply_amcl()
            mono = time.monotonic()
            tick_gap = None if self.tick_at is None else mono - self.tick_at
            self.tick_at = mono
            now_s = self.get_clock().now().nanoseconds * 1e-9
            mux_mode = (self.mux or {}).get('mode')
            fresh = self.mux_at is not None and mono - self.mux_at < q['status_ttl_s']
            v = self.v if self.v_at is not None and mono - self.v_at < q['speed_ttl_s'] else 0.0
            pose, pt, src = self.map_pose(Time())
            age = None if pt is None else now_s - pt
            std_xy, std_yaw = self.std if src == 'amcl+odom' else (None, None)
            amcl_age = self.amcl_age_of(self.amcl_stamp if src == 'amcl+odom' else None, v, now_s)
            if self.scan is None:
                return
            wz = self.wz if self.wz_at is not None and mono - self.wz_at < q['yaw_rate_ttl_s'] else None
            if wz is not None and self.wz_n > 0:
                wz = self.wz_sum / self.wz_n
            self.wz_sum, self.wz_n = 0.0, 0
            r = self.bd.step(self.scan, self.scan_t, self.scan_pose, pose, v, now_s, mux_mode, fresh,
                             pose_age=age, std_xy=std_xy, std_yaw_deg=std_yaw, amcl_age=amcl_age, yaw_rate=wz)
            if r['state'] != self.state:
                self.get_logger().warn('state %s -> %s (source %s, planner %s / %s, pose %s)' % (
                    self.state, r['state'], r['source'], r['planner'], r.get('planner_reason'),
                    r['pose_reason'] or 'ok'))
                self.state = r['state']
            if r.get('moving') != self.mv_action:
                if 'moving' in r:
                    self.get_logger().warn('moving %s -> %s (%s, %d moving tracks)' % (
                        self.mv_action, r['moving'], r.get('moving_reason'), r.get('n_moving', 0)))
                self.mv_action = r.get('moving')
            out = AckermannDriveStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            out.drive.speed = float(r['speed'])
            out.drive.steering_angle = float(r['steer'])
            self.pub.publish(out)
            # 26 Dec: the path for the supervisor's auto-resume check. Never while driving (AUTO_ACTIVE): nothing changes there
            if mux_mode != 'AUTO_ACTIVE' and v < 0.05 and way_found(r):
                tp = self.bd.planner.tracker.path       # this scan's path (set by the planner when it found a way)
                pq = plan_in_base((tp['x'], tp['y']), pose)
                if pq is not None:
                    pl = PathMsg()
                    pl.header.stamp = self.get_clock().now().to_msg()
                    pl.header.frame_id = 'base_link'
                    for qx, qy in zip(*pq):
                        ps = PoseStamped()
                        ps.header = pl.header
                        ps.pose.position.x, ps.pose.position.y = float(qx), float(qy)
                        ps.pose.orientation.w = 1.0
                        pl.poses.append(ps)
                    self.plan_pub.publish(pl)
            st = {k: (round(v_, 4) if isinstance(v_, float) else v_) for k, v_ in r.items()}
            st.update(n_boxes=int(self.bd.planner.mem[0].size), n_on_wall=self.bd.planner.n_on_wall,
                      steer_by=self.bd.planner.steer_by, **self.bd.planner.space_info,
                      map_sha12=self.map_sha,
                      pose_source=src, pose_age_s=None if age is None else round(age, 3), mux_mode=mux_mode,
                      mux_fresh=fresh, v_meas=round(v, 3), amcl_age_eff_s=None if amcl_age is None else round(amcl_age, 3),
                      amcl_pending=self.amcl_pending is not None,
                      tick_ms=round(1000.0 * (time.monotonic() - mono), 1),
                      tick_gap_s=None if tick_gap is None else round(tick_gap, 3), std_xy=std_xy, std_yaw_deg=std_yaw, **supervisor_fields(q))
            self.st_pub.publish(String(data=json.dumps(st, default=str)))

    rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.tf_exec.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.try_shutdown()


def unknown_ros_params(argv):
    """25 Dec: names given with -p / --param that this node does not have. ROS 2 ignores them without a word: on 23 Dec
    free_line:=race was passed to a version that did not know it and three runs tested nothing."""
    out = []
    for a, b in zip(argv, argv[1:]):
        if a in ('-p', '--param') and ':=' in b:
            k = b.split(':=', 1)[0].rsplit(':', 1)[-1]
            if k not in DEFAULTS and k != 'use_sim_time' and not k.startswith('qos_overrides.'):
                out.append(k)
    return out


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    if '--replay' in sys.argv:
        i = sys.argv.index('--replay')
        args = sys.argv[i + 1:]
        if len(args) < 2:
            print('usage: behavior_driver.py --replay <run folder> <out dir> [-p key:=value ...]')
            return 2
        sets, rest = {}, args[2:]
        for a, b in zip(rest[::2], rest[1::2]):
            if a != '-p' or ':=' not in b:
                print('replay: expected -p key:=value, got %s %s' % (a, b))
                return 2
            k, v = b.split(':=', 1)
            try:
                if k in DEFAULTS and isinstance(DEFAULTS[k], float):
                    v = float(v)
                elif k in DEFAULTS and isinstance(DEFAULTS[k], int) and not isinstance(DEFAULTS[k], bool):
                    v = int(v)
            except ValueError:
                pass
            sets[k] = v
        replay(args[0], args[1], sets)
        return 0
    pre = sys.argv[1:sys.argv.index('--ros-args')] if '--ros-args' in sys.argv else sys.argv[1:]
    if pre:
        print('behavior_driver.py: unknown argument(s) %s; use --self-test, --replay or --ros-args -p path_csv:=<csv>'
              % ' '.join(pre))
        return 2
    bad = unknown_ros_params(sys.argv[1:])
    if bad:
        print('behavior_driver.py: unknown parameter(s) %s: wrong name, or this branch is older than the command. '
              'Node not started.' % ', '.join(bad))
        return 2
    main_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
