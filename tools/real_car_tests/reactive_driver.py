#!/usr/bin/env python3
"""Reactive driver (Moatasem, 2 Dec; mapping plan option B): wall following (default) or follow-the-gap on /scan ->
/exploration/drive (AckermannDriveStamped) for physical_drive_mux AUTO. Never /drive, /commands/*, TF or the map.

Per tick (publish_hz, default 20 Hz >= the 10 Hz rule for the 250 ms VESC timeout):
1. desired steering from the latest scan:
   wall: a line is fitted (total least squares, one trim pass) to each side's returns (bearing side_min_deg ..
     side_max_deg, |y| <= lane_width_m, x <= fit_x_max_m, base_link frame = rear axle). The lane centre at
     lookahead_m ahead = the middle of both wall lines there, or one wall line shifted by wall_distance_m (follow:
     both | left | right; with both, a side not seen falls back to the other). Pure pursuit to that point:
     delta = atan(wheelbase * 2 y / (L^2 + y^2)).
     adaptive_lane (5 Dec, default false = the above unchanged): while both walls are fitted and within
     ADAPTIVE_PARALLEL_DEG of each other, their perpendicular distance updates a smoothed live lane width
     (exponential, adaptive_lane_alpha per scan); with one wall the offset is half that width instead of
     wall_distance_m (still the fallback until a width has been measured). Only lanes <= 2 x lane_width_m are seen.
   gap: follow-the-gap inside +/- gap_fov_deg: a no-return is NOT free space (unknown = blocked, the mux's rule),
     ranges capped at gap_max_range_m, a bubble of gap_bubble_m around the nearest return is blocked, the widest run
     of beams > gap_min_range_m wins; pure pursuit to its middle beam.
   ftg (6 Dec, Ahmad; default mode stays wall): Ahmad's Follow-the-Gap, ftg_core.ftg_desired() from
     f1tenth_uj_sim tools/behavior/ftg_core.py (vendored copy next to this file, FTG_CORE_SOURCE; edit it there, not
     here). Unknown = blocked; runs of <= ftg_fill_unknown_max silent beams with returns on both sides take the
     nearer neighbour; disparity extender + bubble (ftg_car_radius); widest run > ftg_min_free_m; centre of it; pure
     pursuit from the rear axle to that point (<= ftg_pursuit_max_dist_m). NO_GAP latches like gap mode.
     12 Dec (live run 20261212_140041: 0.13-0.16 rad in the first hairpin, the guard passes from 0.20): try
     ftg_pursuit_max_dist_m 0.6 (0.21 / 0.22 rad at the two stop poses). ftg_wall_push_m (default 0 = off): a
     two-sided push of up to ftg_wall_push_rad away from side walls closer than that distance (cancels when centred
     in a narrow lane). Sim: f1tenth_uj_sim results/ftg-live-20261212.md, tests/behavior/test_ftg_hairpin_20261212.py.
   Then steer_rate_rad_s limits the change of the desired value.
2. the SAME swept-path check the mux runs in AUTO (physical_path_guard.swept_path_guard: body + 8 cm along 0.8 m of
   the arc; a measured return inside = obstacle; no-return rays inside = unknown, > 2 cm unknown width = refused):
   the desired steering first, then candidates steer_step_rad apart within +/- guard_search_rad (nearest first): the
   first full PASS is commanded. None passes: the nearest one without a MEASURED obstacle (only unknowns: the mux
   decides, it latches STOP on it). Every candidate in the whole steering range has a measured obstacle = DEAD_END.
3. clamp to the per-side limits (+ = left): max_steer_left_rad, max_steer_right_rad.
4. speed: 0 unless /control/status says AUTO_ACTIVE (fresh < status_ttl_s); from AUTO_ACTIVE on it ramps at
   accel_mps2 to speed_mps. DEAD_END, WALLS_LOST (wall mode, no wall on either side) or NO_GAP latch speed 0 until
   the mux leaves AUTO_ACTIVE (operator re-arms). A scan older than scan_ttl_s = speed 0 (SCAN_STALE).
Status: /reactive_driver/status (JSON String): mode, mux mode, desired / commanded steer, selection, guard reason,
wall fits, latch.
11 Dec (10 Dec: wall-follower sway ~1 Hz at 1.0 m/s; steering delay chain 0.15-0.35 s; the 20 Hz timer added up to
50 ms between a scan and its command):
  compute_on_scan (default false since 13 Dec; true 11-12 Dec): true = decide and publish in every /scan callback
    (30 Hz); the publish_hz timer stays as a watchdog and publishes only when nothing went out for 1 / publish_hz
    (scans stopped: a command still leaves at least every 0.1 s; SCAN_STALE after scan_ttl_s as before). false =
    the timer-only 20 Hz driver (13 Dec default: on 12 Dec 30 decisions/s with the 9-candidate guard search, 30-60 ms
    each, gave guard deadline stops, DRIVE_REQUEST_STALE and an EKF stuck at 4-5 Hz).
    Latches, ramp and TTLs are time-based and unchanged; mode gap (and ftg) take the same path.
  steer_delay_s (default 0.0 = off): before deciding, the scan is moved into the frame of the car v x delay ahead
    along its current curvature (v = the last commanded speed, curvature = tan(last commanded steer) / wheelbase);
    the steering is decided on that scan. The swept-path check still runs on the REAL scan (the mux's view).
  steer_damping (default 0.0 = off): first-order filter (time constant, s) on the steering after the rate limit;
    a ramp input lags by exactly steer_damping, a step reaches 63 % after it.
  Sim (oval R 1.2, lane 1.1, 1.0 m/s, lookahead 0.8, steering 0.35 s late): no compensation DEAD_END both ways;
  steer_delay_s 0.25 max |offset| 0.099 m; damping 0.05 / 0.10 alone still DEAD_END (it adds lag, 0.05 / 0.10 s).
  Measured (steer_delay.py, 10 Dec): driver command -> yaw 0.19 s (151120, reactive) / 0.26 s (155250, PP).

  python3 reactive_driver.py [--ros-args -p mode:=gap -p speed_mps:=0.3 ...]       node (with the AUTO stack)
  python3 reactive_driver.py --replay <run folder> [--out DIR] [--mode wall|gap|ftg]  what it would have commanded on a
                                                                                   recorded run (offline, no ROS graph)
      counted scans = teleop moving (/manual/drive) or recorded AUTO_ACTIVE (/control/status); driver_replay_grid.py
      runs many parameter sets on many runs and tabulates WALLS_LOST / far-wall fits per set
  python3 reactive_driver.py --self-test                                           synthetic scans + closed-loop laps
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
GUARD_SRC = REPO / 'src' / 'f1tenth_bringup' / 'scripts'
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(GUARD_SRC))
from physical_path_guard import LIDAR_X_M, WHEELBASE_M, swept_path_guard  # noqa: E402  (the mux's own check)
import ftg_core  # noqa: E402  (mode ftg; vendored from f1tenth_uj_sim, see FTG_CORE_SOURCE)

MEASURED = 'MEASURED_OBSTACLE_IN_SWEPT_PATH'
# Values given by Moatasem (2 Dec): speed 0.3, per-side limits 0.349 / 0.315 (T3 table ends), lane 1.0-1.2 m (1.1).
# accel_mps2 = vehicle_params runner.ramp_accel_mps2; steer_rate_rad_s = ps4_teleop.yaml steer_rate_rad_s.
# The rest are this driver's own starting values (tuned on synthetic tracks; first real check = --replay).
DEFAULTS = dict(
    mode='wall', follow='both', speed_mps=0.3, accel_mps2=0.5,
    max_steer_left_rad=0.349, max_steer_right_rad=0.315,
    lane_width_m=1.1, wall_distance_m=0.55, lookahead_m=0.8,
    side_min_deg=20.0, side_max_deg=110.0, fit_x_max_m=1.4, min_wall_points=12, side_wall_max_angle_deg=60.0,
    adaptive_lane=False, adaptive_lane_alpha=0.2,
    lookahead_gain_s=0.0, lookahead_v0_mps=0.5, lookahead_max_m=1.6,
    gap_fov_deg=90.0, gap_max_range_m=3.0, gap_min_range_m=1.2, gap_bubble_m=0.30,
    steer_rate_rad_s=4.0, guard_search_rad=0.10, steer_step_rad=0.025,
    compute_on_scan=False, steer_delay_s=0.0, steer_damping=0.0,
    publish_hz=20.0, status_ttl_s=0.5, scan_ttl_s=0.25,
    ftg_fov_deg=180.0, ftg_max_range_m=10.0, ftg_smooth_n=5, ftg_fill_unknown_max=6, ftg_car_radius_m=0.25,
    ftg_min_free_m=1.0, ftg_disparity_threshold_m=0.3, ftg_disparity_half_width_m=0.25, ftg_pursuit_max_dist_m=1.2, ftg_unknown_speed_mps=0.0,
    ftg_wall_push_m=0.0, ftg_wall_push_rad=0.35, ftg_aim_deep_frac=0.0,
)
# mode ftg: the vendored ftg_core.py is a byte-identical copy of this commit of Ahmad's sim branch (checked by
# f1tenth_uj_sim tests/behavior/test_car_contract.py). Change it there first, then copy it here and update this line.
FTG_CORE_SOURCE = 'EngZaq/f1tenth_uj_sim behavior/ahmad tools/behavior/ftg_core.py sha256 63644c2bb0a1'
LATCHING = ('DEAD_END', 'WALLS_LOST', 'NO_GAP')
ADAPTIVE_PARALLEL_DEG = 10.0   # adaptive_lane: both wall fits within this of each other -> a lane-width sample
ADAPTIVE_MIN_WIDTH_M = 0.4
SPEED_CEILING = 1.5      # = mux MAX_SPEED_CEILING; the mux cap is the real limit
STEER_CEILING = 0.40     # = mux MAX_STEER_CEILING


def validate(p):
    """Parameter dict -> SimpleNamespace; ValueError naming the bad one."""
    q = dict(DEFAULTS)
    q.update(p)
    if q['mode'] not in ('wall', 'gap', 'ftg'):
        raise ValueError('mode must be wall, gap or ftg, got %r' % q['mode'])
    if q['follow'] not in ('both', 'left', 'right'):
        raise ValueError('follow must be both, left or right, got %r' % q['follow'])
    for k, lo, hi in (('speed_mps', 0.0, SPEED_CEILING), ('max_steer_left_rad', 0.0, STEER_CEILING),
                      ('max_steer_right_rad', 0.0, STEER_CEILING), ('lane_width_m', 0.4, 3.0),
                      ('wall_distance_m', 0.15, 1.5), ('lookahead_m', 0.3, 3.0), ('accel_mps2', 0.05, 3.0),
                      ('steer_rate_rad_s', 0.1, 10.0), ('guard_search_rad', 0.0, 0.4), ('steer_step_rad', 0.005, 0.1),
                      ('publish_hz', 10.0, 50.0), ('gap_bubble_m', 0.0, 1.0),
                      ('side_wall_max_angle_deg', 30.0, 85.0), ('adaptive_lane_alpha', 0.0, 1.0)):
        v = float(q[k])
        if not (math.isfinite(v) and lo < v <= hi) and not (k == 'guard_search_rad' and v == 0.0):
            raise ValueError('%s %r outside (%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    for k, lo, hi in (('ftg_fov_deg', 30.0, 270.0), ('ftg_max_range_m', 1.0, 30.0), ('ftg_car_radius_m', 0.05, 1.0),
                      ('ftg_min_free_m', 0.3, 5.0), ('ftg_disparity_threshold_m', -1e-9, 2.0),
                      ('ftg_disparity_half_width_m', 0.05, 1.0), ('ftg_pursuit_max_dist_m', 0.3, 3.0)):
        v = float(q[k])
        if not (math.isfinite(v) and lo < v <= hi):
            raise ValueError('%s %r outside (%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    v = float(q['ftg_wall_push_m'])                                  # 12 Dec: 0 = off; else (0.3, 2.0] m
    if not (math.isfinite(v) and (v == 0.0 or 0.3 < v <= 2.0)):
        raise ValueError('ftg_wall_push_m %r: 0 (off) or in (0.3, 2.0]' % (q['ftg_wall_push_m'],))
    q['ftg_wall_push_m'] = v
    v = float(q['ftg_wall_push_rad'])
    if not (math.isfinite(v) and 0.0 < v <= 0.5):            # the result is clamped to the steering caps anyway
        raise ValueError('ftg_wall_push_rad %r outside (0, 0.5]' % (q['ftg_wall_push_rad'],))
    q['ftg_wall_push_rad'] = v
    v = float(q['ftg_aim_deep_frac'])                                # 15 Dec: 0 = off; else (0.3, 0.95]
    if not (math.isfinite(v) and (v == 0.0 or 0.3 < v <= 0.95)):
        raise ValueError('ftg_aim_deep_frac %r: 0 (off) or in (0.3, 0.95]' % (q['ftg_aim_deep_frac'],))
    q['ftg_aim_deep_frac'] = v
    for k, lo, hi in (('ftg_smooth_n', 1, 15), ('ftg_fill_unknown_max', 0, 30)):
        if isinstance(q[k], bool) or int(q[k]) != q[k] or not lo <= int(q[k]) <= hi:
            raise ValueError('%s %r must be an integer in [%d, %d]' % (k, q[k], lo, hi))
        q[k] = int(q[k])
    # 10 Dec (Moatasem, review of the FTG branch): mode ftg only - when the swept-path check finds no full PASS and
    # only unknown (silent) beams block the path (selection UNKNOWN_ONLY), the driver itself caps the speed here
    # (default 0 = stop; the mux would latch STOP on it anyway). Wall / gap modes ignore it.
    v = float(q['ftg_unknown_speed_mps'])
    if not (math.isfinite(v) and 0.0 <= v <= q['speed_mps']):
        raise ValueError('ftg_unknown_speed_mps %r outside [0, speed_mps %.2f]' % (q['ftg_unknown_speed_mps'], q['speed_mps']))
    q['ftg_unknown_speed_mps'] = v
    if not isinstance(q['adaptive_lane'], bool):
        raise ValueError('adaptive_lane must be true or false, got %r' % (q['adaptive_lane'],))
    if not isinstance(q['compute_on_scan'], bool):
        raise ValueError('compute_on_scan must be true or false, got %r' % (q['compute_on_scan'],))
    for k, hi in (('steer_delay_s', 0.6), ('steer_damping', 1.0)):          # 11 Dec, 0 = off
        v = float(q[k])
        if not (math.isfinite(v) and 0.0 <= v <= hi):
            raise ValueError('%s %r outside [0, %g]' % (k, q[k], hi))
        q[k] = v
    # 10 Dec (opt-in, default gain 0 = the fixed lookahead_m exactly as before): wall-mode lookahead grows with the
    # driver's own commanded speed: L = min(lookahead_max_m, lookahead_m + lookahead_gain_s * max(0, v - lookahead_v0_mps))
    for k, lo, hi in (('lookahead_gain_s', 0.0, 3.0), ('lookahead_v0_mps', 0.0, SPEED_CEILING),
                      ('lookahead_max_m', 0.3, 3.0)):
        v = float(q[k])
        if not (math.isfinite(v) and lo <= v <= hi):
            raise ValueError('%s %r outside [%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    if q['lookahead_gain_s'] > 0 and q['lookahead_max_m'] < q['lookahead_m']:
        raise ValueError('lookahead_max_m %.2f < lookahead_m %.2f' % (q['lookahead_max_m'], q['lookahead_m']))
    if q['wall_distance_m'] > q['lane_width_m']:
        raise ValueError('wall_distance_m %.2f > lane_width_m %.2f' % (q['wall_distance_m'], q['lane_width_m']))
    return SimpleNamespace(**q)


# ---------------------------------------------------------------- scan helpers (pure)

def scan_arrays(scan):
    """-> (angles rad, ranges with every invalid return = inf). Valid = finite, > range_min, <= range_max."""
    r = np.asarray(scan.ranges, dtype=np.float64)
    a = float(scan.angle_min) + float(scan.angle_increment) * np.arange(r.size)
    ok = np.isfinite(r) & (r > float(scan.range_min)) & (r <= float(scan.range_max)) & (r > 0.0)
    return a, np.where(ok, r, np.inf)


def fit_wall(x, y, p):
    """Total least squares line through (x, y), one trim pass (|residual| > 8 cm dropped). -> dict or None.
    y_at(L) = the wall's y at x = L; angle = wall direction (forward-pointing), deg."""
    if x.size < p.min_wall_points:
        return None
    for _ in range(2):
        cx, cy = float(np.mean(x)), float(np.mean(y))
        cov = np.cov(np.vstack([x - cx, y - cy]))
        w, v = np.linalg.eigh(cov)
        dx, dy = float(v[0, 1]), float(v[1, 1])           # principal direction
        if dx < 0:
            dx, dy = -dx, -dy
        res = np.abs((x - cx) * (-dy) + (y - cy) * dx)
        keep = res <= 0.08
        if keep.all() or keep.sum() < p.min_wall_points:
            break
        x, y = x[keep], y[keep]
    if dx < math.cos(math.radians(p.side_wall_max_angle_deg)):   # wall more than this (default 60 deg) off the car
        return None                                                # axis: not a side wall
    return dict(cx=cx, cy=cy, dx=dx, dy=dy, n=int(x.size), angle_deg=math.degrees(math.atan2(dy, dx)),
                rms=float(np.sqrt(np.mean(res[keep] ** 2))) if keep.any() else 0.0)


def wall_y_at(w, L):
    return w['cy'] + (L - w['cx']) * w['dy'] / w['dx']


def pursuit_steer(x, y):
    """Rear-axle pure pursuit to (x, y) in base_link: curvature 2y / d^2."""
    d2 = x * x + y * y
    return math.atan(WHEELBASE_M * 2.0 * y / d2) if d2 > 1e-6 else 0.0


def lane_width_sample(walls, L, p):
    """Perpendicular distance between the left and right wall fits (m), or None: one missing, not parallel within
    ADAPTIVE_PARALLEL_DEG, or outside ADAPTIVE_MIN_WIDTH_M .. 2 x lane_width_m."""
    lw, rw = walls['left'], walls['right']
    if lw is None or rw is None or abs(lw['angle_deg'] - rw['angle_deg']) > ADAPTIVE_PARALLEL_DEG:
        return None
    w = (wall_y_at(lw, L) - wall_y_at(rw, L)) * 0.5 * (lw['dx'] + rw['dx'])    # vertical gap x cos(wall angle)
    return w if ADAPTIVE_MIN_WIDTH_M <= w <= 2.0 * p.lane_width_m else None


def wall_desired(a, r, p, half_width=None):
    """-> (desired steer or None, info). Points in base_link (laser at x = LIDAR_X_M, yaw 0). half_width: the
    single-wall offset (adaptive_lane), None = wall_distance_m. info['width_sample'] = this scan's lane width."""
    fin = np.isfinite(r)
    rf = np.where(fin, r, 0.0)
    xs, ys = LIDAR_X_M + rf * np.cos(a), rf * np.sin(a)
    deg = np.degrees(a)
    walls = {}
    for side, s in (('left', 1.0), ('right', -1.0)):
        m = fin & (s * deg >= p.side_min_deg) & (s * deg <= p.side_max_deg) & (s * ys > 0.05) & \
            (s * ys <= p.lane_width_m) & (xs <= p.fit_x_max_m) & (xs >= -0.2)
        walls[side] = fit_wall(xs[m], ys[m], p)
    L = p.lookahead_m
    use = [s for s in ('left', 'right') if walls[s] is not None and p.follow in ('both', s)]
    if p.follow != 'both' and not use:
        use = [s for s in ('left', 'right') if walls[s] is not None]      # the followed side lost: the other one
    info = dict(left=None if walls['left'] is None else dict(n=walls['left']['n'], y_L=round(wall_y_at(walls['left'], L), 3),
                                                            angle_deg=round(walls['left']['angle_deg'], 1)),
                right=None if walls['right'] is None else dict(n=walls['right']['n'],
                                                              y_L=round(wall_y_at(walls['right'], L), 3),
                                                              angle_deg=round(walls['right']['angle_deg'], 1)))
    info['width_sample'] = lane_width_sample(walls, L, p)
    if not use:
        return None, dict(info, reason='WALLS_LOST')
    if len(use) == 2:
        yc = 0.5 * (wall_y_at(walls['left'], L) + wall_y_at(walls['right'], L))
        how = 'both'
    else:
        s = use[0]
        w = walls[s]
        off = p.wall_distance_m if half_width is None else half_width
        yc = wall_y_at(w, L) - (1.0 if s == 'left' else -1.0) * off / w['dx']
        how = s
        info['offset_m'] = round(off, 3)
    info.update(reason='WALL_' + how.upper(), target_y=round(yc, 3))
    return pursuit_steer(L, yc), info


def gap_desired(a, r, p):
    """Follow-the-gap. Unknown (inf) = blocked. -> (desired steer or None, info)."""
    m = np.abs(a) <= math.radians(p.gap_fov_deg)
    aa, rr = a[m], np.where(np.isfinite(r[m]), np.minimum(r[m], p.gap_max_range_m), 0.0)
    if aa.size < 10 or not (rr > 0).any():
        return None, dict(reason='NO_GAP')
    known = np.where(rr > 0)[0]
    i0 = int(known[np.argmin(rr[known])])
    d0 = float(rr[i0])
    if d0 > 1e-3 and p.gap_bubble_m > 0:
        half = math.asin(min(1.0, p.gap_bubble_m / d0)) if d0 > p.gap_bubble_m else math.pi
        rr = np.where(np.abs(aa - aa[i0]) <= half, 0.0, rr)
    free = rr > p.gap_min_range_m
    best, cur = None, None
    for i, f in enumerate(free):
        if f and cur is None:
            cur = i
        if (not f or i == free.size - 1) and cur is not None:
            end = i if f else i - 1
            if best is None or end - cur > best[1] - best[0]:
                best = (cur, end)
            cur = None
    if best is None:
        return None, dict(reason='NO_GAP', nearest_m=round(d0, 3))
    k = (best[0] + best[1]) // 2
    tr = min(float(rr[k]), p.lookahead_m * 1.5)
    x, y = LIDAR_X_M + tr * math.cos(aa[k]), tr * math.sin(aa[k])
    return pursuit_steer(x, y), dict(reason='GAP', gap_deg=[round(math.degrees(aa[best[0]]), 1),
                                                          round(math.degrees(aa[best[1]]), 1)],
                                     target_deg=round(math.degrees(aa[k]), 1), nearest_m=round(d0, 3))


def arc_motion(v, steer, tau):
    """rear-axle motion over tau s at speed v on the curvature tan(steer) / wheelbase -> (dx, dy, dth) base frame"""
    ds = v * tau
    k = math.tan(steer) / WHEELBASE_M
    dth = k * ds
    if abs(k) < 1e-6:
        return ds, 0.0, dth
    return math.sin(dth) / k, (1.0 - math.cos(dth)) / k, dth


def project_scan(a, r, motion, grid=None, fill_max=3):
    """11 Dec steer_delay_s: (angles, ranges) of the laser -> the same returns seen from the car moved by motion
    (dx, dy, dth, base frame). grid None -> per-return arrays (any order; wall mode fits points). grid = (angle_min,
    increment, n) -> re-binned to the beam grid (nearest return per beam, no return = inf; runs of <= fill_max empty
    beams between two returns interpolated: moving toward a wall spreads its returns over more beams)."""
    dx, dy, dth = motion
    fin = np.isfinite(r)
    rf = np.where(fin, r, 0.0)
    px, py = LIDAR_X_M + rf * np.cos(a) - dx, rf * np.sin(a) - dy
    c, s_ = math.cos(dth), math.sin(dth)
    qx, qy = c * px + s_ * py - LIDAR_X_M, -s_ * px + c * py
    a2 = np.where(fin, np.arctan2(qy, qx), a)
    r2 = np.where(fin, np.hypot(qx, qy), np.inf)
    if grid is None:
        return a2, r2
    a0, inc, n = grid
    idx = np.round(np.mod(a2[fin] - a0, 2 * math.pi) / inc).astype(int)
    keep = idx < n
    out = np.full(n, np.inf)
    np.minimum.at(out, idx[keep], r2[fin][keep])
    if fill_max > 0:
        f = np.isfinite(out)
        i = 0
        while i < n:
            if f[i]:
                i += 1
                continue
            j = i
            while j < n and not f[j]:
                j += 1
            if 0 < i and j < n and j - i <= fill_max:
                out[i:j] = np.interp(np.arange(i, j), [i - 1, j], [out[i - 1], out[j]])
            i = j
    return a0 + inc * np.arange(n), out


def ftg_params(p):
    """Driver parameters -> ftg_core.FtgParams for the car (unknown = blocked, pursuit steering from the rear axle).
    max_steer = the larger side; the driver's per-side clamp applies afterwards. Speed fields are unused here."""
    return ftg_core.FtgParams(
        fov_deg=p.ftg_fov_deg, max_range=p.ftg_max_range_m, smooth_n=p.ftg_smooth_n, car_radius=p.ftg_car_radius_m,
        min_free=p.ftg_min_free_m, aim_mode='centre', max_steer=max(p.max_steer_left_rad, p.max_steer_right_rad),
        disparity_threshold=p.ftg_disparity_threshold_m, disparity_half_width=p.ftg_disparity_half_width_m,
        no_return_free=False, fill_unknown_max=p.ftg_fill_unknown_max, steer_mode='pursuit', lidar_x=LIDAR_X_M,
        wheelbase=WHEELBASE_M, pursuit_max_dist=p.ftg_pursuit_max_dist_m,
        wall_push_dist=p.ftg_wall_push_m, wall_push_gain=p.ftg_wall_push_rad,
        aim_deep_frac=p.ftg_aim_deep_frac)


def ftg_mode_desired(a, r, p):
    """mode ftg: Ahmad's Follow-the-Gap (ftg_core.ftg_desired). -> (desired steer or None, info); None = NO_GAP."""
    return ftg_core.ftg_desired(a, r, ftg_params(p))


def clamp(d, p):
    return max(-p.max_steer_right_rad, min(p.max_steer_left_rad, d))


def candidates(d0, p, full=False):
    """Steering values to check, nearest to d0 first: within +/- guard_search_rad, or the whole range (full)."""
    lo, hi = -p.max_steer_right_rad, p.max_steer_left_rad
    n = int(math.floor((hi - lo) / p.steer_step_rad + 1e-9))
    grid = [lo + i * p.steer_step_rad for i in range(n + 1)] + [hi]
    near = [g for g in grid if full or abs(g - d0) <= p.guard_search_rad + 1e-9]
    near = sorted(set(round(g, 6) for g in near) - {round(d0, 6)}, key=lambda g: (abs(g - d0), g))
    return [d0] + near


def select(scan, speed, d0, p, guard=swept_path_guard):
    """Guard-aware steering choice. -> (steer, selection, guard result of the chosen steer, checks made)."""
    tried, first_unknown = set(), None
    checks = 0
    for full in (False, True):
        for d in candidates(d0, p, full):
            if round(d, 6) in tried:
                continue
            tried.add(round(d, 6))
            g = guard(scan, speed, d)
            checks += 1
            if g.get('ready'):
                return d, ('GUARD_PASS' if abs(d - d0) < 1e-9 else 'GUARD_PASS_SHIFTED'), g, checks
            if first_unknown is None and g.get('reason') != MEASURED and 'nearest_obstacle_m' in g \
                    and g.get('relevant_ray_count') is not None:
                first_unknown = (d, g)
        if first_unknown is not None:
            return first_unknown[0], 'UNKNOWN_ONLY', first_unknown[1], checks
    g0 = guard(scan, speed, d0)
    return d0, 'DEAD_END', g0, checks + 1


class Driver:
    """The decision logic without ROS (node, replay and self-test use the same object)."""

    def __init__(self, params):
        self.p = validate(params)
        self.prev = 0.0
        self.prev_t = None
        self.latch = None
        self.active_since = None
        self.lane_est = None          # adaptive_lane: smoothed live lane width (m), None until both walls seen
        self.v_cmd = 0.0              # last commanded speed (lookahead_gain_s, steer_delay_s)
        self.steer_cmd = 0.0          # 11 Dec: last commanded steer (steer_delay_s curvature)
        self.damped = None            # 11 Dec: steer_damping filter state
        self.unknown_t = None         # mode ftg: last time the path held only unknowns (ftg_unknown_speed_mps)

    def lookahead(self):
        """wall-mode lookahead for this tick: lookahead_m, or with lookahead_gain_s > 0 the speed-dependent one"""
        p = self.p
        if p.lookahead_gain_s <= 0:
            return p.lookahead_m
        return min(p.lookahead_max_m, p.lookahead_m + p.lookahead_gain_s * max(0.0, self.v_cmd - p.lookahead_v0_mps))

    def decide(self, scan, now, mux_mode=None, mux_fresh=True):
        p = self.p
        a, r = scan_arrays(scan)
        proj = None
        if p.steer_delay_s > 0 and self.v_cmd > 0:          # 11 Dec: decide where the car will be when it steers
            proj = arc_motion(self.v_cmd, self.steer_cmd, p.steer_delay_s)
            a, r = project_scan(a, r, proj, None if p.mode == 'wall' else (a[0], float(scan.angle_increment), a.size))
        if p.mode == 'wall':
            half = 0.5 * self.lane_est if p.adaptive_lane and self.lane_est is not None else None
            pw = p if p.lookahead_gain_s <= 0 else SimpleNamespace(**dict(vars(p), lookahead_m=self.lookahead()))
            d_raw, info = wall_desired(a, r, pw, half)
            if p.lookahead_gain_s > 0:
                info['lookahead_m'] = round(pw.lookahead_m, 3)
            ws = info.get('width_sample')
            if p.adaptive_lane and ws is not None:
                self.lane_est = ws if self.lane_est is None else \
                    (1.0 - p.adaptive_lane_alpha) * self.lane_est + p.adaptive_lane_alpha * ws
            if p.adaptive_lane:
                info['lane_est'] = None if self.lane_est is None else round(self.lane_est, 3)
        elif p.mode == 'ftg':
            d_raw, info = ftg_mode_desired(a, r, p)
        else:
            d_raw, info = gap_desired(a, r, p)
        dt = 0.0 if self.prev_t is None else max(0.0, now - self.prev_t)
        self.prev_t = now
        stop = info['reason'] if d_raw is None else None
        d_raw = self.prev if d_raw is None else d_raw
        step = p.steer_rate_rad_s * dt if dt > 0 else float('inf')
        d0 = clamp(self.prev + max(-step, min(step, d_raw - self.prev)), p)
        dsel = d0
        if p.steer_damping > 0:                              # 11 Dec: first-order filter after the rate limit
            self.damped = d0 if (self.damped is None or dt <= 0) else \
                self.damped + (d0 - self.damped) * dt / (p.steer_damping + dt)
            dsel = clamp(self.damped, p)
        steer, sel, g, checks = select(scan, p.speed_mps, dsel, p)
        steer = clamp(steer, p)
        if sel == 'DEAD_END':
            stop = 'DEAD_END'
        self.prev = d0
        active = mux_fresh and mux_mode == 'AUTO_ACTIVE'
        if not active:
            self.latch, self.active_since = None, None
        elif self.active_since is None:
            self.active_since = now
        if active and stop in LATCHING and self.latch is None:
            self.latch = stop
        if not active or self.latch:
            speed = 0.0
        else:
            speed = min(p.speed_mps, p.accel_mps2 * (now - self.active_since))
            if p.mode == 'ftg':
                if sel == 'UNKNOWN_ONLY':
                    self.unknown_t = now
                if self.unknown_t is not None:     # capped while unknown, then the normal ramp from the cap
                    speed = min(speed, p.ftg_unknown_speed_mps + p.accel_mps2 * max(0.0, now - self.unknown_t))
        if not active:
            self.unknown_t = None
        self.v_cmd = speed
        self.steer_cmd = steer
        if proj is not None:
            info['projected'] = [round(proj[0], 3), round(proj[1], 3), round(proj[2], 4)]
        if p.steer_damping > 0:
            info['damped'] = round(dsel, 4)
        return dict(speed=speed, steer=steer, desired=d0, raw=d_raw, selection=sel, stop=stop, latch=self.latch,
                    guard=g.get('reason'), guard_checks=checks, info=info, active=active)


# ---------------------------------------------------------------- synthetic world (self-test)

def raycast(segs, pose, n=1440, fov=(-135.75, 134.25), rmax=30.0):
    """LaserScan-like object for a laser at base pose (x, y, yaw) + LIDAR_X_M, walls = segments (M, 4)."""
    x, y, th = pose
    ox, oy = x + LIDAR_X_M * math.cos(th), y + LIDAR_X_M * math.sin(th)
    inc = 2.0 * math.pi / n
    ang = -math.pi + inc * np.arange(n)
    dx, dy = np.cos(th + ang)[:, None], np.sin(th + ang)[:, None]
    P, E = segs[:, :2], segs[:, 2:] - segs[:, :2]
    wx, wy = P[:, 0] - ox, P[:, 1] - oy
    den = dx * E[:, 1] - dy * E[:, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (wx * E[:, 1] - wy * E[:, 0]) / den
        u = (wx * dy - wy * dx) / den
    hit = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
    r = np.where(hit, t, np.inf).min(axis=1, initial=np.inf)
    deg = np.degrees(ang)
    r[(deg < fov[0]) | (deg > fov[1]) | (r > rmax)] = np.inf
    return SimpleNamespace(angle_min=-math.pi, angle_increment=inc, range_min=0.0, range_max=100.0,
                           ranges=r.tolist())


def arc(cx, cy, R, a0, a1, step_deg=5.0):
    n = max(2, int(abs(math.degrees(a1 - a0)) / step_deg) + 1)
    t = np.linspace(a0, a1, n)
    return list(zip(cx + R * np.cos(t), cy + R * np.sin(t)))


def poly(points):
    return [(points[i][0], points[i][1], points[i + 1][0], points[i + 1][1]) for i in range(len(points) - 1)]


def oval(S=3.0, R=1.2, W=1.1, open_outer_bend=False):
    """Counter-clockwise oval: bottom straight y=0 (x 0..S, +x), left turns around (S, R) and (0, R).
    open_outer_bend: no outer wall in the second bend (around (0, R)): only the inner wall is seen there.
    -> (segments, centreline offset function)."""
    segs = []
    for off in (-W / 2, W / 2):                    # outer (-), inner (+) relative to the centreline, left = inside
        Rr = R - off
        pts = [(0.0, off), (S, off)] + arc(S, R, Rr, -math.pi / 2, math.pi / 2)[1:] + [(0.0, 2 * R - off)]
        if not (open_outer_bend and off < 0):
            pts += arc(0.0, R, Rr, math.pi / 2, 1.5 * math.pi)[1:]
        segs += poly(pts)

    def offset(x, y):
        if 0.0 <= x <= S:
            return R - abs(y - R)                  # + = inside (left of travel)
        cx = S if x > S else 0.0
        return R - math.hypot(x - cx, y - R)       # + = inside (left of travel)
    return np.array(segs), offset


def simulate(drv, segs, offset, pose, laps_m, v=0.3, dt=0.05, mirror=False, delay_steps=0):
    """Kinematic bicycle (rear axle), mux always AUTO_ACTIVE; the steering acts delay_steps ticks late (scan age +
    driver / mux / converter ticks + servo). -> (max |offset|, path m, stop or None, last output)."""
    x, y, th = pose
    s, worst, t = 0.0, 0.0, 0.0
    pending = [0.0] * delay_steps
    while s < laps_m:
        sc = raycast(segs, (x, y, th))
        if mirror:                                  # mirrored world: reverse the beam order (left <-> right)
            r = sc.ranges
            sc.ranges = [r[0]] + r[:0:-1]
        out = drv.decide(sc, t, 'AUTO_ACTIVE')
        if out['latch']:
            return worst, s, out['latch'], out
        d = -out['steer'] if mirror else out['steer']
        if delay_steps:
            pending.append(d)
            d = pending.pop(0)
        vv = out['speed']
        x += vv * math.cos(th) * dt
        y += vv * math.sin(th) * dt
        th += vv / WHEELBASE_M * math.tan(d) * dt
        s += vv * dt
        t += dt
        worst = max(worst, abs(offset(x, y)))
    return worst, s, None, out


def self_test():
    import params as vp
    pv = vp.load()
    assert abs(float(vp.get(pv, 'vehicle.wheelbase_m')) - WHEELBASE_M) < 1e-9, 'guard wheelbase != vehicle_params'
    assert abs(float(vp.get(pv, 'lidar.x_m')) - LIDAR_X_M) < 1e-9, 'guard laser x != vehicle_params'
    p0 = validate({})
    assert (p0.max_steer_left_rad, p0.max_steer_right_rad, p0.speed_mps) == (0.349, 0.315, 0.3)
    for bad in (dict(mode='x'), dict(follow='up'), dict(speed_mps=0.0), dict(max_steer_left_rad=0.41),
                dict(wall_distance_m=1.2, lane_width_m=1.1), dict(publish_hz=5.0)):
        try:
            validate(bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % bad)
    assert abs(clamp(0.5, p0) - 0.349) < 1e-12 and abs(clamp(-0.5, p0) + 0.315) < 1e-12
    rows = []
    # side_wall_max_angle_deg (5 Dec): default 60 = the old fixed limit; 30 < v <= 85
    assert p0.side_wall_max_angle_deg == 60.0
    for bad in (30.0, 85.5, 90.0, float('nan')):
        try:
            validate(dict(side_wall_max_angle_deg=bad))
        except ValueError:
            continue
        raise AssertionError('side_wall_max_angle_deg %r accepted' % bad)
    assert validate(dict(side_wall_max_angle_deg=75)).side_wall_max_angle_deg == 75.0
    tt = np.linspace(0.0, 1.0, 40)
    for ang, lim, ok in ((55.0, 60.0, True), (62.0, 60.0, False), (62.0, 75.0, True), (74.0, 75.0, True),
                         (77.0, 75.0, False)):
        a_ = math.radians(ang)                       # 144421 inner corner: a wall 60.2-62.3 deg off the axis
        w_ = fit_wall(0.3 + tt * math.cos(a_), 0.4 + tt * math.sin(a_), validate(dict(side_wall_max_angle_deg=lim)))
        assert (w_ is not None) == ok, (ang, lim, w_)
        assert w_ is None or abs(w_['angle_deg'] - ang) < 0.5, (ang, w_)
    rows.append('side-wall limit: 55 deg wall fitted at 60, 62 deg refused at 60 / fitted at 75, 77 refused at 75')
    c = candidates(0.0, p0)
    assert c[0] == 0.0 and all(abs(x) <= 0.1 + 1e-9 for x in c) and len(c) == 9, c
    cf = candidates(0.0, p0, full=True)
    assert min(cf) == -0.315 and max(cf) == 0.349, (min(cf), max(cf))

    W = 1.1
    corr = np.array(poly([(-2.0, W / 2), (10.0, W / 2)]) + poly([(-2.0, -W / 2), (10.0, -W / 2)]) +
                    poly([(10.0, -W / 2), (10.0, W / 2)]))      # far end wall 9.8 m ahead (a hall wall)
    for mode in ('wall', 'gap'):
        d = Driver(dict(mode=mode))
        o = d.decide(raycast(corr, (0.0, 0.0, 0.0)), 0.0, 'AUTO_ACTIVE')
        assert abs(o['steer']) < 0.03 and o['selection'] == 'GUARD_PASS' and o['stop'] is None, (mode, o)
        rows.append('%s straight centred %+.3f' % (mode, o['steer']))
    d = Driver({})
    o = d.decide(raycast(corr, (0.0, -0.2, 0.0)), 0.0, 'AUTO_ACTIVE')     # 0.2 m right of centre -> steer left
    assert o['steer'] > 0.05, o
    d = Driver({})
    o = d.decide(raycast(corr, (0.0, 0.0, math.radians(10))), 0.0, 'AUTO_ACTIVE')   # pointing left -> steer right
    assert o['steer'] < -0.05, o
    d = Driver(dict(follow='left'))
    o = d.decide(raycast(corr, (0.0, 0.0, 0.0)), 0.0, 'AUTO_ACTIVE')
    assert abs(o['steer']) < 0.03 and o['info']['reason'] == 'WALL_LEFT', o
    # corners: oval R 1.2, car at the start of the left arc
    segs, off = oval()
    for mode in ('wall', 'gap'):
        o = Driver(dict(mode=mode)).decide(raycast(segs, (3.2, 0.0, 0.1)), 0.0, 'AUTO_ACTIVE')
        assert o['steer'] > 0.08, (mode, o)
        mo = raycast(segs, (3.2, 0.0, 0.1))
        mo.ranges = [mo.ranges[0]] + mo.ranges[:0:-1]                 # mirrored = right corner
        o = Driver(dict(mode=mode)).decide(mo, 0.0, 'AUTO_ACTIVE')
        assert o['steer'] < -0.08, (mode, o)
        rows.append('%s corner R1.2 entry: left %+.3f / right (mirror) %+.3f' % (
            mode, Driver(dict(mode=mode)).decide(raycast(segs, (3.2, 0.0, 0.1)), 0.0, 'AUTO_ACTIVE')['steer'],
            o['steer']))
    # dead end: wall across the corridor 0.9 m ahead of the laser -> stop, latched while AUTO_ACTIVE
    dead = np.vstack([corr, np.array(poly([(LIDAR_X_M + 0.9, -W / 2), (LIDAR_X_M + 0.9, W / 2)]))])
    for mode in ('wall', 'gap'):
        d = Driver(dict(mode=mode))
        o = d.decide(raycast(dead, (0.0, 0.0, 0.0)), 1.0, 'AUTO_ACTIVE')
        assert o['stop'] == 'DEAD_END' and o['latch'] == 'DEAD_END' and o['speed'] == 0.0, (mode, o)
        o = d.decide(raycast(corr, (0.0, 0.0, 0.0)), 1.1, 'AUTO_ACTIVE')     # cleared: stays latched
        assert o['latch'] == 'DEAD_END' and o['speed'] == 0.0, o
        o = d.decide(raycast(corr, (0.0, 0.0, 0.0)), 1.2, 'STOP')            # operator re-arm resets
        assert o['latch'] is None and o['speed'] == 0.0
        o = d.decide(raycast(corr, (0.0, 0.0, 0.0)), 1.3, 'AUTO_ACTIVE')
        o = d.decide(raycast(corr, (0.0, 0.0, 0.0)), 1.5, 'AUTO_ACTIVE')
        assert abs(o['speed'] - 0.1) < 1e-9, o                                 # ramp 0.5 m/s^2 x 0.2 s
    # speed only in AUTO_ACTIVE with a fresh status; walls lost latches
    d = Driver({})
    assert d.decide(raycast(corr, (0, 0, 0)), 0.0, 'AUTO_READY')['speed'] == 0.0
    assert d.decide(raycast(corr, (0, 0, 0)), 0.1, 'AUTO_ACTIVE', mux_fresh=False)['speed'] == 0.0
    o = d.decide(raycast(np.zeros((0, 4)), (0, 0, 0)), 0.2, 'AUTO_ACTIVE')
    assert o['latch'] == 'WALLS_LOST' and o['speed'] == 0.0, o
    # unknown ahead (open end, no return) but no measured obstacle: never a DEAD_END; the mux decides
    openend = np.array(poly([(-2.0, W / 2), (1.0, W / 2)]) + poly([(-2.0, -W / 2), (1.0, -W / 2)]))
    o = Driver({}).decide(raycast(openend, (0.0, 0.0, 0.0)), 0.0, 'AUTO_ACTIVE')
    assert o['stop'] is None and o['selection'] in ('UNKNOWN_ONLY', 'GUARD_PASS', 'GUARD_PASS_SHIFTED'), o
    # per-side limits hold even when the geometry asks for more
    tight = oval(R=0.6)[0]
    o = Driver({}).decide(raycast(tight, (3.2, 0.0, 0.0)), 0.0, 'AUTO_ACTIVE')
    assert -0.315 - 1e-9 <= o['steer'] <= 0.349 + 1e-9, o
    # closed loop: one full lap each way on the oval (lane 1.1, corners R 1.2), both modes
    lap = 2 * 3.0 + 2 * math.pi * 1.2
    t0 = time.monotonic()
    for mode in ('wall', 'gap'):
        for mirror in (False, True):
            worst, s, stop, last = simulate(Driver(dict(mode=mode)), segs, off, (0.5, 0.0, 0.0), lap,
                                            dt=0.1, mirror=mirror)
            assert stop is None and s >= lap - 0.05, (mode, mirror, stop, s, last)
            assert worst < 0.25, (mode, mirror, worst)
            rows.append('%s lap %s: %.1f m, max |offset from centreline| %.3f m' % (
                mode, 'clockwise (right turns)' if mirror else 'counter-clockwise (left turns)', s, worst))
    # 5 Dec: 0.5 and 0.7 m/s (speed ramp 0.5 m/s^2 -> 0.7 after 1.4 s), steering 0.15 s late, lookahead 0.8
    d = Driver(dict(speed_mps=0.7))
    sp = [d.decide(raycast(corr, (0, 0, 0)), tt, 'AUTO_ACTIVE')['speed'] for tt in (0.0, 0.5, 1.0, 1.4, 2.0)]
    assert [round(x, 3) for x in sp] == [0.0, 0.25, 0.5, 0.7, 0.7], sp
    for v, mirrors in ((0.5, (False,)), (0.7, (False, True))):
        for mirror in mirrors:
            worst, s, stop, last = simulate(Driver(dict(speed_mps=v)), segs, off, (0.5, 0.0, 0.0), lap, dt=0.05,
                                            mirror=mirror, delay_steps=3)
            assert stop is None and s >= lap - 0.05 and worst < 0.15, (v, mirror, stop, s, worst)
            rows.append('wall lap %.1f m/s, steering 0.15 s late, %s: max |offset| %.3f m' % (
                v, 'clockwise' if mirror else 'counter-clockwise', worst))
    rows += adaptive_lane_test()
    rows += lookahead_gain_test(segs, off, lap)
    rows += steer_response_test(segs, off, lap)
    rows += ftg_mode_test()
    assert node_args_problem([]) is None and node_args_problem(['--ros-args', '-p', 'speed_mps:=0.5']) is None
    assert node_args_problem(['--help']) == 'help' and node_args_problem(['-h', '--ros-args']) == 'help'
    assert 'not started' in node_args_problem(['--mode', 'gap']) and 'not started' in node_args_problem(['x'])
    rows.append('node start: --help / -h print the usage, any other argument before --ros-args is refused')
    print('\n'.join('  ' + r for r in rows))
    print('PASS: parameters (defaults 0.3 m/s, left 0.349 / right 0.315 rad, side-wall limit 60 deg; bad values '
          'refused), side-wall limit as a parameter (62 deg wall refused at 60, fitted at 75), clamp, candidate '
          'order; straight corridor ~0 (wall, gap), offset / heading corrected, follow left; left and right '
          'corners R 1.2 steer the right way; dead end -> DEAD_END stop, latched until the mux leaves AUTO_ACTIVE, '
          'ramp 0.5 m/s^2 after re-arm; no speed outside AUTO_ACTIVE or with a stale mux status; walls lost -> '
          'latched stop; open end (no return) is not a dead end; limits held; closed-loop laps both ways, both modes; '
          'mode ftg (6 Dec): straight with 0 / 1 / 3 silent beams, silent patch in the path -> speed '
          'ftg_unknown_speed_mps (default 0) then the ramp, corners, dead end and all-unknown latch, laps at '
          '0.3 / 0.5 / 0.7 / 1.0 m/s both ways with the steering 0.15 s late; '
          'ramp to 0.7 m/s in 1.4 s; laps at 0.5 / 0.7 m/s with the steering 0.15 s late, lookahead 0.8 '
          '(%.0f s); adaptive_lane (default off; lanes 1.2 / 1.8 / 2.5 m losing one wall, a bend with only the '
          'inner wall, the estimate through both bends); steer response (compute_on_scan watchdog, steer_delay_s '
          'projection, steer_damping first order; defaults = the old output; 1.0 m/s laps with the steering 0.35 s '
          'late dead-end without steer_delay_s and pass with 0.25). No ROS node started.' % (time.monotonic() - t0))


def steer_response_test(segs, off, lap):
    """11 Dec: compute_on_scan watchdog, steer_delay_s (scan projected v * delay ahead), steer_damping (lag = tau);
    defaults (0 / 0) = the old output exactly; laps at 1.0 m/s with the steering 0.35 s late (the measured 10 Dec
    delay) dead-end without steer_delay_s and pass with 0.25"""
    rows = []
    p0 = validate({})
    assert p0.compute_on_scan is False and p0.steer_delay_s == 0.0 and p0.steer_damping == 0.0   # 13 Dec: false
    for bad in (dict(compute_on_scan=1), dict(compute_on_scan='true'), dict(steer_delay_s=-0.1),
                dict(steer_delay_s=0.7), dict(steer_damping=-0.01), dict(steer_damping=1.5)):
        try:
            validate(bad)
            raise AssertionError('accepted %r' % bad)
        except ValueError:
            pass
    # watchdog: on-scan publishing -> the timer publishes only after 1 / publish_hz without a command
    hz = p0.publish_hz
    pon = validate(dict(compute_on_scan=True))
    assert watchdog_due(pon, None, 5.0) and not watchdog_due(pon, 5.0, 5.0 + 0.5 / hz)
    assert watchdog_due(pon, 5.0, 5.0 + 1.0 / hz) and watchdog_due(p0, 5.0, 5.0)    # default (timer only): every tick
    # arc motion: straight, and a quarter circle on the curvature of the steer
    assert arc_motion(1.0, 0.0, 0.25) == (0.25, 0.0, 0.0)
    st = 0.3
    R = WHEELBASE_M / math.tan(st)
    dx, dy, dth = arc_motion(1.0, st, R * math.pi / 2)
    assert abs(dx - R) < 1e-9 and abs(dy - R) < 1e-9 and abs(dth - math.pi / 2) < 1e-9, (dx, dy, dth, R)
    # projection: zero motion = identity (both forms); 0.5 m forward toward a wall 2 m ahead -> 1.5 m
    W = 1.1
    corr = np.array(poly([(-2.0, W / 2), (40.0, W / 2)]) + poly([(-2.0, -W / 2), (40.0, -W / 2)]))
    sc = raycast(corr, (0.0, 0.1, 0.05))
    a, r = scan_arrays(sc)
    a2, r2 = project_scan(a, r, (0.0, 0.0, 0.0))
    assert np.allclose(a2[np.isfinite(r)], a[np.isfinite(r)]) and np.allclose(r2[np.isfinite(r)], r[np.isfinite(r)])
    a3, r3 = project_scan(a, r, (0.0, 0.0, 0.0), (a[0], float(sc.angle_increment), a.size))
    assert np.allclose(a3, a) and np.allclose(r3[np.isfinite(r)], r[np.isfinite(r)])
    wall = np.array(poly([(2.0 + LIDAR_X_M, -3.0), (2.0 + LIDAR_X_M, 3.0)]))
    a, r = scan_arrays(raycast(wall, (0.0, 0.0, 0.0)))
    k = int(np.argmin(np.abs(a)))
    a4, r4 = project_scan(a, r, (0.5, 0.0, 0.0), (a[0], float(sc.angle_increment), a.size))
    assert abs(r[k] - 2.0) < 1e-6 and abs(r4[k] - 1.5) < 1e-3, (r[k], r4[k])
    # defaults = the old output exactly; steer_delay_s only acts once the car moves
    d0, d1 = Driver({}), Driver(dict(steer_delay_s=0.0, steer_damping=0.0, compute_on_scan=True))
    dp = Driver(dict(steer_delay_s=0.25))
    for t in (0.0, 0.05, 0.1, 0.5, 1.0):
        sc = raycast(corr, (0.0, -0.1, 0.05))
        o0, o1, op = d0.decide(sc, t, 'AUTO_ACTIVE'), d1.decide(sc, t, 'AUTO_ACTIVE'), dp.decide(sc, t, 'AUTO_ACTIVE')
        assert o0['steer'] == o1['steer'] and o0['speed'] == o1['speed'], (o0, o1)
        assert 'projected' not in o0['info'] and 'damped' not in o0['info']
        assert ('projected' in op['info']) == (t > 0.05), (t, op['info'])   # v_cmd of the last tick > 0
    # damping: a first-order filter after the rate limit: a step reaches 1 - (tau / (tau + dt))^n after n ticks;
    # on a ramp this filter lags by exactly tau (y_k = (tau y_k-1 + dt x_k) / (tau + dt))
    tau, dt = 0.1, 0.05
    sa, sb = raycast(corr, (0.0, 0.0, 0.0)), raycast(corr, (0.0, -0.2, 0.1))
    ref = Driver(dict(steer_rate_rad_s=10.0))
    dd = Driver(dict(steer_damping=tau, steer_rate_rad_s=10.0))
    ref.decide(sa, 0.0)
    dd.decide(sa, 0.0)
    for n in range(1, 8):
        x = ref.decide(sb, n * dt)['desired']
        o = dd.decide(sb, n * dt)
        y0 = dd.damped
        want = x * (1.0 - (tau / (tau + dt)) ** n)
        assert abs(o['info']['damped'] - y0) < 1e-4, (o['info'], y0)
    step_err = abs(y0 - want) if abs(x) > 0.05 else None
    assert step_err is not None and step_err < 0.02, (x, y0, want)
    # closed loop, 1.0 m/s, steering 0.35 s late (oval R 1.2, lane 1.1 m)
    P = dict(speed_mps=1.0, lookahead_m=0.8)
    res = {}
    for prm in (dict(), dict(steer_delay_s=0.25)):
        for mirror in (False, True):
            worst, s, stop, last = simulate(Driver(dict(P, **prm)), segs, off, (0.5, 0.0, 0.0), lap, dt=0.05,
                                            mirror=mirror, delay_steps=7)
            res[(bool(prm), mirror)] = (worst, s, stop)
    for mirror in (False, True):
        worst, s, stop = res[(False, mirror)]
        assert stop is not None or worst > 0.2, ('0.35 s late without steer_delay_s should fail', mirror, worst, stop)
        worst, s, stop = res[(True, mirror)]
        assert stop is None and s >= lap - 0.05 and worst < 0.15, (mirror, worst, s, stop)
    worst, s, stop, last = simulate(Driver(dict(P, steer_delay_s=0.25)), segs, off, (0.5, 0.0, 0.0), lap, dt=0.05,
                                    delay_steps=3)
    assert stop is None and s >= lap - 0.05 and worst < 0.15, (worst, s, stop)
    rows.append('steer response: defaults identical to the old output; watchdog 1 / publish_hz; projection identity '
                '/ wall 2.0 -> 1.5 m; damping step = first order tau 0.1 (err %.4f rad; ramp lag = tau); lap 1.0 m/s, steering 0.35 s late: no '
                'compensation ccw %s / cw %s, steer_delay_s 0.25 ccw %.3f / cw %.3f m; 0.15 s late with 0.25: %.3f m'
                % (step_err, res[(False, False)][2] or '%.3f m' % res[(False, False)][0],
                   res[(False, True)][2] or '%.3f m' % res[(False, True)][0],
                   res[(True, False)][0], res[(True, True)][0], worst))
    return rows


def lookahead_gain_test(segs, off, lap):
    """10 Dec: lookahead_gain_s (default 0) = the fixed lookahead exactly; > 0: L grows with the commanded speed"""
    rows = []
    a, b = Driver({}), Driver(dict(lookahead_gain_s=0.0, lookahead_v0_mps=0.2, lookahead_max_m=2.0))
    pose = (0.5, 0.1, 0.05)
    for t in (0.0, 0.05, 0.1, 0.5, 1.0):
        oa, ob = a.decide(raycast(segs, pose), t, 'AUTO_ACTIVE'), b.decide(raycast(segs, pose), t, 'AUTO_ACTIVE')
        assert oa['steer'] == ob['steer'] and oa['speed'] == ob['speed'] and 'lookahead_m' not in oa['info'], (oa, ob)
    d = Driver(dict(speed_mps=1.0, lookahead_m=0.8, lookahead_gain_s=0.4, lookahead_v0_mps=0.5, lookahead_max_m=1.6))
    assert d.lookahead() == 0.8
    d.v_cmd = 1.0
    assert abs(d.lookahead() - 1.0) < 1e-12
    d.v_cmd = 1.5
    assert abs(d.lookahead() - 1.2) < 1e-12
    d2 = Driver(dict(lookahead_gain_s=3.0, lookahead_max_m=1.0, speed_mps=1.5))
    d2.v_cmd = 1.5
    assert d2.lookahead() == 1.0                                         # capped
    for bad in (dict(lookahead_gain_s=-0.1), dict(lookahead_gain_s=0.4, lookahead_max_m=0.5)):
        try:
            validate(bad)
            raise AssertionError('accepted %r' % bad)
        except ValueError:
            pass
    worst, s, stop, last = simulate(Driver(dict(speed_mps=0.7, lookahead_gain_s=0.4)), segs, off, (0.5, 0.0, 0.0),
                                    lap, dt=0.05, delay_steps=3)
    assert stop is None and s >= lap - 0.05 and worst < 0.15, (stop, s, worst)
    rows.append('lookahead_gain_s: 0 = identical output to the fixed lookahead; 0.4 -> L 1.0 m at 1.0 m/s, 1.2 at '
                '1.5, capped at lookahead_max_m; lap 0.7 m/s with gain 0.4, steering 0.15 s late: max |offset| %.3f m'
                % worst)
    return rows


def adaptive_lane_test():
    """adaptive_lane (5 Dec, A6): synthetic lanes 1.2 / 1.8 / 2.5 m whose right wall ends after 3 m (a 3.5 m wide
    opening into the hall: the right wall is then out of the search), and an oval bend with no outer wall."""
    rows = []
    assert validate({}).adaptive_lane is False and Driver({}).lane_est is None
    for bad in (dict(adaptive_lane='true'), dict(adaptive_lane=1), dict(adaptive_lane_alpha=0.0),
                dict(adaptive_lane_alpha=1.5)):
        try:
            validate(bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % bad)
    assert parse_sets(['adaptive_lane=true', 'adaptive_lane_alpha=0.3']) == dict(adaptive_lane=True,
                                                                                 adaptive_lane_alpha=0.3)
    assert parse_sets(['adaptive_lane=false'])['adaptive_lane'] is False
    try:
        parse_sets(['adaptive_lane=yes'])
        raise AssertionError('adaptive_lane=yes accepted')
    except SystemExit:
        pass

    class Rec(Driver):
        def decide(self, *a_, **k_):
            o_ = super().decide(*a_, **k_)
            self.seen.append(self.lane_est)
            return o_

    for W in (1.2, 1.8, 2.5):
        segs = np.array(poly([(-2.0, W / 2), (14.0, W / 2)]) + poly([(-2.0, -W / 2), (3.0, -W / 2)]) +
                        poly([(-2.0, -3.5), (14.0, -3.5)]) + poly([(14.0, -3.5), (14.0, W / 2)]))
        side = lambda x, y: y if x >= 5.0 else 0.0                    # |y| = off the lane centre, one-wall part
        res = {}
        for adaptive in (False, True):
            prm = dict(speed_mps=0.5, lane_width_m=1.5, adaptive_lane=adaptive)
            d = Rec(prm)
            d.seen = []
            worst, s, stop, last = simulate(d, segs, side, (0.5, 0.0, 0.0), 8.0, dt=0.05, delay_steps=3)
            assert stop is None and s >= 7.95, (W, adaptive, stop, s)
            # the static target with the right wall gone: centre (adaptive) or wall_distance_m off the left wall
            o = d.decide(raycast(segs, (8.0, 0.0, 0.0)), 1e3, 'AUTO_ACTIVE')
            assert o['info']['reason'] == 'WALL_LEFT', (W, o['info'])
            res[adaptive] = (worst, o['info']['target_y'], d.lane_est, d.seen)
        (wf, yf, ef, _), (wa, ya, ea, seen) = res[False], res[True]
        assert ef is None and abs(ea - W) < 0.03, (W, ea)               # estimate = the lane width
        assert next(v for v in seen if v is not None) is not None and seen[0] is not None, seen[:3]
        assert abs(ya) < 0.03 and abs(yf - (W / 2 - 0.55)) < 0.03, (W, ya, yf)
        assert wa < 0.06, (W, wa)                                      # stays on the centre with one wall
        assert W < 1.5 or wf > W / 2 - 0.55 - 0.08, (W, wf)            # fixed 0.55 m: hugs the left wall
        rows.append('adaptive lane %.1f m, right wall gone after 3 m, 0.5 m/s, 0.15 s late: estimate %.3f m; max '
                    '|off centre| %.3f m (fixed wall_distance 0.55: %.3f m, target %+.3f)' % (W, ea, wa, wf, yf))
    # bend: oval lane 1.8 m, R 2.0, the second bend without its outer wall (inner wall only); default first
    segs, off = oval(S=3.0, R=2.0, W=1.8, open_outer_bend=True)
    lap = 2 * 3.0 + 2 * math.pi * 2.0
    out = {}
    for adaptive in (False, True):
        d = Rec(dict(speed_mps=0.5, lane_width_m=1.5, adaptive_lane=adaptive))
        d.seen = []
        worst, s, stop, last = simulate(d, segs, off, (0.5, 0.0, 0.0), lap, dt=0.05, delay_steps=3)
        assert stop is None and s >= lap - 0.05, (adaptive, stop, s)
        out[adaptive] = (worst, [v for v in d.seen if v is not None])
    (wf, _), (wa, seen) = out[False], out[True]
    assert wa < 0.20 and wa < wf - 0.10, (wa, wf)
    assert min(seen) > 1.8 - 0.15 and max(seen) < 1.8 + 0.15, (min(seen), max(seen))
    rows.append('adaptive lane bend (oval 1.8 m, R 2.0, one bend without outer wall), 0.5 m/s, 0.15 s late: max '
                '|offset| %.3f m (fixed 0.55: %.3f m); estimate %.3f .. %.3f m over the lap' % (
                    wa, wf, min(seen), max(seen)))
    # the default (off) is the old driver: same steering as before on the 3 Dec style corridor
    W = 1.1
    corr = np.array(poly([(-2.0, W / 2), (10.0, W / 2)]) + poly([(-2.0, -W / 2), (10.0, -W / 2)]))
    o0 = Driver({}).decide(raycast(corr, (0.0, -0.1, 0.05)), 0.0, 'AUTO_ACTIVE')
    assert 'lane_est' not in o0['info'] and 'offset_m' not in o0['info']
    return rows


# ---------------------------------------------------------------- replay on a recorded run

def parse_sets(items):
    """--set k=v pairs -> dict with the DEFAULTS types."""
    out = {}
    for it in items or []:
        k, _, v = it.partition('=')
        if k not in DEFAULTS:
            raise SystemExit('--set %s: unknown parameter (known: %s)' % (k, ', '.join(DEFAULTS)))
        if isinstance(DEFAULTS[k], bool):
            if v.lower() not in ('true', 'false', '1', '0'):
                raise SystemExit('--set %s: true or false, got %r' % (k, v))
            out[k] = v.lower() in ('true', '1')
        else:
            out[k] = type(DEFAULTS[k])(v)
    return out


def status_series(data):
    """Recorded /control/status (JSON String) -> (times, [dict(mode, speed, steer)]); empty when not recorded."""
    ts, vals = [], []
    for t, m in data.get('/control/status') or []:
        try:
            d = json.loads(m.data)
        except (ValueError, AttributeError):
            continue
        ts.append(t)
        vals.append(dict(mode=d.get('mode'), speed=float(d.get('speed_mps') or 0.0),
                         steer=float(d.get('steer_rad') or 0.0)))
    return ts, vals


def _pct(v, q):
    return round(float(np.percentile(v, q)), 3) if len(v) else None


def replay_rows(data, params=None, every=1, counted_only=False):
    """Replay the driver on recorded scans (data = analyze.read_bag dict). -> (rows, Driver). A row is 'counted'
    (= the car was being driven) while a recorded teleop command moved it (/manual/drive > 0.05 m/s) or while the
    recorded mux mode was AUTO_ACTIVE (5 Dec: AUTO runs have no /manual/drive). counted_only: skip the other scans
    (faster; the grid only uses counted scans)."""
    import bisect
    scans = data.get('/scan') or []
    if not scans:
        raise SystemExit('no /scan in the bag')
    man = data.get('/manual/drive') or []
    mt = [t for t, _ in man]
    st_t, st_v = status_series(data)
    drv = Driver(dict(params or {}))
    rows, t0 = [], scans[0][0]
    for t, sc in scans[::every]:
        i = bisect.bisect_right(mt, t) - 1
        tv, ts = (man[i][1].drive.speed, man[i][1].drive.steering_angle) if i >= 0 else (0.0, 0.0)
        j = bisect.bisect_right(st_t, t) - 1
        mx = st_v[j] if j >= 0 and t - st_t[j] < 0.5 else dict(mode=None, speed=0.0, steer=0.0)
        if counted_only and not (tv > 0.05 or mx['mode'] == 'AUTO_ACTIVE'):
            continue
        o = drv.decide(sc, t, 'AUTO_ACTIVE')
        drv.latch = None                              # replay: show every decision, never latch
        tg = swept_path_guard(sc, max(0.0, tv), ts)['reason'] if tv > 0.05 else ''
        inf = o['info']
        lw, rw = inf.get('left'), inf.get('right')
        rows.append(dict(t=round(t - t0, 3), teleop_speed=round(tv, 3), teleop_steer=round(ts, 4),
                         driver_desired=round(o['desired'], 4), driver_steer=round(o['steer'], 4),
                         selection=o['selection'], driver_guard=o['guard'], stop=o['stop'] or '',
                         teleop_guard=tg, reason=inf.get('reason'), checks=o['guard_checks'],
                         mux_mode=mx['mode'] or '', mux_speed=round(mx['speed'], 3), mux_steer=round(mx['steer'], 4),
                         counted=int(tv > 0.05 or mx['mode'] == 'AUTO_ACTIVE'),
                         left_y=lw['y_L'] if lw else '', left_angle=lw['angle_deg'] if lw else '',
                         right_y=rw['y_L'] if rw else '', right_angle=rw['angle_deg'] if rw else '',
                         target_y=inf.get('target_y', ''),
                         lane_sample=round(inf['width_sample'], 3) if inf.get('width_sample') is not None else '',
                         lane_est=inf.get('lane_est', '') if inf.get('lane_est') is not None else ''))
    return rows, drv


def summarize(rows, drv, folder='', far_wall_m=1.5):
    """Replay summary over the counted rows (teleop moving or recorded AUTO_ACTIVE). far_wall_m: a fitted wall
    further than this from the car at lookahead_m counts as suspicious (hall wall, person, furniture)."""
    moving = [r for r in rows if r['counted']]
    tele = [r for r in moving if r['teleop_speed'] > 0.05]
    auto = [r for r in moving if r['mux_mode'] == 'AUTO_ACTIVE']
    auto_mv = [r for r in auto if r['mux_speed'] > 0.05]
    err = [r['driver_steer'] - r['teleop_steer'] for r in tele]
    count, tcount = {}, {}
    for r in moving:
        count[r['selection']] = count.get(r['selection'], 0) + 1
    for r in tele:
        tcount[r['teleop_guard']] = tcount.get(r['teleop_guard'], 0) + 1
    ly = [abs(r['left_y']) for r in moving if r['left_y'] != '']
    ry = [abs(r['right_y']) for r in moving if r['right_y'] != '']
    ty = [abs(r['target_y']) for r in moving if r['target_y'] != '']
    far = sum(1 for r in moving if (r['left_y'] != '' and abs(r['left_y']) > far_wall_m) or
              (r['right_y'] != '' and abs(r['right_y']) > far_wall_m))
    return dict(folder=str(folder), mode=drv.p.mode, params=vars(drv.p), scans=len(rows), moving_scans=len(moving),
                counted_source=('auto' if auto else 'teleop' if tele else 'none'),
                auto_active_scans=len(auto), teleop_moving_scans=len(tele),
                steer_mae_vs_teleop_rad=round(float(np.mean(np.abs(err))), 4) if err else None,
                steer_corr_vs_teleop=round(float(np.corrcoef([r['driver_steer'] for r in tele],
                                                             [r['teleop_steer'] for r in tele])[0, 1]), 3)
                if len(tele) > 2 and np.std([r['teleop_steer'] for r in tele]) > 0
                and np.std([r['driver_steer'] for r in tele]) > 0 else None,
                steer_mae_vs_recorded_auto_rad=round(float(np.mean([abs(r['driver_steer'] - r['mux_steer'])
                                                                    for r in auto_mv])), 4) if auto_mv else None,
                driver_selection_while_moving=count, teleop_command_guard_while_moving=tcount,
                dead_end_while_moving=sum(1 for r in moving if r['stop'] == 'DEAD_END'),
                walls_lost_while_moving=sum(1 for r in moving if r['stop'] in ('WALLS_LOST', 'NO_GAP')),
                walls_lost_all_scans=sum(1 for r in rows if r['stop'] in ('WALLS_LOST', 'NO_GAP')),
                both_walls_share=round(sum(1 for r in moving if r['reason'] == 'WALL_BOTH') / len(moving), 3)
                if moving else None,
                wall_left_abs_y_p05_p50_p95_max=[_pct(ly, 5), _pct(ly, 50), _pct(ly, 95), _pct(ly, 100)],
                wall_right_abs_y_p05_p50_p95_max=[_pct(ry, 5), _pct(ry, 50), _pct(ry, 95), _pct(ry, 100)],
                target_abs_y_p50_p95=[_pct(ty, 50), _pct(ty, 95)],
                far_wall_m=far_wall_m, far_wall_scans=far)


def replay(folder, out, mode=None, every=1, sets=None, far_wall_m=1.5):
    import csv
    import analyze as A
    folder = Path(folder).expanduser()
    bag = folder / 'bag' if (folder / 'bag' / 'metadata.yaml').exists() else folder
    params = dict(sets or {})
    if mode is not None:
        params['mode'] = mode
    rows, drv = replay_rows(A.read_bag(bag), params, every)
    out = Path(out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    with open(out / 'reactive_replay.csv', 'w', newline='') as fp:
        w = csv.DictWriter(fp, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    summ = summarize(rows, drv, folder, far_wall_m)
    (out / 'reactive_replay.json').write_text(json.dumps(summ, indent=1, default=str))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, (ax, bx) = plt.subplots(2, 1, figsize=(13, 6.5), sharex=True, gridspec_kw=dict(height_ratios=[3, 1]))
        T = [r['t'] for r in rows]
        ax.plot(T, [r['teleop_steer'] for r in rows], '-', color='0.4', lw=1.2, label='teleop command (PS4, recorded)')
        if summ['auto_active_scans']:
            ax.plot(T, [r['mux_steer'] if r['mux_mode'] == 'AUTO_ACTIVE' else float('nan') for r in rows], '-',
                    color='tab:green', lw=1.0, label='AUTO command (mux, recorded)')
        ax.plot(T, [r['driver_desired'] for r in rows], '-', color='tab:blue', lw=0.8, alpha=0.6,
                label='driver desired (%s)' % drv.p.mode)
        ax.plot(T, [r['driver_steer'] for r in rows], '-', color='tab:orange', lw=1.2,
                label='driver commanded (after guard choice)')
        ax.axhline(drv.p.max_steer_left_rad, ls=':', color='k', lw=0.8)
        ax.axhline(-drv.p.max_steer_right_rad, ls=':', color='k', lw=0.8)
        ax.set_ylabel('steering rad (+ = left)')
        ax.legend(loc='upper right', fontsize=8)
        ax.grid(alpha=0.3)
        ax.set_title('%s: reactive driver replay (%s%s), MAE vs teleop %s rad, corr %s while moving' % (
            folder.name[:15], drv.p.mode, ''.join(', %s=%s' % kv for kv in sorted((sets or {}).items())),
            summ['steer_mae_vs_teleop_rad'], summ['steer_corr_vs_teleop']), fontsize=9)
        cat = {'GUARD_PASS': 0, 'GUARD_PASS_SHIFTED': 1, 'UNKNOWN_ONLY': 2, 'DEAD_END': 3}
        bx.scatter(T, [cat.get(r['selection'], 3) for r in rows], s=3,
                   c=['tab:green' if r['selection'].startswith('GUARD_PASS') else 'tab:red' for r in rows])
        bx.scatter(T, [-1 if r['teleop_guard'].startswith('SWEEP_PRECONDITION') else -2 if r['teleop_guard'] else -3
                       for r in rows], s=3, color='0.4')
        bx.set_yticks([-2, -1, 0, 1, 2, 3])
        bx.set_yticklabels(['teleop: guard fail', 'teleop: guard pass', 'PASS', 'PASS shifted', 'unknown only',
                            'DEAD END'], fontsize=7)
        bx.set_ylim(-2.5, 3.5)
        bx.set_xlabel('time since bag start (s)')
        bx.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(out / 'reactive_replay.png', dpi=110)
        plt.close(fig)
    except ImportError:
        pass
    return summ


# ---------------------------------------------------------------- ROS node

def watchdog_due(p, last_pub, now):
    """11 Dec: the publish_hz timer publishes when compute_on_scan is off (as before), or when nothing went out for
    1 / publish_hz (scans stopped): with the timer at publish_hz the gap between commands stays <= 2 / publish_hz"""
    return (not p.compute_on_scan) or last_pub is None or now - last_pub >= 1.0 / p.publish_hz - 1e-3


def ftg_mode_test():
    """mode ftg (6 Dec, Ahmad's Follow-the-Gap through this driver). -> self-test rows."""
    rows = []
    assert validate(dict(mode='ftg')).mode == 'ftg'
    for bad in (dict(ftg_fill_unknown_max=-1), dict(ftg_fill_unknown_max=2.5), dict(ftg_smooth_n=0),
                dict(ftg_car_radius_m=0.0), dict(ftg_min_free_m=9.0), dict(ftg_pursuit_max_dist_m=0.1),
                dict(ftg_unknown_speed_mps=-0.1), dict(ftg_unknown_speed_mps=0.4), dict(ftg_wall_push_m=0.2),
                dict(ftg_wall_push_m=2.5), dict(ftg_wall_push_rad=0.0), dict(ftg_wall_push_rad=0.6)):
        try:
            validate(bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % bad)
    fp = ftg_params(validate(dict(mode='ftg')))
    assert (fp.no_return_free, fp.steer_mode, fp.lidar_x, fp.wheelbase) == (False, 'pursuit', LIDAR_X_M, WHEELBASE_M)
    assert fp.wall_push_dist == 0.0, 'wall push must default to off'
    assert fp.aim_deep_frac == 0.0, 'deep aim must default to off'          # 15 Dec
    for bad in (dict(ftg_aim_deep_frac=0.2), dict(ftg_aim_deep_frac=1.0), dict(ftg_aim_deep_frac=-0.1)):
        try:
            validate(bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % bad)
    fp2 = ftg_params(validate(dict(mode='ftg', ftg_wall_push_m=1.0, ftg_wall_push_rad=0.3, ftg_pursuit_max_dist_m=0.6)))
    assert (fp2.wall_push_dist, fp2.wall_push_gain, fp2.pursuit_max_dist) == (1.0, 0.3, 0.6), fp2
    W = 1.1
    corr = np.array(poly([(-2.0, W / 2), (10.0, W / 2)]) + poly([(-2.0, -W / 2), (10.0, -W / 2)]) +
                    poly([(10.0, -W / 2), (10.0, W / 2)]))
    for k in (0, 1, 3):                     # LakiBeam silent beams straight ahead (review W1, 5 Dec)
        sc = raycast(corr, (0.0, 0.0, 0.0))
        a0 = sc.angle_min + sc.angle_increment * np.arange(len(sc.ranges))
        i = int(np.argmin(np.abs(a0)))
        rr = list(sc.ranges)
        rr[i:i + k] = [math.inf] * k
        sc.ranges = rr
        o = Driver(dict(mode='ftg')).decide(sc, 0.0, 'AUTO_ACTIVE')
        assert abs(o['steer']) < 0.03 and o['selection'] == 'GUARD_PASS' and o['stop'] is None, (k, o)
        rows.append('ftg straight centred, %d silent beams ahead: %+.3f' % (k, o['steer']))
    for k, cap in ((8, 0.0), (60, 0.0), (60, 0.2)):   # 10 Dec: silent patch in the path -> speed capped (Moatasem)
        sc = raycast(corr, (0.0, 0.0, 0.0))
        a0 = sc.angle_min + sc.angle_increment * np.arange(len(sc.ranges))
        i = int(np.argmin(np.abs(a0)))
        rr = list(sc.ranges)
        rr[i - k // 2:i - k // 2 + k] = [math.inf] * k
        sc.ranges = rr
        d = Driver(dict(mode='ftg', speed_mps=0.5, ftg_unknown_speed_mps=cap))
        clear = raycast(corr, (0.0, 0.0, 0.0))
        for t in np.arange(0.0, 2.0, 0.05):
            o = d.decide(clear, float(t), 'AUTO_ACTIVE')
        assert o['speed'] == 0.5, o
        o = d.decide(sc, 2.0, 'AUTO_ACTIVE')
        assert o['selection'] == 'UNKNOWN_ONLY' and o['speed'] == cap, (k, cap, o)
        o = d.decide(clear, 2.05, 'AUTO_ACTIVE')       # clear again: ramp from the cap, no jump
        assert o['selection'] == 'GUARD_PASS' and abs(o['speed'] - (cap + 0.5 * 0.05)) < 1e-9, o
        rows.append('ftg %d silent beams in the path at 0.5 m/s: speed %.1f, then the 0.5 m/s^2 ramp' % (k, cap))
    w = Driver(dict(mode='wall', speed_mps=0.5, ftg_unknown_speed_mps=0.0))    # wall mode ignores the cap
    for t in np.arange(0.0, 2.05, 0.05):
        o = w.decide(sc, float(t), 'AUTO_ACTIVE')
    assert o['speed'] == 0.5, o
    segs, off = oval()
    o = Driver(dict(mode='ftg')).decide(raycast(segs, (3.2, 0.0, 0.1)), 0.0, 'AUTO_ACTIVE')
    mo = raycast(segs, (3.2, 0.0, 0.1))
    mo.ranges = [mo.ranges[0]] + mo.ranges[:0:-1]
    om = Driver(dict(mode='ftg')).decide(mo, 0.0, 'AUTO_ACTIVE')
    assert o['steer'] > 0.08 and om['steer'] < -0.08, (o, om)
    rows.append('ftg corner R1.2 entry: left %+.3f / right (mirror) %+.3f' % (o['steer'], om['steer']))
    dead = np.vstack([corr, np.array(poly([(LIDAR_X_M + 0.9, -W / 2), (LIDAR_X_M + 0.9, W / 2)]))])
    d = Driver(dict(mode='ftg'))
    o = d.decide(raycast(dead, (0.0, 0.0, 0.0)), 1.0, 'AUTO_ACTIVE')
    assert o['latch'] in ('DEAD_END', 'NO_GAP') and o['speed'] == 0.0, o
    o = d.decide(raycast(corr, (0.0, 0.0, 0.0)), 1.1, 'AUTO_ACTIVE')
    assert o['latch'] is not None and o['speed'] == 0.0, o
    rows.append('ftg wall 0.9 m ahead: %s, latched until re-arm' % d.latch)
    o = Driver(dict(mode='ftg')).decide(raycast(np.zeros((0, 4)), (0, 0, 0)), 0.2, 'AUTO_ACTIVE')
    assert o['latch'] == 'NO_GAP' and o['speed'] == 0.0, o
    lap = 2 * 3.0 + 2 * math.pi * 1.2
    for v in (0.3, 0.5, 0.7, 1.0):
        for mirror in (False, True):
            worst, s, stop, last = simulate(Driver(dict(mode='ftg', speed_mps=v)), segs, off, (0.5, 0.0, 0.0), lap,
                                            dt=0.05, mirror=mirror, delay_steps=3)
            assert stop is None and s >= lap - 0.05 and worst < 0.25, (v, mirror, stop, s, worst)
            rows.append('ftg lap %.1f m/s, steering 0.15 s late, %s: max |offset| %.3f m' % (
                v, 'clockwise' if mirror else 'counter-clockwise', worst))
    for mirror in (False, True):          # 15 Dec: deep aim (wide-lane fix) must still lap the narrow oval
        worst, s, stop, last = simulate(Driver(dict(mode='ftg', speed_mps=0.7, ftg_aim_deep_frac=0.7,
                                                    ftg_max_range_m=3.0)),
                                        segs, off, (0.5, 0.0, 0.0), lap, dt=0.05, mirror=mirror, delay_steps=3)
        assert stop is None and s >= lap - 0.05 and worst < 0.25, ('deep aim', mirror, stop, s, worst)
        rows.append('ftg deep aim 0.7 + range 3 m, lap 0.7 m/s, steering 0.15 s late, %s: max |offset| %.3f m'
                    % ('clockwise' if mirror else 'counter-clockwise', worst))
    return rows


def main_node():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    class ReactiveDriver(Node):
        def __init__(self):
            super().__init__('reactive_driver')
            vals = {}
            for k, v in DEFAULTS.items():
                if isinstance(v, float):     # -p k:=75 (an integer) is accepted for a float parameter; validate() checks
                    self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=True))
                else:
                    self.declare_parameter(k, v)
                vals[k] = self.get_parameter(k).value
                if isinstance(v, float) and isinstance(vals[k], int) and not isinstance(vals[k], bool):
                    vals[k] = float(vals[k])
            self.drv = Driver(vals)
            self.scan, self.scan_at, self.mux, self.mux_at = None, None, None, None
            self.last_pub = None
            self.pub = self.create_publisher(AckermannDriveStamped, '/exploration/drive', 10)
            self.st_pub = self.create_publisher(String, '/reactive_driver/status', 10)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(String, '/control/status', self.on_status, 10)
            self.create_timer(1.0 / self.drv.p.publish_hz, self.on_timer)
            self.get_logger().warn(
                'reactive_driver %s -> %s at %.0f Hz: %.2f m/s in AUTO_ACTIVE only, steering left '
                '%.3f / right %.3f rad, lane %.2f m, wall distance %.2f m, lookahead %.2f m, side-wall limit %.0f deg, '
                'adaptive lane %s; %s; steer_delay_s %.2f, steer_damping %.2f s. '
                'Not a safety system: the mux gates, the PS4 hold and the physical cutoff stay in charge.' % (
                    self.drv.p.mode, self.pub.topic_name, self.drv.p.publish_hz, self.drv.p.speed_mps, self.drv.p.max_steer_left_rad,
                    self.drv.p.max_steer_right_rad, self.drv.p.lane_width_m, self.drv.p.wall_distance_m,
                    self.drv.p.lookahead_m, self.drv.p.side_wall_max_angle_deg,
                    'ON (alpha %.2f)' % self.drv.p.adaptive_lane_alpha if self.drv.p.adaptive_lane else 'off',
                    'decides on every scan (timer = watchdog)' if self.drv.p.compute_on_scan else 'timer only',
                    self.drv.p.steer_delay_s, self.drv.p.steer_damping))

        def on_scan(self, msg):
            self.scan, self.scan_at = msg, time.monotonic()
            if self.drv.p.compute_on_scan:               # 11 Dec: decide + publish on every scan
                self.tick()

        def on_timer(self):
            if watchdog_due(self.drv.p, self.last_pub, time.monotonic()):
                self.tick()

        def on_status(self, msg):
            try:
                self.mux = json.loads(msg.data)
            except ValueError:
                return
            self.mux_at = time.monotonic()

        def tick(self):
            now = time.monotonic()
            mux_mode = (self.mux or {}).get('mode')
            fresh = self.mux_at is not None and now - self.mux_at < self.drv.p.status_ttl_s
            out = AckermannDriveStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            if self.scan is None or now - self.scan_at >= self.drv.p.scan_ttl_s:
                st = dict(stop='SCAN_STALE', speed=0.0, steer=0.0)
                self.drv.latch, self.drv.active_since = None, None
            else:
                t_c = time.perf_counter()
                st = self.drv.decide(self.scan, now, mux_mode, fresh)
                st['compute_ms'] = round(1000.0 * (time.perf_counter() - t_c), 1)
            out.drive.speed = float(st['speed'])
            out.drive.steering_angle = float(st['steer'])
            self.pub.publish(out)
            self.last_pub = now
            st.update(mux_mode=mux_mode, mux_fresh=fresh, mode=self.drv.p.mode, speed_param=self.drv.p.speed_mps,
                      limits=[self.drv.p.max_steer_left_rad, -self.drv.p.max_steer_right_rad])
            self.st_pub.publish(String(data=json.dumps(st, default=str)))

    rclpy.init()
    node = ReactiveDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            z = AckermannDriveStamped()
            for _ in range(3):
                node.pub.publish(z)
                time.sleep(0.02)
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    if '--replay' in sys.argv:
        ap = argparse.ArgumentParser()
        ap.add_argument('--replay', required=True)
        ap.add_argument('--out')
        ap.add_argument('--mode', choices=['wall', 'gap', 'ftg'])
        ap.add_argument('--every', type=int, default=1, help='use every Nth scan (default all)')
        ap.add_argument('--set', action='append', metavar='K=V', help='driver parameter for this replay (repeatable)')
        ap.add_argument('--far-wall-m', type=float, default=1.5,
                        help='count scans with a fitted wall further than this (suspect: hall wall / person)')
        a = ap.parse_args()
        out = a.out or str(Path(a.replay).expanduser().parent / ('reactive_replay_' + Path(a.replay).name[:15]))
        s = replay(a.replay, out, a.mode, a.every, parse_sets(a.set), a.far_wall_m)
        print(json.dumps({k: v for k, v in s.items() if k != 'params'}, indent=1))
        print('-> %s/reactive_replay.png / .csv / .json' % out)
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


def node_args_problem(args):
    """5 Dec: anything before --ros-args (--help, a typo) used to start the node anyway. -> None (start the node),
    'help', or the refusal text."""
    pre = args[:args.index('--ros-args')] if '--ros-args' in args else list(args)
    if '-h' in pre or '--help' in pre:
        return 'help'
    if pre:
        return ('reactive_driver.py: unknown argument(s) %s; node not started. Use --self-test, --replay <run> or '
                '[--ros-args -p k:=v ...]' % ' '.join(pre))
    return None


if __name__ == '__main__':
    sys.exit(main())
