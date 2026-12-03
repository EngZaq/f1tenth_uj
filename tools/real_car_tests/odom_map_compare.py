#!/usr/bin/env python3
"""Odometry sources and the maps they draw, compared on recorded runs (3 Dec). OFFLINE: reads bags only (from a copy in
the output folder), publishes only in its own isolated ROS domains, refuses while a car stack runs. Changes nothing.

Per run, trajectories from every source that the bag allows (a source whose topics are missing is skipped and named):
  (a) wheel      VESC speed (ERPM / speed_to_erpm_gain) + steering model (servo command -> bicycle angle from the
                 measured T3 table of that servo era), no IMU. Wheelbase from vehicle_params.
  (b) vesc_gyro  VESC speed + BMI160 gyro yaw = EKF variant A (robot_localization, ekf_real_shadow), gyro projected on
                 the still gravity (ekf_shadow_inputs YAW_MODE tilt), bias from the first still 2 s.
  (c) rf2o       /odom_rf2o (laser odometry).
  (d) c1         C1 EKF replayed (ekf_real_shadow_c1: VESC de-weighted + gyro + RF2O vx), current config.
  SLAM           slam_toolbox offline rebuilds with RF2O and with C1 as odom, loop closing off / on
                 (hall_loop_map.build_variant, rate 1). REFERENCE = RF2O odom + loop closing ON (--reference to change).
                 The reference is NOT ground truth: it is the best estimate available without a tape measure.
Every track is anchored to the reference at the motion start (same pose there), then compared:
  position error over time (RMS, max), end-point error, drift % of distance, heading drift (deg per m, deg per 360 deg
  turned from a scale fit), return-to-start closure (if the reference returned within 1 m), distance per source and the
  implied speed_to_erpm_gain, gyro / RF2O / wheel heading scale and bias vs the reference, behaviour in braking (brake
  events of the t1b converter) and in tight turns (|yaw rate| > 0.35 rad/s for >= 1.5 s), C1 NIS / innovations per
  channel.
"Map drawn by each sensor": every 2nd scan (moving) projected at that source's pose into one common grid in the
reference frame (no scan matching): drift shows as doubled / smeared walls. SLAM maps are resampled into the same
grid. Map quality on the reference's straight walls (RANSAC line fits): wall thickness, doubled share, coverage, lane
width between parallel walls. Groups (--group name=run,run,...): reference maps of runs of the same place ICP-aligned
and overlaid (agreement = median distance between their walls).
Outputs per run in <out>/<run>/: maps.png, errors.png, summary.json, summary.md (+ work/ with the bag copy, EKF and
SLAM outputs). <out>/summary.md for all runs, <out>/group_<name>.png / .json.
  odom_map_compare.py <run folder | run id prefix> [...] --out DIR [--root DIR] [--jobs 3] [--domain-base 60]
                      [--group name=id,id,...] [--reference slam_rf2o_on|slam_c1_on] [--no-slam] [--steer-table YAML]
  odom_map_compare.py --groups-only --out DIR --group name=id,id,...     (re-run the overlays from finished runs)
  odom_map_compare.py --self-test                                       (synthetic track, no ROS)
  odom_map_compare.py --check <run> [...]                               (topics present / sources possible; no ROS)

Simulator bags (Oct 2026: /ego_racecar/odom present) are handled too: the simulator pose is GROUND TRUTH and becomes
the reference (--reference auto picks it); /sim/vesc/wheel_odom = sim wheel odometry, /odometry/filtered = the EKF as
it ran. A bag with /scan but no /odom_rf2o gets RF2O replayed offline (rf2o_laser_odometry must be on the path, e.g.
source ~/lakibeam_ws/install/setup.bash; --no-rf2o-replay to skip). Note: simulated scans are cleaner than the real
Lakibeam, so sim RF2O errors are a lower bound for the car.

Environment (bash, not zsh: the setup files are bash):
  source /opt/ros/humble/setup.bash
  source ~/vesc_msgs_ws/install/setup.bash      # vesc_msgs, needed for /sensors/core in real-car bags
  source ~/lakibeam_ws/install/setup.bash       # rf2o_laser_odometry, only for the offline RF2O replay
Saturday (3 Dec bags copied off the Jetson to e.g. ~/dec_bags/<run>/bag/):
  python3 odom_map_compare.py --check ~/dec_bags/*            # seconds: what each bag allows
  python3 odom_map_compare.py ~/dec_bags/* --out ~/omc_dec --jobs 2
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import hall_loop_map as hlm  # noqa: E402
import ekf_shadow_inputs as inp  # noqa: E402
import params as vp  # noqa: E402

REPO = HERE.parents[1]
NEW_SERVO_FROM = '20261202'          # new steering servo + TPU links (2 Dec): its own T3 table
OLD_TABLE = dict(left=[0.0, 0.335, 0.2042, 0.178, 0.28, 0.11], right=[0.0, 0.335, -0.1414, 0.526, -0.28, 0.660],
                 source='config/real_car/t1b_converter_t3_table.yaml (T3 ground circles 22 Nov, old servo)')
NEW_TABLE_FILE = REPO / 'config' / 'real_car' / 't1b_converter_teleop_t3_2dec.yaml'
DOMAIN_BASE = 60                     # 5 domains per parallel run: EKF, SLAM rf2o off / on, SLAM c1 off / on
DT = 0.1                             # common time grid (s)
RES = 0.05                           # common map grid (m) = slam_toolbox resolution
MIN_RANGE = 0.30                     # closer returns are the car itself (vehicle_params lidar.self_mask cap)
MAX_RANGE = 10.0
HIT_MIN = 3                          # projected hits for a cell to count as wall in a sensor map
MOVE_V = 0.03                        # m/s: moving
TURN_W = 0.35                        # rad/s: tight turn (R ~0.85 m at 0.3 m/s)
TURN_MIN_S = 1.5
RETURN_M = 1.0                       # reference end within this of its start = "came back"
BAND = 0.40                          # wall band (m) each side of a reference wall line
BIN = 0.25                           # along-wall bins (m)
DOUBLE_GAP = 0.10                    # empty gap inside a bin's wall cells that makes it "doubled" (strands >= 0.15 m)
SOURCES = [  # key, label, colour
    ('truth', 'simulator ground truth (/ego_racecar/odom)', '#000000'),
    ('sim_wheel', "(a') sim wheel odom (/sim/vesc/wheel_odom)", '#b5651d'),
    ('ekf_rec', 'EKF as recorded (/odometry/filtered)', '#0f8f8f'),
    ('wheel', '(a) wheel: VESC speed + steering', '#eb6834'),
    ('vesc_gyro', '(b) VESC + gyro (EKF A)', '#d6409f'),
    ('rf2o', '(c) RF2O laser odom', '#2a78d6'),
    ('c1', '(d) C1 EKF (VESC+gyro+RF2O)', '#1baf7a'),
    ('slam_rf2o_off', 'SLAM, RF2O odom, LC off', '#6250d6'),
    ('slam_rf2o_on', 'SLAM, RF2O odom, LC on', '#222222'),
    ('slam_c1_off', 'SLAM, C1 odom, LC off', '#eda100'),
    ('slam_c1_on', 'SLAM, C1 odom, LC on', '#008300'),
]
LABEL = {k: lab for k, lab, _ in SOURCES}
COLOR = {k: c for k, _, c in SOURCES}
ODOM_KEYS = ['wheel', 'sim_wheel', 'vesc_gyro', 'rf2o', 'ekf_rec', 'c1']
SIM_TOPICS = {'truth': '/ego_racecar/odom', 'sim_wheel': '/sim/vesc/wheel_odom', 'ekf_rec': '/odometry/filtered'}
RF2O_PARAMS = dict(laser_scan_topic='/scan', odom_topic='/omc/odom_rf2o', publish_tf=False, init_pose_from_topic='',
                   odom_frame_id='omc_odom', freq=20.0)  # as observe_only.launch.py on the car
CAR_STACK = ('vesc_driver_node', 'bmi160_node', 'lakibeam1_scan_node', 'rf2o_laser_odometry_node',
             'physical_drive_mux', 't1b_stop_converter', 'async_slam_toolbox_node', 'ekf_node')


# ================================================================ pure helpers (self-tested)

def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def steer_table(run_name, override=None):
    """-> dict(servo=[ascending], delta=[...], source). servo -> bicycle angle (rad, + = left) by linear interpolation,
    clamped at the measured ends."""
    if override or run_name[:8] >= NEW_SERVO_FROM:
        import yaml
        path = Path(override) if override else NEW_TABLE_FILE
        p = yaml.safe_load(path.read_text())['t1b_stop_converter']['ros__parameters']
        left, right, src = p['steer_table_left'], p['steer_table_right'], str(path)
    else:
        left, right, src = OLD_TABLE['left'], OLD_TABLE['right'], OLD_TABLE['source']
    pairs = {}
    for flat in (left, right):
        for d, s in zip(flat[0::2], flat[1::2]):
            pairs[float(s)] = float(d)
    srv = sorted(pairs)
    return dict(servo=srv, delta=[pairs[s] for s in srv], source=src)


def servo_to_delta(table, servo):
    return np.interp(servo, table['servo'], table['delta'])


def integrate(t, v, w):
    """Dead reckoning on sample times t with speed v and yaw rate w (both at t): midpoint rule. -> x, y, yaw."""
    t, v, w = (np.asarray(a, float) for a in (t, v, w))
    dt = np.clip(np.diff(t), 0.0, 0.2)
    vm, wm = 0.5 * (v[1:] + v[:-1]), 0.5 * (w[1:] + w[:-1])
    yaw = np.concatenate([[0.0], np.cumsum(wm * dt)])
    ym = 0.5 * (yaw[1:] + yaw[:-1])
    x = np.concatenate([[0.0], np.cumsum(vm * np.cos(ym) * dt)])
    y = np.concatenate([[0.0], np.cumsum(vm * np.sin(ym) * dt)])
    return x, y, yaw


def track(t, x, y, yaw):
    o = np.argsort(t)
    return dict(t=np.asarray(t, float)[o], x=np.asarray(x, float)[o], y=np.asarray(y, float)[o],
                yaw=np.unwrap(np.asarray(yaw, float)[o]))


def resample(tr, tg):
    """Track at times tg (NaN outside its time span)."""
    t = tr['t']
    out = {k: np.interp(tg, t, tr[k]) for k in ('x', 'y', 'yaw')}
    bad = (tg < t[0]) | (tg > t[-1])
    for k in out:
        out[k][bad] = np.nan
    return out


def pose_at(tr, t0):
    return tuple(float(np.interp(t0, tr['t'], tr[k])) for k in ('x', 'y', 'yaw'))


def se2(a, b):
    """Transform that maps pose b onto pose a: T = a o b^-1 -> (tx, ty, th)."""
    th = a[2] - b[2]
    c, s = math.cos(th), math.sin(th)
    return (a[0] - (c * b[0] - s * b[1]), a[1] - (s * b[0] + c * b[1]), th)


def apply_tr(T, x, y, yaw=None):
    c, s = math.cos(T[2]), math.sin(T[2])
    xx, yy = T[0] + c * np.asarray(x) - s * np.asarray(y), T[1] + s * np.asarray(x) + c * np.asarray(y)
    return (xx, yy) if yaw is None else (xx, yy, np.asarray(yaw) + T[2])


def anchored(tr, ref, t_a):
    """Track moved rigidly so that its pose at t_a equals the reference pose at t_a."""
    T = se2(pose_at(ref, t_a), pose_at(tr, t_a))
    x, y, yaw = apply_tr(T, tr['x'], tr['y'], tr['yaw'])
    return dict(t=tr['t'], x=x, y=y, yaw=yaw), T


def speed_of(g, dt=DT, half=2):
    """|v| on the grid from central differences over +/- half samples."""
    x, y = g['x'], g['y']
    v = np.full_like(x, np.nan)
    v[half:-half] = np.hypot(x[2 * half:] - x[:-2 * half], y[2 * half:] - y[:-2 * half]) / (2 * half * dt)
    return v


def yaw_rate_of(g, dt=DT, half=2):
    w = np.full_like(g['yaw'], np.nan)
    w[half:-half] = (g['yaw'][2 * half:] - g['yaw'][:-2 * half]) / (2 * half * dt)
    return w


def path_len(g, moving, step=5):
    """Path length on every `step`-th grid sample, counting only steps that are moving at both ends."""
    x, y, m = g['x'][::step], g['y'][::step], moving[::step]
    d = np.hypot(np.diff(x), np.diff(y))
    ok = m[1:] & m[:-1] & np.isfinite(d)
    return float(np.sum(d[ok]))


def runs_of(mask):
    """[(i0, i1)] inclusive index runs where mask is True."""
    out, i0 = [], None
    for i, m in enumerate(mask):
        if m and i0 is None:
            i0 = i
        elif not m and i0 is not None:
            out.append((i0, i - 1))
            i0 = None
    if i0 is not None:
        out.append((i0, len(mask) - 1))
    return out


def heading_fit(gs, gr, moving, tg, win=10):
    """Yaw increments over non-overlapping windows: dpsi_src = s * dpsi_ref + b * dt (moving windows) -> s, b (rad/s);
    still windows: mean drift rate (rad/s). None if the reference turned < 90 deg while moving."""
    A, z, still = [], [], []
    for i in range(0, len(tg) - win, win):
        j = i + win
        ds, dr = gs['yaw'][j] - gs['yaw'][i], gr['yaw'][j] - gr['yaw'][i]
        if not (np.isfinite(ds) and np.isfinite(dr)):
            continue
        dt = tg[j] - tg[i]
        if moving[i:j + 1].all():
            A.append((dr, dt))
            z.append(ds)
        elif not moving[i:j + 1].any():
            still.append((ds - dr) / dt)
    res = dict(still_drift_deg_per_min=float(np.degrees(np.mean(still)) * 60) if still else None)
    turned = float(np.degrees(np.sum(np.abs([a[0] for a in A])))) if A else 0.0
    res['turned_deg'] = turned
    if len(A) < 5 or turned < 90.0:
        res.update(scale=None, bias_deg_s=None, method=None)
        return res
    dr = np.array([a[0] for a in A])
    ratio = float(np.sum(z) / np.sum(dr)) if abs(np.sum(dr)) > math.radians(45) else None
    res['ratio'] = ratio
    if np.std(dr) < 0.3 * np.mean(np.abs(dr)):
        # turn rate nearly constant (circles): scale and bias are inseparable -> turned-angle ratio only
        res.update(scale=ratio, bias_deg_s=None, method='ratio (constant turn rate: bias not separable)',
                   deg_per_360=None if ratio is None else float((ratio - 1.0) * 360.0))
        return res
    sol, *_ = np.linalg.lstsq(np.array(A), np.array(z), rcond=None)
    res.update(scale=float(sol[0]), bias_deg_s=float(np.degrees(sol[1])), method='fit dpsi = s dpsi_ref + b dt',
               deg_per_360=float((sol[0] - 1.0) * 360.0))
    return res


def closure_of(g, i0, i1, pad=3):
    """Start pose (median over the still samples before i0) vs end pose (after i1)."""
    a = slice(max(0, i0 - 10), max(1, i0 - pad + 1))
    b = slice(min(len(g['x']) - 1, i1 + pad), len(g['x']))
    xs, ys = np.nanmedian(g['x'][a]), np.nanmedian(g['y'][a])
    xe, ye = np.nanmedian(g['x'][b]), np.nanmedian(g['y'][b])
    ya, yb = np.nanmedian(g['yaw'][a]), np.nanmedian(g['yaw'][b])
    if not np.isfinite([xs, ys, xe, ye, ya, yb]).all():
        return None
    return dict(distance_m=float(math.hypot(xe - xs, ye - ys)), heading_deg=float(np.degrees(wrap(yb - ya))),
                vector=(float(xe - xs), float(ye - ys)))


def compare(gs, gr, tg, moving, i0, i1, ref_path):
    """Errors of an anchored source grid gs vs the reference grid gr over [i0, end]."""
    sl = slice(i0, len(tg))
    e = np.hypot(gs['x'][sl] - gr['x'][sl], gs['y'][sl] - gr['y'][sl])
    h = np.degrees(gs['yaw'][sl] - gr['yaw'][sl])
    ok = np.isfinite(e)
    if ok.sum() < 5:
        return None
    k_end = min(len(tg) - 1, i1 + 5) - i0
    good = np.nonzero(ok[:k_end + 1])[0]
    k_end = int(good[-1]) if len(good) else int(np.nonzero(ok)[0][-1])
    end_e, end_h = float(e[k_end]), float(h[k_end])
    return dict(rms_m=float(np.sqrt(np.mean(e[ok] ** 2))), max_m=float(np.max(e[ok])), end_m=end_e,
                cm_per_m=100.0 * end_e / ref_path if ref_path > 0.5 else None,
                end_heading_deg=end_h, heading_deg_per_m=end_h / ref_path if ref_path > 0.5 else None,
                max_heading_deg=float(np.nanmax(np.abs(h))), err_series=e, head_series=h)


def brake_windows(times, phases):
    """t1b converter phase samples -> [t] where the phase becomes STOP_BRAKE."""
    out, prev = [], None
    for t, p in zip(times, phases):
        if p == 'STOP_BRAKE' and prev != 'STOP_BRAKE':
            out.append(t)
        prev = p
    return out


# ---------------------------------------------------------------- grids, walls, ICP

class Grid:
    def __init__(self, xmin, ymin, xmax, ymax, res=RES):
        self.res, self.x0, self.y0 = res, xmin, ymin
        self.nx, self.ny = int(math.ceil((xmax - xmin) / res)), int(math.ceil((ymax - ymin) / res))

    def extent(self):
        return (self.x0, self.x0 + self.nx * self.res, self.y0, self.y0 + self.ny * self.res)

    def counts(self, x, y):
        ix = np.floor((np.asarray(x) - self.x0) / self.res).astype(np.int64)
        iy = np.floor((np.asarray(y) - self.y0) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return np.bincount(iy[ok] * self.nx + ix[ok], minlength=self.nx * self.ny).reshape(self.ny, self.nx)

    def centres(self, mask):
        iy, ix = np.nonzero(mask)
        return np.column_stack([self.x0 + (ix + 0.5) * self.res, self.y0 + (iy + 0.5) * self.res])

    def cell_xy(self):
        xs = self.x0 + (np.arange(self.nx) + 0.5) * self.res
        ys = self.y0 + (np.arange(self.ny) + 0.5) * self.res
        return np.meshgrid(xs, ys)


def sample_pgm(grid, pgm, T):
    """slam map (w, h, pixels, res, origin) seen through T (map frame -> common frame) -> common-grid image with
    0 occupied, 254 free, 205 unknown (nearest neighbour, inverse mapping: no holes)."""
    w, h, pix, res, origin = pgm
    img = np.frombuffer(pix, dtype=np.uint8).reshape(h, w)
    X, Y = grid.cell_xy()
    c, s = math.cos(T[2]), math.sin(T[2])
    dx, dy = X - T[0], Y - T[1]
    mx, my = c * dx + s * dy, -s * dx + c * dy
    col = np.floor((mx - origin[0]) / res).astype(np.int64)
    row = h - 1 - np.floor((my - origin[1]) / res).astype(np.int64)
    ok = (col >= 0) & (col < w) & (row >= 0) & (row < h)
    out = np.full(X.shape, 205, np.uint8)
    out[ok] = img[row[ok], col[ok]]
    return out


def nn_dist(a, b, chunk=2048):
    """Nearest-neighbour distance and index of every point of a in b (brute force in chunks, no scipy)."""
    d_out, i_out = np.empty(len(a)), np.empty(len(a), np.int64)
    bb = (b ** 2).sum(1)
    for k in range(0, len(a), chunk):
        p = a[k:k + chunk]
        d2 = (p ** 2).sum(1)[:, None] + bb[None, :] - 2.0 * p @ b.T
        j = np.argmin(d2, axis=1)
        i_out[k:k + chunk] = j
        d_out[k:k + chunk] = np.sqrt(np.maximum(d2[np.arange(len(p)), j], 0.0))
    return d_out, i_out


def normals(pts, k=8, chunk=1024):
    """Unit normal of every point from the PCA of its k nearest neighbours (brute force in chunks)."""
    out = np.zeros_like(pts)
    pp = (pts ** 2).sum(1)
    for i in range(0, len(pts), chunk):
        p = pts[i:i + chunk]
        d2 = pp[None, :] + (p ** 2).sum(1)[:, None] - 2.0 * p @ pts.T
        nb = np.argpartition(d2, min(k, len(pts) - 1), axis=1)[:, :k + 1]
        q = pts[nb] - pts[nb].mean(1, keepdims=True)
        cov = np.einsum('nki,nkj->nij', q, q)
        w, v = np.linalg.eigh(cov)
        out[i:i + chunk] = v[:, :, 0]
    return out


def icp(src, dst, init=(0.0, 0.0, 0.0), iters=40, dmax=(0.8, 0.4, 0.2, 0.1), dst_n=None):
    """2D point-to-line ICP, src -> dst (dst normals from local PCA). -> (T, median nn distance, share within 0.10 m).
    Point-to-point ICP stalls on walls sampled at the grid spacing (self-test); point-to-line does not."""
    T = tuple(init)
    nrm = normals(dst) if dst_n is None else dst_n
    sched = [dmax[min(len(dmax) - 1, i * len(dmax) // iters)] for i in range(iters)]
    for dm in sched:
        x, y = apply_tr(T, src[:, 0], src[:, 1])
        p = np.column_stack([x, y])
        d, j = nn_dist(p, dst)
        m = d < dm
        if m.sum() < 10:
            break
        P, Q, N = p[m], dst[j[m]], nrm[j[m]]
        A = np.column_stack([N[:, 0], N[:, 1], N[:, 1] * P[:, 0] - N[:, 0] * P[:, 1]])
        bvec = -np.einsum('ij,ij->i', N, P - Q)
        sol, *_ = np.linalg.lstsq(A, bvec, rcond=None)
        tx, ty, th = sol
        c, s = math.cos(th), math.sin(th)
        T = (c * T[0] - s * T[1] + tx, s * T[0] + c * T[1] + ty, T[2] + th)   # (th, t) o T, about the origin
        if abs(th) < 1e-6 and math.hypot(tx, ty) < 1e-5:
            break
    x, y = apply_tr(T, src[:, 0], src[:, 1])
    d, _ = nn_dist(np.column_stack([x, y]), dst)
    return T, float(np.median(d)), float(np.mean(d < 0.10))


def fit_lines(pts, max_lines=8, min_len=1.5, tol=0.06, gap=0.35, iters=600, seed=0):
    """Sequential RANSAC on wall cell centres -> [dict(p0, d (unit dir), n (unit normal), length)], longest first."""
    rng = np.random.default_rng(seed)
    rest, lines = pts.copy(), []
    for _ in range(max_lines * 3):
        if len(lines) >= max_lines or len(rest) < 30:
            break
        best, best_n = None, 0
        for _ in range(iters):
            i, j = rng.integers(0, len(rest), 2)
            v = rest[j] - rest[i]
            L = math.hypot(*v)
            if not 0.3 < L < 4.0:
                continue
            n = np.array([-v[1], v[0]]) / L
            cnt = int(np.sum(np.abs((rest - rest[i]) @ n) < tol))
            if cnt > best_n:
                best_n, best = cnt, (rest[i], n)
        if best is None:
            break
        p, n = best
        inl = rest[np.abs((rest - p) @ n) < tol]
        c = inl.mean(0)
        u, s_, vt = np.linalg.svd(inl - c)
        d = vt[0]
        n = np.array([-d[1], d[0]])
        inl = rest[np.abs((rest - c) @ n) < tol]
        s = np.sort((inl - c) @ d)
        breaks = np.nonzero(np.diff(s) > gap)[0]
        starts = np.concatenate([[0], breaks + 1])
        ends = np.concatenate([breaks, [len(s) - 1]])
        k = int(np.argmax(s[ends] - s[starts]))
        s0, s1 = s[starts[k]], s[ends[k]]
        rm = (np.abs((rest - c) @ n) < 2.5 * tol) & ((rest - c) @ d >= s0 - 0.05) & ((rest - c) @ d <= s1 + 0.05)
        if s1 - s0 >= min_len:
            lines.append(dict(p0=c + s0 * d, d=d, n=n, length=float(s1 - s0)))
        rest = rest[~rm] if rm.any() else rest[np.abs((rest - c) @ n) >= tol]
    return sorted(lines, key=lambda ln: -ln['length'])


def wall_profile(pts, ln, band=BAND, bin_m=BIN, res=RES):
    """Wall cells within +/- band of a reference line: per along-wall bin the thickness (max - min offset + res) and
    whether the cells split into two strands (an empty gap > DOUBLE_GAP inside the bin)."""
    rel = pts - ln['p0']
    s, o = rel @ ln['d'], rel @ ln['n']
    sel = (np.abs(o) < band) & (s >= 0) & (s <= ln['length'])
    nb = max(1, int(ln['length'] // bin_m))
    th, dbl, offs = [], 0, []
    b = np.floor(s[sel] / bin_m).astype(int)
    oo = o[sel]
    for k in range(nb):
        v = np.sort(oo[b == k])
        if len(v) == 0:
            continue
        th.append(v[-1] - v[0] + res)
        offs.append(np.median(v))
        if len(v) > 1 and np.max(np.diff(v)) > DOUBLE_GAP + 1e-6:
            dbl += 1
    if not th:
        return dict(coverage=0.0, thickness_m=None, doubled_share=None, offset_m=None)
    return dict(coverage=len(th) / nb, thickness_m=float(np.median(th)), thickness_p90_m=float(np.percentile(th, 90)),
                doubled_share=dbl / len(th), offset_m=float(np.median(offs)))


def parallel_pairs(lines, max_deg=5.0, wmin=0.5, wmax=4.0, overlap_min=1.0):
    """Pairs of reference walls facing each other: nearly parallel, 0.5-4 m apart, overlapping >= 1 m along
    (longest overlap first)."""
    out = []
    for i in range(len(lines)):
        for j in range(i + 1, len(lines)):
            a, b = lines[i], lines[j]
            if abs(float(a['d'] @ b['d'])) < math.cos(math.radians(max_deg)):
                continue
            sep = float((b['p0'] + 0.5 * b['length'] * b['d'] - a['p0']) @ a['n'])
            if not wmin <= abs(sep) <= wmax:
                continue
            sb = sorted([float((b['p0'] - a['p0']) @ a['d']), float((b['p0'] + b['length'] * b['d'] - a['p0']) @ a['d'])])
            ov = min(a['length'], sb[1]) - max(0.0, sb[0])
            if ov >= overlap_min:
                out.append((i, j, abs(sep), ov))
    return sorted(out, key=lambda p: -p[3])


def lane_width(pts, lines, pair, band=BAND):
    """Distance between the two walls of a pair in one map, measured along the first wall's normal."""
    i, j = pair[0], pair[1]
    pos = []
    for k in (i, j):
        ln = lines[k]
        rel = pts - ln['p0']
        s, o = rel @ ln['d'], rel @ ln['n']
        sel = (np.abs(o) < band) & (s >= 0) & (s <= ln['length'])
        if sel.sum() < 5:
            return None
        pos.append(float(np.median((pts[sel] - lines[i]['p0']) @ lines[i]['n'])))
    return abs(pos[1] - pos[0])


def scan_points(scan, idx, poses, lidar):
    """Scans idx projected at base poses (resample() dict at the scan times; NaN = no pose, skipped) with the
    base -> laser offset -> (N, 2) points."""
    ang = scan['a0'] + scan['inc'] * np.arange(scan['r'].shape[1])
    ca, sa = np.cos(ang), np.sin(ang)
    out = []
    for k, x, y, yaw in zip(idx, poses['x'], poses['y'], poses['yaw']):
        if not np.isfinite(x):
            continue
        r = scan['r'][k]
        ok = np.isfinite(r) & (r > MIN_RANGE) & (r < MAX_RANGE)
        lx, ly = r[ok] * ca[ok], r[ok] * sa[ok]
        c, s = math.cos(yaw + lidar[2]), math.sin(yaw + lidar[2])
        ox = x + math.cos(yaw) * lidar[0] - math.sin(yaw) * lidar[1]
        oy = y + math.sin(yaw) * lidar[0] + math.cos(yaw) * lidar[1]
        out.append(np.column_stack([ox + c * lx - s * ly, oy + s * lx + c * ly]))
    return np.concatenate(out) if out else np.zeros((0, 2))


# ================================================================ analysis of one run (pure; used by the self-test)

def analyse(run, tracks, ref_key, scan, lidar, vesc, brakes, slam_maps, notes, out, nis=None, extra=None):
    """tracks: key -> track (own frame). vesc: dict(t, v) or None. slam_maps: key -> (w, h, pix, res, origin) in that
    variant's own map frame. Writes maps.png, errors.png; returns the summary dict."""
    S = dict(run=run, notes=list(notes), reference=ref_key, sources=[k for k, _, _ in SOURCES if k in tracks],
             extra=extra or {})
    if ref_key not in tracks:
        alt = next((k for k in ('truth', 'slam_rf2o_on', 'slam_c1_on', 'rf2o', 'c1', 'ekf_rec') if k in tracks), None)
        if ref_key != 'auto' or alt not in ('truth', 'slam_rf2o_on'):
            S['notes'].append('reference %s not available: using %s instead (%s)' % (
                ref_key, alt, 'ground truth' if alt == 'truth' else 'SLAM' if alt and alt.startswith('slam')
                else 'NOT a SLAM map: errors are only between sources'))
        ref_key = S['reference'] = alt
    if ref_key is None or len(tracks) < 2:
        S['notes'].append('fewer than two tracks (%s): nothing to compare' % (', '.join(tracks) or 'none'))
        S['failed'] = True
        return S
    ref = tracks[ref_key]
    # motion bounds: first / last sample farther than 5 cm from the first / last pose of the reference odometry
    base = tracks.get('truth') or tracks.get('rf2o') or tracks.get('c1') or ref
    b = hlm.still_bounds(list(zip(base['t'], base['x'], base['y'], base['yaw'])))
    t0 = max(min(tr['t'][0] for tr in tracks.values()), ref['t'][0])
    t1 = min(ref['t'][-1], max(tr['t'][-1] for tr in tracks.values()))
    if b is None:
        S['notes'].append('the car never moved (RF2O / reference): no comparison')
        return S
    tg = np.arange(max(t0, b[0] - 3.0), min(t1, b[1] + 3.0), DT)
    i0 = int(np.searchsorted(tg, b[0]))
    i1 = int(min(len(tg) - 1, np.searchsorted(tg, b[1])))
    t_a = tg[max(0, i0 - 3)]
    G, A, Ts = {}, {}, {}
    for k, tr in tracks.items():
        ta_k = max(t_a, tr['t'][0] + 0.2, ref['t'][0] + 0.2)
        if tr['t'][-1] < tg[i1] - 1.0 or ta_k > tg[i1]:
            S['notes'].append('%s does not cover the motion (%.1f..%.1f s vs %.1f..%.1f s): skipped' % (
                k, tr['t'][0] - tg[0], tr['t'][-1] - tg[0], t_a - tg[0], tg[i1] - tg[0]))
            continue
        if ta_k > t_a + 0.5:
            S['notes'].append('%s starts %.1f s after the motion start: anchored there' % (k, ta_k - t_a))
        A[k], Ts[k] = anchored(tr, ref, ta_k)
        G[k] = resample(A[k], tg)
    gr = G[ref_key]
    v_ref = speed_of(gr)
    v_vesc = np.interp(tg, vesc['t'], np.abs(vesc['v'])) if vesc is not None else np.zeros_like(tg)
    moving = (v_vesc > MOVE_V) | (np.nan_to_num(v_ref) > 0.08)
    moving[:max(0, i0 - 2)] = False
    moving[min(len(tg), i1 + 3):] = False
    ref_path = path_len(gr, moving)
    S['motion'] = dict(start_s=float(b[0] - tg[0]), end_s=float(b[1] - tg[0]), duration_s=float(b[1] - b[0]),
                       ref_path_m=ref_path, moving_s=float(moving.sum() * DT))
    # ---------- distance
    dist = {k: path_len(G[k], moving) for k in G}
    if vesc is not None:
        m = (vesc['t'] >= tg[0]) & (vesc['t'] <= tg[-1])
        tv, vv = vesc['t'][m], np.abs(vesc['v'][m])
        mv = np.interp(tv, tg, moving.astype(float)) > 0.5
        dist['vesc_integral'] = float(np.sum(0.5 * (vv[1:] + vv[:-1]) * np.diff(tv) * mv[1:]))
    S['distance_m'] = dist
    if vesc is not None:
        carried = runs_of(moving & (np.nan_to_num(v_ref) > 0.10) & (v_vesc < 0.02))
        carried = [(a_, c_) for a_, c_ in carried if (c_ - a_) * DT >= 1.0]
        cm = float(sum(path_len(dict(x=gr['x'][a_:c_ + 1], y=gr['y'][a_:c_ + 1]),
                                np.ones(c_ - a_ + 1, bool), step=1) for a_, c_ in carried))
        S['carried'] = dict(n=len(carried), seconds=float(sum((c_ - a_) * DT for a_, c_ in carried)), metres=cm,
                            at_s=[float(tg[a_] - tg[0]) for a_, _ in carried])
        if carried and cm > 0.3:
            S['notes'].append('%d segment(s), %.1f s, %.2f m where the reference moved but the VESC read ~0 (car carried '
                              'or pushed with the wheels off, at %s s): VESC-based tracks (a, b, d, SLAM with C1) drift '
                              'there by construction; their errors in this run are not sensor errors.' % (
                                  len(carried), S['carried']['seconds'], cm,
                                  ', '.join('%.0f' % v for v in S['carried']['at_s'][:6])))
    S['vesc_invalid'] = bool('vesc_integral' in dist and ref_path > 1.0 and
                             not 0.5 < dist['vesc_integral'] / ref_path < 1.5)
    if S['vesc_invalid']:
        S['notes'].append('VESC distance %.2f m vs reference %.2f m: the car was carried / pushed (VESC unpowered or '
                          'wheels off the floor) or the VESC speed is missing. The VESC-based sources (a), (b), (d) '
                          'and SLAM with C1 are NOT valid in this run; C1 trusts 0 ERPM as standstill.' % (
                              dist['vesc_integral'], ref_path))
    gain = (extra or {}).get('gain', 8414.0)
    if 'vesc_integral' in dist and ref_path > 1.0:
        S['implied_gain_distance'] = gain * dist['vesc_integral'] / ref_path
    # cruise speed ratios (reference speed 0.15-0.8 m/s, small yaw rate)
    w_ref = yaw_rate_of(gr)
    cruise = moving & (np.nan_to_num(v_ref) > 0.15) & (np.nan_to_num(v_ref) < 0.8) & (np.abs(np.nan_to_num(w_ref)) < 0.15)
    acc = np.abs(np.gradient(np.nan_to_num(v_ref), DT))
    steady = moving & (np.nan_to_num(v_ref) > 0.15) & (np.nan_to_num(v_ref) < 0.8) & (acc < 0.15)
    use = cruise if cruise.sum() > 20 else steady
    S['cruise_s'] = float(cruise.sum() * DT)
    S['speed_ratio_basis'] = 'straight cruise' if use is cruise else 'steady speed incl. turns (%.0f s)' % (
        steady.sum() * DT)
    ratios = {}
    if use.sum() > 20:
        if vesc is not None:
            ratios['vesc'] = float(np.median(v_vesc[use] / v_ref[use]))
            S['implied_gain_cruise'] = gain * ratios['vesc']
        for k in G:
            if k != ref_key:
                vs = speed_of(G[k])
                ok = use & np.isfinite(vs)
                if ok.sum() > 20:
                    ratios[k] = float(np.median(vs[ok] / v_ref[ok]))
    S['cruise_speed_ratio'] = ratios
    # ---------- errors, heading
    err, heads = {}, {}
    for k in G:
        if k == ref_key:
            continue
        c = compare(G[k], gr, tg, moving, i0, i1, ref_path)
        if c:
            err[k] = c
        heads[k] = heading_fit(G[k], gr, moving, tg)
    S['errors'] = {k: {kk: vv for kk, vv in v.items() if not kk.endswith('_series')} for k, v in err.items()}
    S['heading_fit'] = heads
    # pairwise RMS between sources (anchored at the same start)
    keys = [k for k in G]
    S['pairwise_rms_m'] = {a + '|' + b_: float(np.sqrt(np.nanmean(
        (G[a]['x'][i0:] - G[b_]['x'][i0:]) ** 2 + (G[a]['y'][i0:] - G[b_]['y'][i0:]) ** 2)))
        for ai, a in enumerate(keys) for b_ in keys[ai + 1:]}
    # ---------- return to start
    rc = closure_of(gr, i0, i1) or dict(distance_m=float('nan'), heading_deg=float('nan'))
    S['ref_closure'] = rc
    S['returned'] = bool(rc['distance_m'] < RETURN_M)
    if S['returned']:
        S['closure'] = {k: c for k in G for c in [closure_of(G[k], i0, i1)] if c}
    # ---------- braking and tight turns
    br = []
    for tb in brakes or []:
        if not tg[0] <= tb <= tg[-1] - 2.0:
            continue
        i = int(np.searchsorted(tg, tb))
        if np.nan_to_num(v_ref[i]) < 0.15 and v_vesc[i] < 0.15:
            continue
        j = min(len(tg) - 1, i + 20)
        row = dict(t=float(tb - tg[0]), v_ref=float(np.nan_to_num(v_ref[i])))
        for k in G:
            d = math.hypot(G[k]['x'][j] - G[k]['x'][i], G[k]['y'][j] - G[k]['y'][i])
            row[k] = float(d)
        br.append(row)
    S['brakes'] = br
    if br:
        S['brake_summary'] = {k: dict(mean_cm=float(100 * np.mean([r[k] - r[ref_key] for r in br])),
                                      ref_mean_cm=float(100 * np.mean([r[ref_key] for r in br])))
                              for k in G if k != ref_key and all(np.isfinite(r[k]) for r in br)}
    tight = runs_of(moving & (np.abs(np.nan_to_num(w_ref)) > TURN_W))
    tight = [(a, c) for a, c in tight if (c - a) * DT >= TURN_MIN_S]
    ts = {}
    for k in G:
        if k == ref_key:
            continue
        num = den = 0.0
        derr = []
        for a, c in tight:
            ds, dr = G[k]['yaw'][c] - G[k]['yaw'][a], gr['yaw'][c] - gr['yaw'][a]
            if np.isfinite(ds) and np.isfinite(dr):
                num += ds * np.sign(dr)
                den += abs(dr)
                e0 = math.hypot(G[k]['x'][a] - gr['x'][a], G[k]['y'][a] - gr['y'][a])
                e1 = math.hypot(G[k]['x'][c] - gr['x'][c], G[k]['y'][c] - gr['y'][c])
                derr.append(e1 - e0)
        if den > 0:
            ts[k] = dict(yaw_scale=num / den, err_growth_cm_per_turn=float(100 * np.mean(derr)))
    S['tight_turns'] = dict(n=len(tight), seconds=float(sum((c - a) * DT for a, c in tight)),
                            turned_deg=float(np.degrees(sum(abs(gr['yaw'][c] - gr['yaw'][a]) for a, c in tight))),
                            per_source=ts)
    if nis:
        S['nis'] = nis
    # ---------- maps
    sel = scan_select(scan, tg, moving) if scan is not None else []
    grid = None
    if scan is not None and len(sel):
        pts_ref = scan_points(scan, sel, resample(A[ref_key], scan['t'][sel]), lidar)
        lo, hi = np.percentile(pts_ref, 0.5, axis=0) - 1.0, np.percentile(pts_ref, 99.5, axis=0) + 1.0
        hi = np.minimum(hi, lo + 40.0)
        grid = Grid(lo[0], lo[1], hi[0], hi[1])
    imgs = {}
    if grid is not None:
        for k in ODOM_KEYS + [ref_key]:
            if k in A and ('proj_' + k) not in imgs:
                pts = pts_ref if k == ref_key else scan_points(scan, sel, resample(A[k], scan['t'][sel]), lidar)
                imgs['proj_' + k] = ('hits', grid.counts(pts[:, 0], pts[:, 1]))
        for k, pg in slam_maps.items():
            if k in Ts:
                imgs['map_' + k] = ('pgm', sample_pgm(grid, pg, Ts[k]))
    walls = {}
    if imgs:
        wall_of = {k: (im >= HIT_MIN) if kind == 'hits' else (im == 0) for k, (kind, im) in imgs.items()}
        ref_pts = grid.centres(wall_of['map_' + ref_key] if 'map_' + ref_key in imgs else wall_of['proj_' + ref_key])
        lines = fit_lines(ref_pts) if len(ref_pts) > 50 else []
        pairs = parallel_pairs(lines)
        for k, wm in wall_of.items():
            pts = grid.centres(wm)
            prof = [wall_profile(pts, ln) for ln in lines]
            good = [p for p in prof if p['thickness_m'] is not None]
            walls[k] = dict(
                wall_cells=int(wm.sum()),
                thickness_m=float(np.median([p['thickness_m'] for p in good])) if good else None,
                doubled_share=float(np.mean([p['doubled_share'] for p in good])) if good else None,
                coverage=float(np.mean([p['coverage'] for p in prof])) if prof else None,
                lane_widths_m=[lane_width(pts, lines, pr) for pr in pairs[:3]])
        S['walls'] = dict(n_lines=len(lines), line_lengths_m=[ln['length'] for ln in lines],
                          pairs=[dict(i=p[0], j=p[1], sep_m=p[2], overlap_m=p[3]) for p in pairs[:3]],
                          per_map=walls)
        np.savez_compressed(out / 'ref_walls.npz', pts=ref_pts, res=RES)
    plot_maps(out / 'maps.png', run, grid, imgs, A, ref_key, S, t_a)
    plot_errors(out / 'errors.png', run, tg, G, ref_key, err, moving, S)
    return S


def scan_select(scan, tg, moving, step=2, still_every=15):
    """Every `step`-th scan while moving, one in `still_every` while still, inside the grid's time span."""
    t = scan['t']
    ok = (t >= tg[0]) & (t <= tg[-1])
    mv = np.interp(t, tg, moving.astype(float)) > 0.5
    idx = np.arange(len(t))
    return idx[ok & ((mv & (idx % step == 0)) | (~mv & (idx % still_every == 0)))]


# ================================================================ plots

def plot_maps(png, run, grid, imgs, A, ref_key, S, t_a):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    order = [('proj_' + k, k) for k in ODOM_KEYS + [ref_key]] + [('map_' + k, k) for k in
                                                                 ('slam_rf2o_off', 'slam_rf2o_on', 'slam_c1_off',
                                                                  'slam_c1_on')]
    pans = [(ik, k) for ik, k in order if ik in imgs]
    if grid is None or not pans:
        return
    ncol = 5
    nrow = (len(pans) + ncol - 1) // ncol
    ext = grid.extent()
    asp = (ext[3] - ext[2]) / max(1e-6, ext[1] - ext[0])
    fw = 4.2
    fig, axes = plt.subplots(nrow, ncol, figsize=(fw * ncol, max(2.6, fw * asp) * nrow + 0.8), dpi=72, squeeze=False)
    for ax in axes.flat[len(pans):]:
        ax.axis('off')
    W = S.get('walls', {}).get('per_map', {})
    for ax, (ik, k) in zip(axes.flat, pans):
        kind, im = imgs[ik]
        if kind == 'hits':
            show = np.where(im >= HIT_MIN, 0, np.where(im > 0, 170, 250)).astype(np.uint8)
        else:
            show = np.where(im == 0, 0, np.where(im == 254, 235, 250)).astype(np.uint8)
        ax.imshow(show, cmap='gray', vmin=0, vmax=255, origin='lower', extent=ext, interpolation='nearest')
        if ref_key in A and k != ref_key:
            ax.plot(A[ref_key]['x'], A[ref_key]['y'], '-', color='0.6', lw=0.8)
        if k in A:
            ax.plot(A[k]['x'], A[k]['y'], '-', color=COLOR.get(k, 'r'), lw=1.2)
        w = W.get(ik, {})
        e = S.get('errors', {}).get(k)
        sub = []
        if e:
            sub.append('RMS %.2f m, end %.2f m' % (e['rms_m'], e['end_m']))
        elif k == ref_key:
            sub.append('REFERENCE path')
        if w.get('thickness_m') is not None:
            sub.append('walls %.0f cm, doubled %.0f %%' % (100 * w['thickness_m'], 100 * w['doubled_share']))
        title = ('%s\n%s' % ('scans at ' + LABEL.get(k, k) + ' pose' if kind == 'hits' else LABEL.get(k, k),
                             ' | '.join(sub)))
        ax.set_title(title, fontsize=8)
        ax.set_aspect('equal')
        ax.tick_params(labelsize=6)
        ax.set_xlim(ext[0], ext[1])
        ax.set_ylim(ext[2], ext[3])
        bx, by = ext[0] + 0.3, ext[2] + 0.3
        ax.plot([bx, bx + 1.0], [by, by], '-', lw=3, color='tab:blue')
    fig.suptitle('%s: map drawn by each source (same grid, same scale, reference frame; black = wall, grey line = '
                 'reference path). Reference = %s%s' % (run, LABEL.get(ref_key, ref_key),
                                                       '' if ref_key == 'truth' else ' (not ground truth)'), fontsize=9)
    fig.tight_layout()
    fig.savefig(png)
    plt.close(fig)


def plot_errors(png, run, tg, G, ref_key, err, moving, S):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2), dpi=72)
    tt = tg - tg[0]
    for k, _, c in SOURCES:
        if k not in G:
            continue
        lw = 2.0 if k == ref_key else 1.0
        ax[0].plot(G[k]['x'], G[k]['y'], '-', color=c, lw=lw, label=LABEL[k] + (' = REF' if k == ref_key else ''))
        if k in err:
            ax[1].plot(tt[len(tt) - len(err[k]['err_series']):], err[k]['err_series'], '-', color=c, lw=1)
            ax[2].plot(tt[len(tt) - len(err[k]['head_series']):], err[k]['head_series'], '-', color=c, lw=1)
    ax[0].set_aspect('equal')
    ax[0].legend(fontsize=6, loc='best')
    ax[0].set_title('trajectories, anchored at the motion start', fontsize=9)
    ax[1].set_title('position error vs reference (m)', fontsize=9)
    ax[2].set_title('heading error vs reference (deg)', fontsize=9)
    for a in ax[1:]:
        a.set_xlabel('time (s)', fontsize=8)
        ylo, yhi = a.get_ylim()
        a.fill_between(tt, ylo, yhi, where=moving, color='0.9', zorder=0, step='mid')
        a.set_ylim(ylo, yhi)
    for a in ax:
        a.tick_params(labelsize=7)
        a.grid(alpha=0.3)
    fig.suptitle('%s (grey band = moving; reference = %s%s)' % (run, LABEL.get(ref_key, ref_key),
                 '' if ref_key == 'truth' else ', not ground truth'), fontsize=9)
    fig.tight_layout()
    fig.savefig(png)
    plt.close(fig)


# ================================================================ markdown

def f(v, fmt='%.2f', none='-'):
    return none if v is None or (isinstance(v, float) and not math.isfinite(v)) else fmt % v


def summary_md(S):
    L = ['## %s' % S['run'], '']
    for n in S.get('notes', []):
        L.append('- note: %s' % n)
    m = S.get('motion')
    if not m:
        return '\n'.join(L) + '\n'
    L.append('- moving %.1f s, reference path %.2f m; reference = %s; returned to start: %s (reference closure '
             '%.2f m / %+.1f deg)' % (m['moving_s'], m['ref_path_m'], S['reference'], 'yes' if S.get('returned') else
                                      'no', S['ref_closure']['distance_m'], S['ref_closure']['heading_deg']))
    d = S['distance_m']
    L.append('- distance (m): ' + ', '.join('%s %.2f' % (k, v) for k, v in d.items()) +
             ('; implied gain from distance %.0f, from cruise speed %s' % (
                 S['implied_gain_distance'], f(S.get('implied_gain_cruise'), '%.0f')) if S.get('implied_gain_distance')
              else ''))
    L.append('- speed ratio source / reference (%s, straight cruise %.0f s): ' % (S['speed_ratio_basis'], S['cruise_s']) +
             ', '.join('%s %.3f' % (k, v) for k, v in S['cruise_speed_ratio'].items()))
    L += ['', 'Errors vs the reference, every track anchored to it at the motion start. scale = source turn / '
              'reference turn (r = turned-angle ratio: constant turn rate, bias not separable).', '',
          '| source | RMS m | max m | end m | drift cm per m | end heading deg | deg per m | scale (deg per 360) | '
              'bias deg/s | still drift deg/min | closure m / deg |', '|---|---|---|---|---|---|---|---|---|---|---|']
    for k, lab, _ in SOURCES:
        e, h = S['errors'].get(k), S['heading_fit'].get(k, {})
        c = (S.get('closure') or {}).get(k)
        if k == S['reference']:
            L.append('| %s | REFERENCE | | | | | | | | | %s |' % (lab, '%.2f / %+.1f' % (c['distance_m'], c['heading_deg'])
                                                                if c else '-'))
            continue
        if not e:
            continue
        L.append('| %s | %.3f | %.3f | %.3f | %s | %+.1f | %s | %s | %s | %s | %s |' % (
            lab, e['rms_m'], e['max_m'], e['end_m'], f(e['cm_per_m'], '%.1f'), e['end_heading_deg'],
            f(e['heading_deg_per_m'], '%+.2f'),
            ('%.4f (%+.1f)%s' % (h['scale'], h['deg_per_360'], '' if h.get('bias_deg_s') is not None else ' r'))
            if h.get('scale') else '-', f(h.get('bias_deg_s'), '%+.3f'),
            f(h.get('still_drift_deg_per_min'), '%+.2f'), '%.2f / %+.1f' % (c['distance_m'], c['heading_deg']) if c else '-'))
    if S.get('brake_summary'):
        L.append('')
        L.append('- braking (%d events, 2 s after the brake command): reference moves %.1f cm; source - reference: %s' % (
            len(S['brakes']), next(iter(S['brake_summary'].values()))['ref_mean_cm'],
            ', '.join('%s %+.1f cm' % (k, v['mean_cm']) for k, v in S['brake_summary'].items())))
    tt = S.get('tight_turns', {})
    if tt.get('n'):
        L.append('- tight turns (%d, %.0f s, %.0f deg): yaw scale / position error growth per turn: %s' % (
            tt['n'], tt['seconds'], tt['turned_deg'], ', '.join('%s %.3f / %+.1f cm' % (
                k, v['yaw_scale'], v['err_growth_cm_per_turn']) for k, v in tt['per_source'].items())))
    if S.get('nis'):
        L.append('- C1 NIS mean / p95 / >3.84 and innovation mean: ' + '; '.join(
            '%s %.2f / %.2f / %.1f %% / %+.4f' % (k, v['mean'], v['p95'], 100 * v['share_over_3_84'], v['innov_mean'])
            for k, v in S['nis'].items() if v))
    W = S.get('walls')
    if W:
        L += ['', 'Walls: %d straight reference walls (%s m), %d facing pairs (%s m apart in the reference)' % (
            W['n_lines'], ', '.join('%.1f' % v for v in W['line_lengths_m']), len(W['pairs']),
            ', '.join('%.2f' % p['sep_m'] for p in W['pairs'])), '',
              '| map | wall cells | thickness cm | doubled % | coverage % | lane widths m |', '|---|---|---|---|---|---|']
        for k, w in W['per_map'].items():
            L.append('| %s | %d | %s | %s | %s | %s |' % (
                map_label(k), w['wall_cells'], pct(w['thickness_m']), pct(w['doubled_share']), pct(w['coverage']),
                ', '.join(f(x) for x in w['lane_widths_m']) or '-'))
    return '\n'.join(L) + '\n'


def pct(v):
    """metres -> cm or share -> %: both x 100."""
    return '-' if v is None else '%.0f' % (100 * v)


def map_label(k):
    kind, _, src = k.partition('_')
    return ('scans at %s pose' % LABEL.get(src, src)) if kind == 'proj' else 'slam_toolbox map: %s' % LABEL.get(src, src)


def run_key(name):
    import re
    m = re.search(r'\d{8}_\d{6}', name)
    return m.group(0) if m else name


def jsonable(o):
    if isinstance(o, dict):
        return {str(k): jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return jsonable(o.tolist())
    if isinstance(o, (np.floating, float)):
        return None if not math.isfinite(float(o)) else float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    return o


# ================================================================ ROS side (worker)

def stack_running():
    out = subprocess.run(['pgrep', '-af', '|'.join(CAR_STACK)], capture_output=True, text=True).stdout
    return [ln for ln in out.splitlines() if 'pgrep' not in ln]


def resolve(item, root):
    p = Path(item).expanduser()
    if p.exists():
        return p.resolve()
    for r in root:
        hits = sorted(Path(r).expanduser().glob(item + '*'))
        hits = [h for h in hits if (h / 'bag' / 'metadata.yaml').exists() or (h / 'metadata.yaml').exists()]
        if hits:
            return hits[0].resolve()
    raise SystemExit('run not found: %s (roots %s)' % (item, ', '.join(root)))


def copy_bag(folder, work):
    src = folder / 'bag' if (folder / 'bag' / 'metadata.yaml').exists() else folder
    dst = work / 'bag'
    if not (dst / 'metadata.yaml').exists():
        shutil.rmtree(dst, ignore_errors=True)
        shutil.copytree(src, dst, ignore=shutil.ignore_patterns('*.db3-shm', '*.db3-wal'))
    return dst


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def extract(data):
    X = {}
    sc = data.get('/scan') or []
    if sc:
        n = max(len(m.ranges) for _, m in sc)
        r = np.full((len(sc), n), np.nan, np.float32)
        for i, (_, m) in enumerate(sc):
            r[i, :len(m.ranges)] = np.asarray(m.ranges, np.float32)
        X['scan'] = dict(t=np.array([stamp(m) for _, m in sc]), r=r, a0=sc[0][1].angle_min, inc=sc[0][1].angle_increment)
    rf = data.get('/odom_rf2o') or []
    if rf:
        X['rf2o'] = track([stamp(m) for _, m in rf], [m.pose.pose.position.x for _, m in rf],
                          [m.pose.pose.position.y for _, m in rf], [hlm.yaw_of(m.pose.pose.orientation) for _, m in rf])
    core = data.get('/sensors/core') or []
    if core:
        X['core'] = dict(t=np.array([stamp(m) for _, m in core]), erpm=np.array([m.state.speed for _, m in core]))
    sv = data.get('/sensors/servo_position_command') or []
    if sv:
        X['servo'] = dict(t=np.array([t for t, _ in sv]), v=np.array([m.data for _, m in sv]),
                          source='/sensors/servo_position_command')
    st = data.get('/t1b_stop_converter/status') or []
    if st:
        ts, ph, srv = [], [], []
        for t, m in st:
            try:
                j = json.loads(m.data)
            except ValueError:
                continue
            ts.append(t)
            ph.append(j.get('phase'))
            srv.append(j.get('servo'))
        X['phase'] = (ts, ph)
        if 'servo' not in X and any(s is not None for s in srv):
            k = [i for i, s in enumerate(srv) if s is not None]
            X['servo'] = dict(t=np.array([ts[i] for i in k]), v=np.array([srv[i] for i in k], float),
                              source='/t1b_stop_converter/status servo')
    for key, tp in SIM_TOPICS.items():
        od = data.get(tp) or []
        if od and key == 'sim_wheel' and max(abs(m.pose.pose.position.x) + abs(m.pose.pose.position.y)
                                             for _, m in od) < 1e-6:
            # the sim VESC topic carries speed only (pose and yaw rate stay 0): a speed source, not a trajectory
            X['sim_speed'] = dict(t=np.array([stamp(m) for _, m in od]), v=np.array([m.twist.twist.linear.x
                                                                                     for _, m in od]))
            continue
        if od:
            X[key] = track([stamp(m) for _, m in od], [m.pose.pose.position.x for _, m in od],
                           [m.pose.pose.position.y for _, m in od], [hlm.yaw_of(m.pose.pose.orientation) for _, m in od])
    imu = data.get('/imu/data_raw') or []
    if imu:
        X['imu'] = dict(t=np.array([stamp(m) for _, m in imu]),
                        g=np.array([(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z) for _, m in imu]))
    return X


def lidar_offset(data):
    sc = data.get('/scan') or []
    laser = sc[0][1].header.frame_id.lstrip('/') if sc else 'laser'
    for topic in ('/tf_static', '/tf'):
        for _, m in (data.get(topic) or [])[:20000]:
            for tr in m.transforms:
                if tr.header.frame_id.lstrip('/').endswith('base_link') and tr.child_frame_id.lstrip('/') == laser:
                    return (tr.transform.translation.x, tr.transform.translation.y,
                            hlm.yaw_of(tr.transform.rotation)), '%s (%s -> %s)' % (topic, tr.header.frame_id, laser)
    p = vp.load()
    return (float(vp.get(p, 'lidar.x_m')), float(vp.get(p, 'lidar.y_m')), float(vp.get(p, 'lidar.yaw_rad'))), \
        'vehicle_params (no base_link -> laser in /tf_static)'


def bag_dir(folder):
    folder = Path(folder)
    return folder / 'bag' if (folder / 'bag' / 'metadata.yaml').exists() else folder


def bag_topics(folder):
    """metadata.yaml only (no ROS): {topic: (type, count)} or raises SystemExit with a readable reason."""
    import yaml
    b = bag_dir(folder)
    meta = b / 'metadata.yaml'
    if not b.is_dir():
        raise SystemExit('%s: not a bag folder (give the folder holding metadata.yaml, or its parent with bag/)' % b)
    if not meta.exists():
        dbs = sorted(b.glob('*.db3')) + sorted(b.glob('*.mcap'))
        raise SystemExit('%s: no metadata.yaml%s. The recording was probably not closed cleanly; on a copy run '
                         '"ros2 bag reindex <copy>" (Iron+) or re-record.' % (
                             b, ' (found %s)' % ', '.join(d.name for d in dbs) if dbs else ''))
    info = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
    return {t['topic_metadata']['name']: (t['topic_metadata']['type'], int(t['message_count']))
            for t in info['topics_with_message_count']}, info


def type_loads(tp):
    try:
        from rosidl_runtime_py.utilities import get_message
        get_message(tp)
        return True
    except Exception:  # noqa: BLE001 (any import failure = not available)
        return False


def rf2o_available():
    return shutil.which('ros2') is not None and subprocess.run(
        ['ros2', 'pkg', 'prefix', 'rf2o_laser_odometry'], capture_output=True).returncode == 0


def preflight(folder, rf2o_replay=True, check_types=True):
    """-> (lines, fatal or None, topics). What the bag allows, decided from metadata.yaml before any copy."""
    topics, info = bag_topics(folder)
    has = lambda tp: topics.get(tp, (None, 0))[1] > 0  # noqa: E731
    L = ['%s: %.0f s, %s, %d topics' % (folder, info['duration']['nanoseconds'] * 1e-9, info['storage_identifier'],
                                         len(topics))]
    for tp in ('/scan', '/odom_rf2o', '/sensors/core', '/sensors/servo_position_command', '/t1b_stop_converter/status',
               '/imu/data_raw', '/tf_static') + tuple(SIM_TOPICS.values()):
        L.append('  %-34s %s' % (tp, '%6d msgs' % topics[tp][1] if has(tp) else 'MISSING'))
    rf2o = has('/odom_rf2o') or (has('/scan') and rf2o_replay)
    plan = [('truth', has(SIM_TOPICS['truth']), 'simulator only'),
            ('wheel', has('/sensors/core') and (has('/sensors/servo_position_command') or
                                                has('/t1b_stop_converter/status')),
             'needs /sensors/core + servo command or converter status'),
            ('sim_wheel', has(SIM_TOPICS['sim_wheel']), 'simulator only'),
            ('vesc_gyro', has('/sensors/core') and has('/imu/data_raw'), 'needs /sensors/core + /imu/data_raw'),
            ('rf2o', rf2o, 'needs /odom_rf2o, or /scan for the offline replay'),
            ('ekf_rec', has(SIM_TOPICS['ekf_rec']), 'simulator only'),
            ('c1', has('/sensors/core') and has('/imu/data_raw') and rf2o, 'needs VESC + IMU + RF2O'),
            ('slam', has('/scan') and rf2o, 'needs /scan + RF2O')]
    L.append('  sources: ' + ', '.join(k + ('' if ok else ' (no: %s)' % why) for k, ok, why in plan
                                           if ok or not why.startswith('simulator')))
    if has('/scan') and not has('/odom_rf2o') and rf2o_replay:
        L.append('  RF2O will be replayed offline from /scan%s' % ('' if not check_types or rf2o_available() else
                 ' -- BUT rf2o_laser_odometry is not on the path: source ~/lakibeam_ws/install/setup.bash'))
    fatal = None
    n = sum(1 for k, ok, _ in plan if ok and k != 'slam')
    if n < 2:
        fatal = 'only %d trajectory source in this bag (%s): nothing to compare. Needs two of: /odom_rf2o or /scan, ' \
                '/sensors/core (+ /imu/data_raw), /ego_racecar/odom' % (n, ', '.join(k for k, ok, _ in plan if ok) or
                                                                        'none')
    if check_types and fatal is None:
        bad = sorted({tp for tp, _ in topics.values() if tp.startswith('vesc_msgs/')} - {''})
        bad = [tp for tp in bad if not type_loads(tp)]
        if bad:
            fatal = 'message type(s) %s not importable: source ~/vesc_msgs_ws/install/setup.bash (built from ' \
                    'f1tenth_system/vesc/vesc_msgs) and run again' % ', '.join(bad)
    return L, fatal, topics


def read_bag(bag_dir_):
    """analyze.read_bag, but topics whose message type is not installed are skipped (named) instead of failing."""
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    import analyze as A
    info = yaml.safe_load((Path(bag_dir_) / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if str(info.get('compression_mode') or '').upper() not in ('', 'NONE'):
        return A.read_bag(bag_dir_), []
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir_), storage_id=info['storage_identifier']),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types, skipped = {}, []
    for x in reader.get_all_topics_and_types():
        try:
            types[x.name] = get_message(x.type)
        except Exception:  # noqa: BLE001
            skipped.append('%s (%s not installed)' % (x.name, x.type))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    data = {name: [] for name in types}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        data[topic].append((t_ns * 1e-9, deserialize_message(raw, types[topic])))
    del reader
    return data, skipped


def rf2o_replay(bag, data, work, env, rate):
    """RF2O on the bag's /scan (frames from the bag's TF), as on the car. -> (samples, None) or (None, reason)."""
    if not rf2o_available():
        return None, 'rf2o_laser_odometry not on the path (source ~/lakibeam_ws/install/setup.bash)'
    sc = data.get('/scan') or []
    laser = sc[0][1].header.frame_id.lstrip('/')
    base = None
    for topic in ('/tf_static', '/tf'):
        for _, m in (data.get(topic) or [])[:20000]:
            for tr in m.transforms:
                if tr.child_frame_id.lstrip('/') == laser:
                    base = tr.header.frame_id.lstrip('/')
                    break
            if base:
                break
        if base:
            break
    if base is None:
        return None, 'no TF parent of the scan frame %s in /tf_static or /tf' % laser
    rec = MultiRecorder({'rf2o': RF2O_PARAMS['odom_topic']})
    args = []
    for k, v in dict(RF2O_PARAMS, base_frame_id=base, use_sim_time=True).items():
        args += ['-p', '%s:=%s' % (k, str(v).lower() if isinstance(v, bool) else (v if v != '' else '""'))]
    log = open(work / 'rf2o_replay.log', 'w')
    node = subprocess.Popen(['ros2', 'run', 'rf2o_laser_odometry', 'rf2o_laser_odometry_node', '--ros-args',
                             '-r', '__node:=omc_rf2o'] + args, env=env, stdout=log, stderr=subprocess.STDOUT,
                            start_new_session=True)
    dur = sc[-1][0] - sc[0][0]
    try:
        time.sleep(2.5)
        subprocess.run(['ros2', 'bag', 'play', str(bag), '--clock', '100', '-d', '1.0', '--rate', str(rate),
                        '--disable-keyboard-controls', '--topics', '/scan', '/tf', '/tf_static'], env=env, check=True,
                       stdout=log, stderr=subprocess.STDOUT, timeout=dur / rate * 1.5 + 120)
        time.sleep(1.0)
    finally:
        hlm.stop_group(node)
        log.close()
        rec.close()
    s = sorted(rec.samples['rf2o'])
    if len(s) < 10:
        return None, 'RF2O replay produced %d outputs (see %s)' % (len(s), work / 'rf2o_replay.log')
    return s, dict(base_frame=base, laser_frame=laser, outputs=len(s))


class MultiRecorder:
    """Sim-time subscriber to several EKF outputs: pose, twist and twist variances."""

    def __init__(self, topics):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.parameter import Parameter
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('odom_map_compare_rec', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.lock, self.samples = threading.Lock(), {k: [] for k in topics}
        for k, tp in topics.items():
            self.node.create_subscription(Odometry, tp, lambda m, k=k: self.on(k, m), 500)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()

    def on(self, k, m):
        c = m.twist.covariance
        with self.lock:
            self.samples[k].append((stamp(m), m.pose.pose.position.x, m.pose.pose.position.y,
                                    hlm.yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x,
                                    m.twist.twist.linear.y, m.twist.twist.angular.z, c[0], c[7], c[35]))

    def close(self):
        self.ex.shutdown()
        self.node.destroy_node()
        self.rclpy.shutdown()


def ekf_replay(data, work, env, gain, with_c1, rate):
    """EKF variants A (and C1) on the whole bag, one bag play. -> ({key: samples}, info) or (None, reason)."""
    import ekf_shadow_replay as R
    imu = data['/imu/data_raw']
    cal, t_cal = R.calib_startup(imu)
    if cal is None:
        return None, 'no still 2 s block in /imu/data_raw (gyro bias cannot be calibrated like the live node)'
    data.setdefault('/odom_rf2o', [])
    in_bag = work / 'ekf_in'
    if not (in_bag / 'metadata.yaml').exists():
        shutil.rmtree(in_bag, ignore_errors=True)
        R.build_inputs(data, min(data['/sensors/core'][0][0], imu[0][0]),
                       max(data['/sensors/core'][-1][0], imu[-1][0]), cal, gain, in_bag)
    nodes = {'A': R.VARIANTS['A'][0]}
    if with_c1:
        nodes['C1'] = R.VARIANTS['C1'][0]
    rec = MultiRecorder({k: '/omc/odom_' + k for k in nodes})
    procs = []
    dur = data['/sensors/core'][-1][0] - data['/sensors/core'][0][0]
    try:
        for k, name in nodes.items():
            log = open(work / ('ekf_%s.log' % k), 'w')
            procs.append((subprocess.Popen([R.exe('robot_localization', 'ekf_node'), '--ros-args', '-r',
                                            '__node:=%s' % name, '--params-file', str(R.YAML), '-p',
                                            'use_sim_time:=true', '-r', 'odometry/filtered:=/omc/odom_%s' % k],
                                           env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True), log))
        time.sleep(2.5)
        with open(work / 'ekf_play.log', 'w') as log:
            subprocess.run(['ros2', 'bag', 'play', str(in_bag), '--clock', '100', '-d', '1.0', '--rate', str(rate),
                            '--disable-keyboard-controls'], env=env, check=True, stdout=log, stderr=subprocess.STDOUT,
                           timeout=dur / rate * 1.5 + 120)
        time.sleep(1.0)
    finally:
        for p, log in procs:
            hlm.stop_group(p)
            log.close()
        rec.close()
    out = {k: sorted(v) for k, v in rec.samples.items()}
    return out, dict(calib_at_s=t_cal - imu[0][0], gain=gain, cal=cal, outputs={k: len(v) for k, v in out.items()},
                     tilt_deg=cal.get('tilt_deg'))


def c1_nis(data, samples, cal, gain):
    """NIS + mean innovation per channel of the C1 replay (prior proxy, as ekf_r_nis.py)."""
    import ekf_r_nis as N
    import ekf_shadow_replay as R
    st_t, st_b = [], []
    for t, m in data.get('/t1b_stop_converter/status', []):
        st_t.append(t)
        st_b.append(inp.brake_active(m.data))
    meas = dict(vesc_vx=[], vesc_vx_dw=[], vy0=[], imu_wz=[], rf2o_vx=[])
    for t, m in data['/sensors/core']:
        br = R.state_at(st_t, st_b, t) if st_t else False
        o = inp.vesc_msg(m.header.stamp, m.state.speed, br, gain, True)
        key = 'vesc_vx_dw' if inp.vesc_deweighted(m.state.speed, br) else 'vesc_vx'
        meas[key].append((stamp(m), o.twist.twist.linear.x, o.twist.covariance[0]))
        meas['vy0'].append((stamp(m), 0.0, inp.R_VY))
    for t, m in data['/imu/data_raw']:
        a = m.linear_acceleration
        o = inp.imu_msg(m.header.stamp, R.gyro_of(m), (a.x, a.y, a.z), cal)
        meas['imu_wz'].append((stamp(m), o.angular_velocity.z, inp.R_IMU_WZ))
    for t, m in data.get('/odom_rf2o', []):
        meas['rf2o_vx'].append((stamp(m), m.twist.twist.linear.x, inp.R_RF_VX))
    ot = [s[0] for s in samples]
    ota = np.array(ot)
    cols = dict(vesc_vx=(4, 7, N.Q_VX), vesc_vx_dw=(4, 7, N.Q_VX), vy0=(5, 8, N.Q_VY), imu_wz=(6, 9, N.Q_VYAW),
                rf2o_vx=(4, 7, N.Q_VX))
    res = {}
    for k, (xi, pi, q) in cols.items():
        ms = sorted(meas[k])
        v = N.nis_series(ms, ot, [s[xi] for s in samples], [s[pi] for s in samples], q)
        s = N.nis_summary(v)
        if s:
            inn = []
            for t, z, _ in ms:
                i = int(np.searchsorted(ota, t)) - 1
                if i >= 0 and t - ot[i] <= 0.2:
                    inn.append(z - samples[i][xi])
            s['innov_mean'] = float(np.mean(inn))
            s['innov_std'] = float(np.std(inn))
        res[k] = s
    return res


def slam_start(bag, lc, sub_out, domain, rate, log):
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    return subprocess.Popen([sys.executable, str(Path(__file__).resolve()), '--_slam', str(bag), '--lc', lc,
                             '--out', str(sub_out), '--domain', str(domain), '--rate', str(rate)],
                            env=env, stdout=log, stderr=subprocess.STDOUT)


def slam_child(bag, lc, out, rate):
    import analyze as A
    out.mkdir(parents=True, exist_ok=True)
    work = out / 'work'
    work.mkdir(exist_ok=True)
    static = [m for _, m in A.read_bag(bag).get('/tf_static', [])]
    res, _ = hlm.build_variant(Path(bag), static, lc == 'on', out, work, dict(os.environ), rate, 'lc_' + lc)
    (out / ('slam_lc_%s.json' % lc)).write_text(json.dumps(res, default=str))
    return 0


def write_odom_bag(data, samples, out_bag):
    import ekf_map_rebuild as E
    if not (out_bag / 'metadata.yaml').exists():
        shutil.rmtree(out_bag, ignore_errors=True)
        data.setdefault('/tf', [])
        data.setdefault('/odom_rf2o', [])
        E.write_ekf_bag(data, samples, out_bag)
    return out_bag


def load_slam(d, lc):
    import csv
    import map_render as mr
    import yaml
    my = d / ('map_lc_%s.yaml' % lc)
    tr = d / ('map_lc_%s_trajectory.csv' % lc)
    if not (my.exists() and tr.exists()):
        return None, None
    with open(tr) as fp:
        rows = [(float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])) for r in csv.DictReader(fp)]
    if len(rows) < 10:
        return None, None
    y = yaml.safe_load(my.read_text())
    w, h, pix = mr.read_pgm(d / y['image'])
    return track(*zip(*rows)), (w, h, pix, float(y['resolution']), [float(v) for v in y['origin']])


def worker(a):
    folder = Path(a._worker)
    out = Path(a.out) / run_key(folder.name)
    work = out / 'work'
    work.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)
    env = dict(os.environ)
    notes, extra = [], dict(folder=str(folder))
    lines, fatal, _ = preflight(folder, not a.no_rf2o_replay)
    print('\n'.join(lines))
    if fatal:
        (out / 'summary.md').write_text('## %s\n\nFAILED: %s\n' % (run_key(folder.name), fatal))
        print('FAILED: ' + fatal)
        return 3
    bag = copy_bag(folder, work)
    data, skipped = read_bag(bag)
    if skipped:
        notes.append('topics not read (type not installed): ' + ', '.join(skipped))
    X = extract(data)
    p = vp.load()
    gain = float(vp.get(p, 'drivetrain.speed_to_erpm_gain'))
    L = float(vp.get(p, 'vehicle.wheelbase_m'))
    lidar, lsrc = lidar_offset(data)
    extra.update(gain=gain, wheelbase=L, lidar=lidar, lidar_source=lsrc,
                 topics={k: len(v) for k, v in data.items()})
    tracks = {}
    vesc = dict(t=X['core']['t'], v=X['core']['erpm'] / gain) if 'core' in X else X.get('sim_speed')
    if 'sim_speed' in X:
        notes.append('/sim/vesc/wheel_odom has speed only (no pose, yaw rate 0): used as the VESC speed '
                     '(distance, speed ratio), not as a trajectory')
    sim = 'truth' in X
    for need, what in (('scan', '/scan'), ('rf2o', '/odom_rf2o'), ('core', '/sensors/core'), ('imu', '/imu/data_raw')):
        if need not in X and not (sim and need in ('core', 'imu')):
            notes.append('%s missing in the bag' % what)
    for key in SIM_TOPICS:
        if key in X:
            tracks[key] = X[key]
    if sim:
        notes.append('simulator bag: reference = simulator ground truth (/ego_racecar/odom)')
    if 'rf2o' not in X and 'scan' in X and not a.no_rf2o_replay:
        cache = work / 'rf2o_replay.json'
        if cache.exists():
            s, info = json.loads(cache.read_text())
        else:
            s, info = rf2o_replay(bag, data, work, dict(env, ROS_DOMAIN_ID=str(a.domain)), a.rate)
            if s is not None:
                cache.write_text(json.dumps([s, info], default=float))
        if s is None:
            notes.append('(c) RF2O offline replay failed: %s' % info)
        else:
            X['rf2o'] = track(*zip(*[r[:4] for r in s]))
            extra['rf2o_replay'] = info
            notes.append('(c) RF2O replayed offline from /scan (base %s, laser %s, %d outputs)' % (
                info['base_frame'], info['laser_frame'], info['outputs']))
    if 'rf2o' in X:
        tracks['rf2o'] = X['rf2o']
    else:
        notes.append('(c) RF2O skipped: no /odom_rf2o and no replay; (d) C1 skipped: C1 needs RF2O; '
                     'SLAM with RF2O skipped')
    if 'core' in X and 'servo' in X:
        tab = steer_table(folder.name, a.steer_table)
        sv = X['servo']
        idx = np.clip(np.searchsorted(sv['t'], X['core']['t'], side='right') - 1, 0, len(sv['t']) - 1)
        delta = servo_to_delta(tab, sv['v'][idx])
        v = X['core']['erpm'] / gain
        x, y, yaw = integrate(X['core']['t'], v, v * np.tan(delta) / L)
        tracks['wheel'] = track(X['core']['t'], x, y, yaw)
        extra['steer_model'] = dict(table=tab['source'], servo_topic=sv['source'],
                                    servo_range=[float(sv['v'].min()), float(sv['v'].max())])
    elif not sim:
        notes.append('(a) wheel odometry skipped: %s' % ('no /sensors/core' if 'core' not in X else
                                                         'no servo command (/sensors/servo_position_command or '
                                                         'converter status): steering unknown'))
    brakes = brake_windows(*X['phase']) if 'phase' in X else []
    if 'phase' not in X and not sim:
        notes.append('no /t1b_stop_converter/status: braking events not analysed')
    slam_dirs, procs = {}, []
    logs = []
    if a.no_slam or 'scan' not in X or (sim and not a.slam):
        notes.append('SLAM rebuilds skipped (%s)' % ('--no-slam' if a.no_slam else 'no /scan' if 'scan' not in X else
                                                     'simulator bag: ground truth is the reference; --slam to force'))
    elif 'rf2o' in X:
        rb = write_odom_bag(data, list(zip(X['rf2o']['t'], X['rf2o']['x'], X['rf2o']['y'], X['rf2o']['yaw'])),
                            work / 'bag_odom_rf2o')
        for i, lc in enumerate(('off', 'on')):
            d = work / 'slam_rf2o'
            if not (d / ('map_lc_%s.yaml' % lc)).exists():
                lg = open(work / ('slam_rf2o_%s.log' % lc), 'w')
                logs.append(lg)
                procs.append(slam_start(rb, lc, d, a.domain + 1 + i, a.rate, lg))
            slam_dirs['slam_rf2o_' + lc] = (d, lc)
    nis = None
    if 'core' in X and 'imu' in X:
        cache = work / 'ekf_tracks.json'
        if cache.exists():
            ek = json.loads(cache.read_text())
            res, info = ek['res'], ek['info']
        else:
            res, info = ekf_replay(data, work, env, gain, 'rf2o' in X, a.ekf_rate)
            if res is not None:
                cache.write_text(json.dumps(dict(res=res, info=info), default=float))
        if res is None:
            notes.append('(b) / (d) EKF skipped: %s' % info)
        else:
            extra['ekf'] = {k: v for k, v in info.items() if k != 'cal'}
            for key, k in (('A', 'vesc_gyro'), ('C1', 'c1')):
                s = res.get(key) or []
                if len(s) > 10:
                    tracks[k] = track(*zip(*[r[:4] for r in s]))
                elif key in res:
                    notes.append('EKF %s produced %d outputs: skipped' % (key, len(s)))
            if res.get('C1'):
                try:
                    nis = c1_nis(data, res['C1'], info['cal'], gain)
                except Exception as e:  # noqa: BLE001 (report, keep going)
                    notes.append('C1 NIS failed: %s' % e)
            if 'c1' in tracks and 'scan' in X and not a.no_slam:
                cb = write_odom_bag(data, res['C1'], work / 'bag_odom_c1')
                for i, lc in enumerate(('off', 'on')):
                    d = work / 'slam_c1'
                    if not (d / ('map_lc_%s.yaml' % lc)).exists():
                        lg = open(work / ('slam_c1_%s.log' % lc), 'w')
                        logs.append(lg)
                        procs.append(slam_start(cb, lc, d, a.domain + 3 + i, a.rate, lg))
                    slam_dirs['slam_c1_' + lc] = (d, lc)
    elif not sim:
        notes.append('(b) VESC + gyro and (d) C1 skipped: %s' % ('no /imu/data_raw' if 'imu' not in X else
                                                                 'no /sensors/core'))
    for pr in procs:
        pr.wait()
    for lg in logs:
        lg.close()
    slam_maps = {}
    for k, (d, lc) in slam_dirs.items():
        tr, pg = load_slam(d, lc)
        if tr is None:
            notes.append('%s: slam_toolbox produced no map / trajectory (see %s)' % (k, d))
            continue
        tracks[k], slam_maps[k] = tr, pg
        js = d / ('slam_lc_%s.json' % lc)
        if js.exists():
            r = json.loads(js.read_text())
            extra.setdefault('slam', {})[k] = dict(jumps_over_5cm=len(r.get('correction_jumps') or []),
                                                   area_known_m2=r.get('area_known_m2'))
    del data
    S = analyse(run_key(folder.name), tracks, a.reference, X.get('scan'), lidar, vesc, brakes, slam_maps, notes, out,
                nis=nis, extra=extra)
    (out / 'summary.json').write_text(json.dumps(jsonable(S), indent=1))
    (out / 'summary.md').write_text(summary_md(S))
    print(summary_md(S))
    if not a.keep_bag:
        shutil.rmtree(work / 'bag', ignore_errors=True)
    return 4 if S.get('failed') else 0


# ================================================================ groups (same place, several runs)

def group_overlay(out, name, runs):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    pts, ok = [], []
    for r in runs:
        fz = out / r / 'ref_walls.npz'
        if fz.exists():
            pts.append(np.load(fz)['pts'])
            ok.append(r)
    if len(pts) < 2:
        print('group %s: fewer than 2 runs with a reference map' % name)
        return None
    base = pts[0]
    rng = np.random.default_rng(0)
    dst = base if len(base) <= 9000 else base[rng.choice(len(base), 9000, replace=False)]
    res = dict(group=name, base=ok[0], runs=[])
    fig, ax = plt.subplots(figsize=(9, 7), dpi=72)
    ax.plot(base[:, 0], base[:, 1], 's', ms=1.2, color='#222222', label=ok[0] + ' (base)')
    cols = ['#eb6834', '#2a78d6', '#1baf7a', '#d6409f', '#eda100', '#6250d6']
    for k, (r, p) in enumerate(zip(ok[1:], pts[1:])):
        src = p if len(p) <= 4000 else p[rng.choice(len(p), 4000, replace=False)]
        best = None
        dn = normals(dst)
        for th0 in np.radians(np.arange(-30, 31, 10)):
            T, med, share = icp(src, dst, init=(0.0, 0.0, th0), dst_n=dn)
            if best is None or share > best[2]:
                best = (T, med, share)
        if best[2] < 0.5:      # fall back: centroid + coarse rotation search over 360 deg
            for th0 in np.radians(np.arange(0, 360, 15)):
                c, s = math.cos(th0), math.sin(th0)
                mc = src.mean(0)
                rc = np.array([c * mc[0] - s * mc[1], s * mc[0] + c * mc[1]])
                t0 = dst.mean(0) - rc
                T, med, share = icp(src, dst, init=(t0[0], t0[1], th0), dst_n=dn)
                if share > best[2]:
                    best = (T, med, share)
        T, med, share = best
        x, y = apply_tr(T, p[:, 0], p[:, 1])
        ax.plot(x, y, 's', ms=1.0, color=cols[k % len(cols)], alpha=0.7, label='%s (median %.0f mm)' % (r, 1e3 * med))
        res['runs'].append(dict(run=r, T=[float(v) for v in T], T_deg=float(math.degrees(T[2])), median_m=med,
                                share_within_10cm=share))
    ax.set_aspect('equal')
    ax.legend(fontsize=7, markerscale=5)
    ax.grid(alpha=0.3)
    ax.set_title('group %s: reference wall cells of each run, ICP-aligned to %s' % (name, ok[0]), fontsize=9)
    fig.tight_layout()
    fig.savefig(out / ('group_%s.png' % name))
    plt.close(fig)
    # lane widths of each run (reference map) for the same-place comparison
    for r in [ok[0]] + [x['run'] for x in res['runs']]:
        js = out / r / 'summary.json'
        if js.exists():
            S = json.loads(js.read_text())
            refk = ('map_' if S.get('reference', '').startswith('slam') else 'proj_') + S['reference']
            w = (S.get('walls') or {}).get('per_map', {}).get(refk, {})
            res.setdefault('lane_widths', {})[r] = w.get('lane_widths_m')
    (out / ('group_%s.json' % name)).write_text(json.dumps(jsonable(res), indent=1))
    print('group %s: ' % name + ', '.join('%s %.0f mm median / %.0f %% within 10 cm (%.1f deg)' % (
        x['run'], 1e3 * x['median_m'], 100 * x['share_within_10cm'], x['T_deg']) for x in res['runs']))
    return res


# ================================================================ main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='*', help='run folders (with bag/) or run id prefixes found under --root')
    ap.add_argument('--out', help='output folder')
    ap.add_argument('--root', action='append', default=None,
                    help='where run id prefixes are looked up (default ~/f1tenth_hw_evidence/real_car_tests and '
                         '~/Data/real_car_evidence/real_car_tests)')
    ap.add_argument('--jobs', type=int, default=2, help='runs analysed in parallel (each uses 5 ROS domains)')
    ap.add_argument('--domain-base', type=int, default=DOMAIN_BASE)
    ap.add_argument('--rate', type=float, default=1.0, help='bag rate for slam_toolbox (async drops scans above 1)')
    ap.add_argument('--ekf-rate', type=float, default=1.0)
    ap.add_argument('--reference', default='auto', choices=['auto', 'truth', 'slam_rf2o_on', 'slam_c1_on'],
                    help='auto (default): simulator ground truth if the bag has it, else SLAM RF2O LC on')
    ap.add_argument('--check', action='store_true',
                    help='only print, per run, the topics present and the sources they allow (no ROS, seconds)')
    ap.add_argument('--no-rf2o-replay', action='store_true', help='do not replay RF2O when /odom_rf2o is missing')
    ap.add_argument('--slam', action='store_true', help='also run the SLAM rebuilds on simulator bags')
    ap.add_argument('--group', action='append', default=[], help='name=run,run,... overlay of runs of the same place')
    ap.add_argument('--groups-only', action='store_true')
    ap.add_argument('--no-slam', action='store_true')
    ap.add_argument('--steer-table', help='t1b converter yaml with steer_table_left/right (default by run date)')
    ap.add_argument('--keep-bag', action='store_true', help='keep the bag copy in <out>/<run>/work/bag')
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--_worker', help=argparse.SUPPRESS)
    ap.add_argument('--_slam', help=argparse.SUPPRESS)
    ap.add_argument('--lc', help=argparse.SUPPRESS)
    ap.add_argument('--domain', type=int, help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if a._slam:
        return slam_child(Path(a._slam), a.lc, Path(a.out), a.rate)
    if a._worker:
        if a.reference == 'auto':
            a.reference = 'truth' if 'truth' in SIM_TOPICS and _has_truth(Path(a._worker)) else 'slam_rf2o_on'
        return worker(a)
    roots = a.root or ['~/f1tenth_hw_evidence/real_car_tests', '~/Data/real_car_evidence/real_car_tests']
    if a.check:
        if not a.runs:
            ap.error('--check needs run folders')
        rc = 0
        for r in a.runs:
            try:
                lines, fatal, _ = preflight(resolve(r, roots), not a.no_rf2o_replay, check_types=_ros_ok())
            except SystemExit as e:
                print('%s\n  UNUSABLE: %s' % (r, e))
                rc = 1
                continue
            print('\n'.join(lines))
            print('  ' + ('UNUSABLE: ' + fatal if fatal else 'OK'))
            rc |= bool(fatal)
        return rc
    if not a.out:
        ap.error('--out DIR is required')
    if not a.groups_only and not _ros_ok():
        print('ERROR: ROS 2 Python is not importable (rosbag2_py). In bash:\n  source /opt/ros/humble/setup.bash\n'
              '  source ~/vesc_msgs_ws/install/setup.bash\n  source ~/lakibeam_ws/install/setup.bash\n'
              '(sourcing setup.bash from zsh fails: use bash, or setup.zsh). --check and --self-test work without ROS.')
        return 2
    out = Path(a.out).expanduser().resolve()
    out.mkdir(parents=True, exist_ok=True)
    groups = []
    for g in a.group:
        name, _, items = g.partition('=')
        groups.append((name, [run_key(Path(i).name) for i in items.split(',') if i]))
    if not a.groups_only:
        if not a.runs:
            ap.error('no runs given')
        busy = stack_running()
        if busy:
            print('REFUSED: a car stack / SLAM / EKF runs on this machine; offline only with everything down:')
            print('\n'.join('  ' + b for b in busy))
            return 2
        folders = [resolve(r, roots) for r in a.runs]
        for fo in folders:
            lines, fatal, _ = preflight(fo, not a.no_rf2o_replay)
            print('\n'.join(lines + ['  ' + ('UNUSABLE, skipped: ' + fatal if fatal else 'OK')]))
            if fatal:
                o = out / run_key(fo.name)
                o.mkdir(parents=True, exist_ok=True)
                (o / 'summary.md').write_text('## %s\n\nFAILED: %s\n' % (run_key(fo.name), fatal))
        folders_all = folders
        folders = [fo for fo in folders if preflight(fo, not a.no_rf2o_replay, check_types=False)[1] is None]
        if not folders:
            print('no usable run: nothing analysed')
            return 3
        pending = list(enumerate(folders))
        running = {}
        free = list(range(max(1, a.jobs)))
        rc_all = 0
        while pending or running:
            while pending and free:
                k, fo = pending.pop(0)
                slot = free.pop(0)
                o = out / run_key(fo.name)
                o.mkdir(parents=True, exist_ok=True)
                log = open(o / 'worker.log', 'w')
                cmd = [sys.executable, str(Path(__file__).resolve()), '--_worker', str(fo), '--out', str(out),
                       '--domain', str(a.domain_base + 5 * slot), '--rate', str(a.rate), '--ekf-rate', str(a.ekf_rate),
                       '--reference', a.reference]
                cmd += ['--no-slam'] if a.no_slam else []
                cmd += ['--no-rf2o-replay'] if a.no_rf2o_replay else []
                cmd += ['--slam'] if a.slam else []
                cmd += ['--keep-bag'] if a.keep_bag else []
                cmd += ['--steer-table', a.steer_table] if a.steer_table else []
                print('start %s (domains %d-%d)' % (fo.name, a.domain_base + 5 * slot, a.domain_base + 5 * slot + 4))
                running[slot] = (fo, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True),
                                 log, time.monotonic())
            time.sleep(2.0)
            for slot in list(running):
                fo, pr, log, t0 = running[slot]
                if pr.poll() is not None:
                    log.close()
                    print('done  %s rc %d (%.0f s)' % (fo.name, pr.returncode, time.monotonic() - t0))
                    rc_all |= pr.returncode
                    del running[slot]
                    free.append(slot)
        md = ['# odom_map_compare: %s' % out, '']
        for fo in folders_all:
            p = out / run_key(fo.name) / 'summary.md'
            md.append(p.read_text() if p.exists() else '## %s\n\nFAILED: see %s/worker.log\n' % (fo.name, p.parent))
        (out / 'summary.md').write_text('\n'.join(md))
    for name, runs in groups:
        group_overlay(out, name, runs)
    print('-> %s' % out)
    return 0 if a.groups_only else rc_all


def _ros_ok():
    try:
        import rosbag2_py  # noqa: F401,F811
        return True
    except Exception:  # noqa: BLE001
        return False


def _has_truth(folder):
    try:
        return bag_topics(folder)[0].get(SIM_TOPICS['truth'], (None, 0))[1] > 0
    except SystemExit:
        return False


# ================================================================ self-test (synthetic track, no ROS)

def synth_scans(walls, poses, lidar, n=720, fov=math.radians(270)):
    ang = -fov / 2 + fov * np.arange(n) / (n - 1)
    P = np.array([w[0] for w in walls])
    Q = np.array([w[1] for w in walls])
    out = np.full((len(poses), n), np.inf, np.float32)
    for i, (x, y, yaw) in enumerate(poses):
        ox, oy = x + math.cos(yaw) * lidar[0], y + math.sin(yaw) * lidar[0]
        d = np.column_stack([np.cos(ang + yaw), np.sin(ang + yaw)])        # (n, 2)
        e = Q - P                                                           # (m, 2)
        den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
        wx, wy = P[None, :, 0] - ox, P[None, :, 1] - oy
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (wx * e[None, :, 1] - wy * e[None, :, 0]) / den
            u = (wx * d[:, None, 1] - wy * d[:, None, 0]) / den
        t = np.where((t > 0) & (u >= 0) & (u <= 1), t, np.inf)
        out[i] = t.min(1)
    return dict(r=out, a0=-fov / 2, inc=fov / (n - 1))


def self_test():
    import tempfile
    rng = np.random.default_rng(1)
    # Room 10 x 6 m with an inner block (2.5..7.5, 1.7..4.3). The car drives one lap round the block at 0.4 m/s
    # (straights 5 / 2.6 m, four left quarter circles R 1.0 m round the block corners, back to the start); the lane
    # between the block and the long outer walls is 1.7 m wide.
    walls = [((0, 0), (10, 0)), ((10, 0), (10, 6)), ((10, 6), (0, 6)), ((0, 6), (0, 0)),
             ((2.5, 1.7), (7.5, 1.7)), ((7.5, 1.7), (7.5, 4.3)), ((7.5, 4.3), (2.5, 4.3)), ((2.5, 4.3), (2.5, 1.7))]
    lidar = (0.215, 0.0, 0.0)
    L, R, v, dt = 0.26, 1.0, 0.4, 0.01
    tab = steer_table('20261125_000000')
    dturn = math.atan(L / R)
    t, x, y, yaw, deltas, speeds = [0.0], [2.5], [0.7], [0.0], [0.0], [0.0]

    def hold(n):
        for _ in range(n):
            t.append(t[-1] + dt), x.append(x[-1]), y.append(y[-1]), yaw.append(yaw[-1])
            deltas.append(0.0), speeds.append(0.0)
    hold(300)
    for k in range(4):
        for kind, dist in (('S', [5.0, 2.6][k % 2]), ('C', R * math.pi / 2)):
            w = v / R if kind == 'C' else 0.0
            for _ in range(int(round(dist / v / dt))):
                yaw.append(yaw[-1] + w * dt)
                x.append(x[-1] + v * math.cos(yaw[-1] - w * dt / 2) * dt)
                y.append(y[-1] + v * math.sin(yaw[-1] - w * dt / 2) * dt)
                t.append(t[-1] + dt), deltas.append(dturn if kind == 'C' else 0.0), speeds.append(v)
    hold(300)
    t, x, y, yaw, deltas, speeds = map(np.array, (t, x, y, yaw, deltas, speeds))

    gain = 8414.0
    tracks = {}
    # (a) wheel: VESC reads 4 % long; steering exact through the table (servo computed from the true angle)
    tc = t[::2]
    vv = np.interp(tc, t, speeds) * 1.04
    order = np.argsort(tab['delta'])
    servo = np.interp(np.interp(tc, t, deltas), np.array(tab['delta'])[order], np.array(tab['servo'])[order])
    dl = servo_to_delta(tab, servo)
    assert np.allclose(dl, np.interp(tc, t, deltas), atol=1e-6), 'servo <-> angle table round trip'
    xa, ya, yawa = integrate(tc, vv, vv * np.tan(dl) / L)
    tracks['wheel'] = track(tc, xa, ya, yawa)
    # (b) VESC + gyro: VESC 4 % long, gyro scale 1.01, residual bias +0.1 deg/s
    wt = np.gradient(np.unwrap(yaw), t)
    tracks['vesc_gyro'] = track(t, *integrate(t, speeds * 1.04, wt * 1.01 + math.radians(0.1)))
    # (c) RF2O: 3 % short, yaw scale 0.995
    tracks['rf2o'] = track(t, *integrate(t, speeds * 0.97, wt * 0.995))
    # reference: truth + 1 cm noise at 20 Hz
    tr_ = t[::5]
    tracks['slam_rf2o_on'] = track(tr_, np.interp(tr_, t, x) + rng.normal(0, 0.01, len(tr_)),
                                   np.interp(tr_, t, y) + rng.normal(0, 0.01, len(tr_)), np.interp(tr_, t, yaw))
    # scans at 30 Hz from the true poses, 1 cm range noise
    ts = np.arange(t[0], t[-1], 1 / 30.0)
    sc = synth_scans(walls, list(zip(*[np.interp(ts, t, a_) for a_ in (x, y, np.unwrap(yaw))])), lidar)
    sc['r'] = sc['r'] + rng.normal(0, 0.01, sc['r'].shape).astype(np.float32)
    sc['t'] = ts
    vesc = dict(t=tc, v=vv)
    brakes = [float(t[np.nonzero(speeds > 0)[0][-1]])]
    with tempfile.TemporaryDirectory() as td:
        S = analyse('synthetic', tracks, 'slam_rf2o_on', sc, lidar, vesc, brakes, {}, ['(d) C1 skipped (self-test)'],
                    Path(td), extra=dict(gain=gain))
        md = summary_md(S)
        assert (Path(td) / 'maps.png').stat().st_size > 5000 and (Path(td) / 'errors.png').stat().st_size > 5000
        assert 'NaN' not in json.dumps(jsonable(S))
    path_true = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
    assert abs(S['motion']['ref_path_m'] - path_true) / path_true < 0.02, (S['motion'], path_true)
    g = S['implied_gain_distance']
    assert abs(g / (gain * 1.04) - 1) < 0.01, g
    assert abs(S['implied_gain_cruise'] / (gain * 1.04) - 1) < 0.01, S['implied_gain_cruise']
    assert abs(S['cruise_speed_ratio']['rf2o'] - 0.97) < 0.01, S['cruise_speed_ratio']
    hb, hc, ha = S['heading_fit']['vesc_gyro'], S['heading_fit']['rf2o'], S['heading_fit']['wheel']
    assert abs(hb['scale'] - 1.01) < 0.004 and abs(hb['bias_deg_s'] - 0.1) < 0.03, hb
    assert abs(hc['scale'] - 0.995) < 0.004, hc
    assert abs(ha['scale'] - 1.04) < 0.01, ha      # yaw = v tan(delta) / L: the 4 % speed error turns 4 % too much
    assert S['returned'] and S['ref_closure']['distance_m'] < 0.1, S['ref_closure']
    assert abs(S['closure']['rf2o']['heading_deg'] + 1.8) < 0.5, S['closure']['rf2o']
    assert S['errors']['wheel']['rms_m'] > 0.1, S['errors']['wheel']
    W = S['walls']['per_map']
    assert S['walls']['n_lines'] >= 6, S['walls']
    ref_w = W['proj_slam_rf2o_on']
    assert ref_w['thickness_m'] <= 0.16 and ref_w['doubled_share'] < 0.1, ref_w
    assert W['proj_vesc_gyro']['thickness_m'] > ref_w['thickness_m'] + 0.05, W['proj_vesc_gyro']
    widths = [w_ for w_ in ref_w['lane_widths_m'] if w_]
    assert any(abs(w_ - 1.7) < 0.06 for w_ in widths), ref_w['lane_widths_m']
    assert S['brakes'] and abs(S['brake_summary']['rf2o']['mean_cm']) < 5, S.get('brake_summary')
    assert S['tight_turns']['n'] == 4 and 300 < S['tight_turns']['turned_deg'] < 370, S['tight_turns']
    assert '(d) C1 skipped' in md
    # ICP recovers a known offset (base = moved through T)
    base = np.concatenate([np.column_stack([np.linspace(0, 10, 200), np.zeros(200)]),
                           np.column_stack([np.zeros(120), np.linspace(0, 6, 120)]),
                           np.column_stack([np.linspace(2.5, 7.5, 100), np.full(100, 1.7)])])
    Tt = (0.25, -0.15, math.radians(4.0))
    moved = np.column_stack(apply_tr((0.0, 0.0, -Tt[2]), *(base - np.array(Tt[:2])).T))
    T, med, share = icp(moved, base)
    assert abs(T[0] - Tt[0]) < 0.02 and abs(T[1] - Tt[1]) < 0.02 and abs(math.degrees(T[2]) - 4.0) < 0.3, T
    assert med < 0.01 and share > 0.95, (med, share)
    ln = fit_lines(base, max_lines=3)
    assert len(ln) == 3 and abs(ln[0]['length'] - 10.0) < 0.1, [l_['length'] for l_ in ln]
    # a doubled wall (two strands 0.2 m apart) is flagged
    dbl = np.concatenate([np.column_stack([np.linspace(0, 5, 100), np.zeros(100)]),
                          np.column_stack([np.linspace(0, 5, 100), np.full(100, 0.2)])])
    pr = wall_profile(dbl, dict(p0=np.array([0.0, 0.0]), d=np.array([1.0, 0.0]), n=np.array([0.0, 1.0]), length=5.0))
    assert pr['doubled_share'] > 0.9 and abs(pr['thickness_m'] - 0.25) < 0.01, pr
    # missing topics: only RF2O (no SLAM, no scans): falls back to RF2O as the reference and says so
    with tempfile.TemporaryDirectory() as td:
        S2 = analyse('synthetic_rf2o_only', {'rf2o': tracks['rf2o']}, 'slam_rf2o_on', None, lidar, None, [], {},
                     ['(a) wheel odometry skipped: no /sensors/core'], Path(td))
        assert S2['reference'] == 'rf2o' and any('NOT a SLAM map' in n for n in S2['notes']), S2['notes']
        # car carried with the VESC reading 0: flagged, VESC sources marked invalid
        S3 = analyse('carried', {'rf2o': tracks['rf2o'], 'slam_rf2o_on': tracks['slam_rf2o_on']}, 'slam_rf2o_on',
                     None, lidar, dict(t=tc, v=0.0 * vv), [], {}, [], Path(td))
        assert S3['vesc_invalid'] and any('carried' in n for n in S3['notes']), S3['notes']
        assert not S['vesc_invalid']
    tab_new = steer_table('20261203_135737')
    assert abs(servo_to_delta(tab_new, 0.685)) < 1e-9 and abs(servo_to_delta(tab_new, 0.40) - 0.349) < 1e-9
    assert abs(servo_to_delta(tab_new, 0.98) + 0.315) < 1e-9 and abs(servo_to_delta(tab, 0.335)) < 1e-9
    assert run_key('hall_loop_20261123_172534') == '20261123_172534'
    print(md)
    print('PASS: synthetic lap (%.1f m, 4 left turns R 1.0 m, lane 1.7 m): implied gain %.0f (true %.0f), RF2O speed '
          'ratio %.3f (0.97), gyro scale %.4f / bias %+.3f deg/s (1.01 / +0.1), RF2O yaw scale %.4f (0.995), wheel '
          'yaw scale %.3f (1.04), return to start, braking, tight turns (4), wall thickness: reference %.0f cm vs '
          'drifted VESC+gyro %.0f cm, lane width %s m (1.7), doubled-wall detection, ICP (0.25 / -0.15 m / 4 deg), '
          'line fit, missing-source fallback, steering tables (old centre 0.335 / new 0.685).' % (
              path_true, g, gain * 1.04, S['cruise_speed_ratio']['rf2o'], hb['scale'], hb['bias_deg_s'], hc['scale'],
              ha['scale'], 100 * ref_w['thickness_m'], 100 * W['proj_vesc_gyro']['thickness_m'],
              ', '.join('%.2f' % w_ for w_ in widths)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
