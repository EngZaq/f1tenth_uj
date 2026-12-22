#!/usr/bin/env python3
"""Racing path from a saved map + a recorded driving lap (Moatasem, 6 Dec; racing phase). Offline, no ROS graph.

Track-independent, one command:
  race_path.py <map.yaml> <run folder or bag dir> --out DIR

1. Poses IN THE SAVED MAP: every /scan of the run is matched against the map (likelihood field = distance to the
   nearest occupied cell, truncated; Gauss-Newton) with a motion prior from the VESC speed (ERPM / gain,
   vehicle_params) and the gyro (yaw rate on the still gravity direction, ekf_shadow_inputs). The start is found by
   a global search of the first moving scan over the map's free cells; along a corridor (two parallel walls) the
   scan cannot fix the position along the walls, so the motion prior carries it until a corner fixes it, and a
   backward pass from the first well-fixed pose re-does the start.
   Why not the SLAM trajectory CSV (hall_loop_map.py): it is sampled live during the SLAM run, before later loop
   closures move the map; on 5 Dec it is 0.3-0.8 m off the final map along the straights.
2. One full lap: from 2 s after the car first drives (the hand placement / turn before it is skipped) until the
   car, having left the start by > 2.0 m and driven > 5.0 m, is back within LAP_CLOSE_M (0.6 m) of the lap start with
   the heading within 45 deg (17 Dec, find_lap; no time window, no heading-turn count).
3. Path: resampled every --ds m (0.05) along the arc, the lap's closure gap spread linearly over the lap, smoothed
   as a periodic smoothing spline (--smooth-m). Points closer than --clear-m to an occupied cell are pushed away
   (at most 0.3 m off the lap). Closed loop: the last point joins the first with the same smoothness. The curvature
   is checked against --steer-margin x the car's limit (left 0.349 / right 0.315 rad, wheelbase from
   vehicle_params: kappa = tan(d) / L) and REPORTED (feasible, kappa_max): the lap was driven by the car, so it is
   feasible by construction; forcing the limit by stiffening shrinks the loop and tightens the corners (6 Dec).
4. Clearance of every path point to the nearest occupied map cell (min / mean; points under --flag-m are listed).
11 Dec (10 Dec map: path_20261210 needed 106 % of the right lock at the west corner; the push + widen loop above
stopped at its 500-iteration cap infeasible, and neither more iterations, widen_max_m 1.0 nor a despecked map made
it feasible: the local outward widening fights the spline and only moves toward the outer wall). --method fit
(default 11-16 Dec; --method push = the 6 Dec loop above, unchanged): minimal move from the driven lap. The smoothed lap is
moved along its normal by offsets n_i inside the corridor [every offset whose point is >= --clear-m from an occupied
cell (specks removed) and <= --max-move-m from the driven lap], least squares on (n_i + current offset from the lap)
+ smoothness (D2 n) + the linearised curvature (kappa + kappa^2 n + n'') pulled to KAPPA_TARGET x the per-side limit
at every point that exceeded it; re-linearised FIT_OUTER times. Specks (occupied 8-connected blobs of <= --speck-cells
cells, default 8) are ignored for the line, the clearance and the wall room, and listed. feasible / worst (side,
s, % of the lock) in the summary; build_map.sh refuses an infeasible line.
17 Dec (R): --method centerline (NEW DEFAULT; --method fit / push as before): the centre of the free space instead of
the driven lap. Free space = seen-free cells (specks removed; unknown pockets enclosed by free cells with no occupied
cell are filled), the component holding the lap; skeleton = Zhang-Suen thinning (numpy; scikit-image is not
installed), spurs pruned; the loop = shortest skeleton paths between anchors every 3 m along the driven lap, in
driving order (edges weighted by the distance to the lap, so at an island the lap's side is taken), out-and-back
excursions cut; s = 0 next to the lap start, the driving direction kept; smoothed (--smooth-m), moved along the normal
onto the distance-transform ridge (exact centre, <= 0.30 m), resampled every --ds. Feasible -> this line. Infeasible
-> --method fit started from the centre line (method centerline+fit). No loop -> fit from the driven lap (method
'fit (centerline failed)', reason in centerline_failed). Clearance < --clear-m (0.45) = narrow_lanes (s range,
clearance, lane width), printed; the line is kept (the corridor is that narrow).
Outputs in DIR: path_<tag>.csv (x,y,yaw,s,curvature,wall_left_m,wall_right_m; map frame, closed: the first point is
not repeated; 11 Dec wall_left/right_m = distance along the path normal to the first occupied cell, specks ignored,
WALL_RAY_MAX_M when nothing within; the first five columns unchanged),
track_poses.csv (every matched scan pose of the run), path_<tag>.json (summary, start pose = an AMCL seed for a lap
from the same mark), path_<tag>.png (path on the map, curvature, clearance).
  race_path.py --self-test
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as vp  # noqa: E402

STEER_LEFT, STEER_RIGHT = 0.349, 0.315        # Moatasem's per-side limits (rad), never changed here
LAP_CLOSE_M = 0.6
MOVE_MPS = 0.2
TRUNC_M = 0.25                                # scan residual truncation (outliers: people, doors, glass)
SIGMA_BEAM_M = 0.05
SPECK_CELLS = 8                               # 11 Dec: occupied blobs of <= this many cells (8-connected) = specks
KAPPA_TARGET = 0.95                           # 11 Dec --method fit: pull curvature to this x the margin limit
FIT_OUTER = 40                                # re-linearisations (each a sparse bounded least squares)
FIT_W_SMOOTH = 3.0                            # weight of D2 n / ds^2 (offset smoothness; 3.0: dk/ds 1.9 1/m^2 on 10 Dec)
FIT_W_KAPPA = 30.0                            # weight of the curvature rows (1/m) vs the move rows (m)
FIT_W_CLEAR = 3.0                             # weight of the pull into the corridor where a point is < clear-m
WALL_RAY_MAX_M = 10.0                         # wall_left/right_m when no occupied cell within this distance
# 21 Dec (A1): the bounded least squares inside fit_path. bvls (11 Dec) = dense active set, exact, but one dense
# lstsq per active-set change: on the narrow 20 Dec track (many points on the corridor bounds) one build ran > 25 min.
# bvls_sparse = the same bvls algorithm (scipy 1.8 lsq_linear(method='bvls'): unconstrained start, init loop, loops
# A / B, tol 1e-10, max_iter n) with every dense lstsq(A_free, b_free) replaced by a sparse solve of the normal
# equations A_free' A_free z = A_free' b_free (banded, n ~ 600: ~1 ms instead of 0.05-0.3 s): same active-set path.
# trf = dense trust-region reflective with the exact (SVD) inner solve; trf_lsmr = the same on the sparse matrix with
# LSMR inner solves and tight tolerances. Same convex problem (identity rows: unique minimiser).
FIT_SOLVERS = ('bvls', 'bvls_sparse', 'trf', 'trf_lsmr')
FIT_SOLVER_DEFAULT = 'bvls_sparse'   # 21 Dec A2: = bvls (< 1 cm, same feasibility) on the 12 / 16 / 17k / 20 Dec maps
# 21 Dec (A3): time budget of the line step (build_path in run()); env SESSION_LINE_TIMEOUT_S, 0 = no limit. A step
# stopped by it is printed in capitals and the line falls back to --method fit from the driven lap (own budget).
LINE_TIMEOUT_DEFAULT_S = 180.0
FIT_TRF_MAX_ITER = 200
FIT_LSMR_MAX_ITER = 2000


# ---------------------------------------------------------------- map

def read_pgm(path):
    data = Path(path).read_bytes()
    parts, i = [], 0
    while len(parts) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    if parts[0] != b'P5':
        raise ValueError('%s: only binary PGM (P5)' % path)
    w, h, mx = int(parts[1]), int(parts[2]), int(parts[3])
    raw = np.frombuffer(data[i + 1:i + 1 + w * h * (2 if mx > 255 else 1)], dtype='>u2' if mx > 255 else np.uint8)
    return raw.reshape(h, w).astype(np.float64)


class GridMap:
    """map_saver map (trinary). Row 0 of the arrays = the map's lowest y. dt = distance to the nearest occupied cell."""

    def __init__(self, yaml_path=None, occ=None, res=0.05, origin=(0.0, 0.0)):
        from scipy import ndimage
        if yaml_path is not None:
            import yaml
            y = yaml.safe_load(open(yaml_path))
            img = read_pgm(Path(yaml_path).parent / y['image'])
            p = img / 255.0 if y.get('negate') else (255.0 - img) / 255.0
            occ = (p > float(y['occupied_thresh']))[::-1]
            self.free = (p < float(y['free_thresh']))[::-1]
            res, origin = float(y['resolution']), (float(y['origin'][0]), float(y['origin'][1]))
        else:
            self.free = ~occ
        self.occ = np.asarray(occ, bool)
        self.res, self.ox, self.oy = float(res), float(origin[0]), float(origin[1])
        self.h, self.w = self.occ.shape
        self.dt = ndimage.distance_transform_edt(~self.occ) * self.res
        self.gy, self.gx = np.gradient(self.dt, self.res)

    def lookup(self, x, y, cap=1.0):
        fx = (x - self.ox) / self.res - 0.5
        fy = (y - self.oy) / self.res - 0.5
        i0, j0 = np.floor(fx).astype(int), np.floor(fy).astype(int)
        ax, ay = fx - i0, fy - j0
        inside = (i0 >= 0) & (j0 >= 0) & (i0 < self.w - 1) & (j0 < self.h - 1)
        i0, j0 = np.clip(i0, 0, self.w - 2), np.clip(j0, 0, self.h - 2)

        def bil(A):
            return (A[j0, i0] * (1 - ax) * (1 - ay) + A[j0, i0 + 1] * ax * (1 - ay) + A[j0 + 1, i0] * (1 - ax) * ay
                    + A[j0 + 1, i0 + 1] * ax * ay)
        d = np.where(inside, np.minimum(bil(self.dt), cap), cap)
        near = inside & (d < cap)
        return d, np.where(near, bil(self.gx), 0.0), np.where(near, bil(self.gy), 0.0)

    def cells(self, mask):
        j, i = np.nonzero(mask)
        return self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res

    def without(self, mask):
        """copy with the cells in mask no longer occupied (seen free instead) -> GridMap"""
        g = GridMap(occ=self.occ & ~mask, res=self.res, origin=(self.ox, self.oy))
        g.free = self.free | (self.occ & mask)
        return g


def speck_mask(occ, max_cells=SPECK_CELLS):
    """11 Dec: occupied 8-connected blobs of at most max_cells cells (not connected to any wall) -> (mask, blobs:
    [(cells, mean row, mean col)]). occ rows/cols as given (callers convert to x, y)."""
    from scipy import ndimage
    occ = np.asarray(occ, bool)
    if max_cells <= 0 or not occ.any():
        return np.zeros_like(occ), []
    lab, n = ndimage.label(occ, structure=np.ones((3, 3), int))
    sizes = np.bincount(lab.ravel(), minlength=n + 1)
    small = np.nonzero((sizes <= max_cells) & (np.arange(n + 1) > 0))[0]
    mask = np.isin(lab, small)
    blobs = []
    if small.size:
        cen = ndimage.center_of_mass(occ, lab, small)
        blobs = [(int(sizes[b]), float(c[0]), float(c[1])) for b, c in zip(small, cen)]
    return mask, blobs


def despeck(gm, max_cells=SPECK_CELLS):
    """-> (GridMap without specks, [dict(cells, x, y)])"""
    mask, blobs = speck_mask(gm.occ, max_cells)
    sp = [dict(cells=c, x=round(gm.ox + (cc + 0.5) * gm.res, 3), y=round(gm.oy + (r + 0.5) * gm.res, 3))
          for c, r, cc in blobs]
    return (gm.without(mask) if mask.any() else gm), sp


# ---------------------------------------------------------------- scan matching

def scan_points(ranges, angle_min, angle_inc, laser_x, laser_yaw=0.0, rmin=0.35, rmax=12.0):
    """Valid returns as base_link points (laser at (laser_x, 0, laser_yaw)); returns closer than rmin (the car
    itself, battery leads) and beyond rmax are dropped."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(r.size) + laser_yaw
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    return np.column_stack([laser_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def _transform(pts, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * pts[:, 0] - s * pts[:, 1], pose[1] + s * pts[:, 0] + c * pts[:, 1]


def match(gm, pts, pred, prior_inv, iters=12):
    """MAP pose: truncated distance residuals (SIGMA_BEAM_M per beam) + Gaussian prior around pred.
    -> (pose, scan information matrix 3x3, inlier rms m, inlier fraction)"""
    x, y, th = pred
    Hs = np.zeros((3, 3))
    for _ in range(iters):
        c, s = math.cos(th), math.sin(th)
        X, Y = x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]
        d, gx, gy = gm.lookup(X, Y)
        w = (d < TRUNC_M) / SIGMA_BEAM_M ** 2
        J = np.column_stack([gx, gy, gx * (-s * pts[:, 0] - c * pts[:, 1]) + gy * (c * pts[:, 0] - s * pts[:, 1])])
        e = np.array([x - pred[0], y - pred[1], math.remainder(th - pred[2], 2 * math.pi)])
        Hs = (J * w[:, None]).T @ J
        step = -np.linalg.solve(Hs + prior_inv + 1e-9 * np.eye(3), (J * w[:, None]).T @ d + prior_inv @ e)
        step[:2] = np.clip(step[:2], -0.1, 0.1)
        step[2] = max(-0.05, min(0.05, step[2]))
        x, y, th = x + step[0], y + step[1], th + step[2]
        if np.abs(step).max() < 1e-4:
            break
    d, _, _ = gm.lookup(*_transform(pts, (x, y, th)))
    inl = d < TRUNC_M
    return ((x, y, math.atan2(math.sin(th), math.cos(th))), Hs,
            float(np.sqrt(np.mean(d[inl] ** 2))) if inl.any() else float('inf'), float(inl.mean()) if d.size else 0.0)


def global_search(gm, pts, region=None, xy_step=0.15, yaw_step_deg=4.0, sigma=0.1, top=5):
    """Exhaustive search over the map's free cells (region = (x0, x1, y0, y1) or the bounding box of the occupied
    cells + 0.5 m) -> [(score, pose)] best first, each refined."""
    fx, fy = gm.cells(gm.free & (gm.dt > 0.1))
    if region is None:
        ox, oy = gm.cells(gm.occ)
        region = (np.percentile(ox, 1) - 0.5, np.percentile(ox, 99) + 0.5,
                  np.percentile(oy, 1) - 0.5, np.percentile(oy, 99) + 0.5)
    k = (fx >= region[0]) & (fx <= region[1]) & (fy >= region[2]) & (fy <= region[3])
    fx, fy = fx[k], fy[k]
    _, u = np.unique(np.round(fx / xy_step).astype(np.int64) * 1000003 + np.round(fy / xy_step).astype(np.int64),
                     return_index=True)
    cx, cy = fx[u], fy[u]
    sub = pts[::max(1, len(pts) // 120)]
    cand = []
    for th in np.radians(np.arange(-180.0, 180.0, yaw_step_deg)):
        c, s = math.cos(th), math.sin(th)
        rx, ry = c * sub[:, 0] - s * sub[:, 1], s * sub[:, 0] + c * sub[:, 1]
        for k0 in range(0, len(cx), 2000):
            X, Y = cx[k0:k0 + 2000, None] + rx[None, :], cy[k0:k0 + 2000, None] + ry[None, :]
            d, _, _ = gm.lookup(X.ravel(), Y.ravel())
            sc = np.exp(-0.5 * (d.reshape(X.shape) / sigma) ** 2).mean(axis=1)
            for i in np.argsort(sc)[-3:]:
                cand.append((float(sc[i]), (float(cx[k0 + i]), float(cy[k0 + i]), float(th))))
    cand.sort(key=lambda r: -r[0])
    out = []
    for _, p in cand[:60]:
        q, _, rms, inl = match(gm, pts, p, np.zeros((3, 3)))
        sc = float(np.mean(np.exp(-0.5 * (gm.lookup(*_transform(pts, q))[0] / 0.05) ** 2)))
        if all(math.hypot(q[0] - o[0], q[1] - o[1]) > 0.2 or abs(math.remainder(q[2] - o[2], 2 * math.pi)) > 0.2
               for _, o in out):
            out.append((sc, q))
    out.sort(key=lambda r: -r[0])
    return out[:top]


def odometry(core, imu, gain):
    """-> (t, v, wz): VESC speed and the gyro yaw rate (bias + still gravity from the first still 2 s, as the live
    EKF input node). core rows (stamp, erpm), imu rows (stamp, gx, gy, gz, ax, ay, az)."""
    import ekf_shadow_inputs as inp
    cal = None
    for k0 in range(0, max(1, len(imu) - 200), 50):
        c = inp.StillCalib()
        for r in imu[k0:k0 + 200]:
            c.add(tuple(r[1:4]), tuple(r[4:7]))
        cc = c.result()
        if cc and not cc['moving']:
            cal = cc
            break
    if cal is None:
        raise SystemExit('no still 2 s in /imu/data_raw: cannot calibrate the gyro')
    wz = (imu[:, 1:4] - np.array(cal['bias'])) @ np.array(cal['up'])
    return imu[:, 0], np.interp(imu[:, 0], core[:, 0], core[:, 1] / gain), wz


def track(gm, scans, odo, pose0, i_from, i_to, laser_x, step_beams=3, q_xy=0.01, q_frac=0.03,
          q_th=math.radians(0.7), p0=(0.3, 0.3, math.radians(5.0))):
    """Sequential tracking over scans[i_from..i_to] (backward if i_to < i_from). scans = (stamps, ranges, meta).
    -> array rows (t, x, y, yaw, rms, inlier, info_min_xy, info_max_xy)"""
    st, R, meta = scans
    T, V, W = odo
    dt = np.diff(T, prepend=T[0])
    step = 1 if i_to >= i_from else -1
    pose, prior = pose0, np.diag(1.0 / np.array(p0) ** 2)
    out, prev = [], None
    for i in range(i_from, i_to + step, step):
        if prev is not None:
            a, b = sorted((st[prev], st[i]))
            k = (T >= a) & (T < b)
            th = np.cumsum(W[k] * dt[k])
            ds = V[k] * dt[k]
            dx, dy, dth = float(np.sum(ds * np.cos(th))), float(np.sum(ds * np.sin(th))), float(th[-1]) if th.size else 0.0
            if step < 0:
                c0, s0 = math.cos(-dth), math.sin(-dth)
                dx, dy, dth = -(c0 * dx - s0 * dy), -(s0 * dx + c0 * dy), -dth
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pred = (pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy, pose[2] + dth)
            sx = q_xy + q_frac * math.hypot(dx, dy)
            prior = np.diag([sx ** -2, sx ** -2, (q_th + 0.05 * abs(dth)) ** -2])
        else:
            pred = pose
        pts = scan_points(R[i], meta['angle_min'], meta['angle_increment'], laser_x)[::step_beams]
        pose, Hs, rms, inl = match(gm, pts, pred, prior)
        ev = np.linalg.eigvalsh(Hs[:2, :2])
        out.append((st[i], pose[0], pose[1], pose[2], rms, inl, ev[0], ev[1]))
        prev = i
    out = np.array(out)
    return out if step > 0 else out[::-1]


def locate_run(gm, scans, odo, laser_x, t_move, start=None):
    """Track the whole run from the first moving scan (global search, or the known start pose (x, y, yaw) refined by
    one scan match) and re-do the start backward from the first well-fixed pose after a corner. -> track array"""
    st, R, meta = scans
    i0 = int(np.searchsorted(st, t_move))
    pts = scan_points(R[i0], meta['angle_min'], meta['angle_increment'], laser_x)
    if start is not None:
        q, _, rms, inl = match(gm, pts, tuple(start), np.diag([1 / 0.3 ** 2, 1 / 0.3 ** 2, 1 / math.radians(10) ** 2]))
        best = [(inl, q)]
    else:
        best = global_search(gm, pts)
    if not best:
        raise SystemExit('global search found no pose for the first moving scan')
    fw = track(gm, scans, odo, best[0][1], i0, len(st) - 1, laser_x)
    # first well-fixed pose: both xy information eigenvalues high and the heading changed (a corner) by > 45 deg
    yaw = np.unwrap(fw[:, 3])
    thr = np.percentile(fw[:, 6], 60)
    j = next((k for k in range(len(fw)) if abs(yaw[k] - yaw[0]) > math.radians(45) and fw[k, 6] >= thr), None)
    if j is None or j == 0:
        return fw, best
    bw = track(gm, scans, odo, tuple(fw[j, 1:4]), i0 + j, i0, laser_x)
    fw[:j + 1] = bw
    return fw, best


# ---------------------------------------------------------------- lap and path

LAP_LEAVE_M = 2.0                              # 17 Dec (L): the car must first get this far from the lap start
LAP_MIN_DRIVEN_M = 5.0                         # ... and drive this far along its track
LAP_HEADING_DEG = 45.0                         # ... and come back within LAP_CLOSE_M heading within this of the start


def find_lap(tr, t_start):
    """17 Dec (L): one full lap from t_start. The lap ends the first time after the car has left the start by more than
    LAP_LEAVE_M (2.0 m) and driven more than LAP_MIN_DRIVEN_M (5.0 m) that it is back within LAP_CLOSE_M (0.6 m) of
    the start with the heading within LAP_HEADING_DEG (45 deg) of the start heading; the end sample is the closest one
    to the start during that pass (while it stays within LAP_CLOSE_M and the heading rule). No time window and no
    heading-turn count (16 Dec 175936: the S track reached the 2 pi count at 66 s, back at the start only at 91 s;
    the old 15 s window missed it). -> (i0, i1) or None"""
    i0 = int(np.searchsorted(tr[:, 0], t_start))
    if i0 >= len(tr) - 1:
        return None
    x0, y0, h0 = tr[i0, 1], tr[i0, 2], tr[i0, 3]
    d = np.hypot(tr[:, 1] - x0, tr[:, 2] - y0)
    driven = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2])))])
    driven = driven - driven[i0]
    dh = np.abs(np.angle(np.exp(1j * (tr[:, 3] - h0))))
    near = (d <= LAP_CLOSE_M) & (dh <= math.radians(LAP_HEADING_DEG))
    left = False
    for k in range(i0 + 1, len(tr)):
        if not left:
            left = d[k] > LAP_LEAVE_M
            continue
        if driven[k] > LAP_MIN_DRIVEN_M and near[k]:
            m = k
            while m + 1 < len(tr) and near[m + 1]:
                m += 1
            return i0, int(k + np.argmin(d[k:m + 1]))
    return None


def resample_closed(x, y, ds):
    """Closed polyline -> points every ds along the arc (the closing segment included). Ends of the lap are joined
    by spreading the gap between the last and first point linearly over the lap."""
    gapx, gapy = x[0] - x[-1], y[0] - y[-1]
    seg = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    f = s / s[-1]
    x2, y2 = x + f * gapx, y + f * gapy                     # last point = first point
    seg = np.hypot(np.diff(x2), np.diff(y2))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(8, int(round(s[-1] / ds)))
    su = np.linspace(0.0, s[-1], n, endpoint=False)
    return np.interp(su, s, x2), np.interp(su, s, y2), math.hypot(gapx, gapy)


def geometry(x, y):
    """Closed path -> (yaw, s, curvature) with periodic central differences (uniform spacing assumed)."""
    xp, yp = np.roll(x, -1), np.roll(y, -1)
    xm, ym = np.roll(x, 1), np.roll(y, 1)
    dx, dy = (xp - xm) / 2.0, (yp - ym) / 2.0
    ddx, ddy = xp - 2 * x + xm, yp - 2 * y + ym
    yaw = np.arctan2(dy, dx)
    seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    s = np.concatenate([[0.0], np.cumsum(seg)[:-1]])
    kappa = (dx * ddy - dy * ddx) / np.maximum(np.hypot(dx, dy) ** 3, 1e-12)
    return yaw, s, kappa


def kappa_limits(wheelbase, margin):
    return margin * math.tan(STEER_LEFT) / wheelbase, margin * math.tan(STEER_RIGHT) / wheelbase


def _d2(n):
    """periodic second-difference operator (n x n, sparse)"""
    from scipy import sparse
    i = np.arange(n)
    return sparse.csr_matrix((np.concatenate([np.ones(n), -2 * np.ones(n), np.ones(n)]),
                              (np.concatenate([i, i, i]), np.concatenate([(i - 1) % n, i, (i + 1) % n]))), shape=(n, n))


def build_path(px, py, ds, smooth_m, wheelbase, margin, gm=None, clear_des=0.45, max_shift_m=0.3, max_iter=500,
               widen=True, widen_max_m=0.6, method='push', fit_solver=FIT_SOLVER_DEFAULT, centerline_corridor_m=None):
    """Lap poses -> closed smooth path: periodic smoothing spline, min |p - t|^2 + lam |D2 p|^2, lam = (smooth_m/ds)^4,
    of the resampled lap (closure gap spread). With gm: the target t of every point closer than clear_des to an
    occupied cell is moved 2 cm per iteration down the distance gradient (at most max_shift_m from the lap), and
    the spline solved again, until nothing moves. widen: where |kappa| needs more than margin x the per-side
    steering limit, the targets (+/- 0.4 m, tapered) move 1 cm per iteration AWAY from the centre of curvature
    (at most widen_max_m from the lap, never closer than clear_des to a wall): the corner gets a larger radius
    (stiffening instead shrinks a hairpin and tightens it). feasible = the limit is met in the end.
    -> dict(x, y, yaw, s, kappa, gap, iters, feasible, kappa limits, length, max_dev_from_lap_m)
    11 Dec: method 'fit' = fit_path() (minimal move inside the corridor, curvature constrained; widen_max_m = the
    largest move from the lap); 'push' (default here, the self-tests' and the 6 Dec behaviour) = the loop below.
    21 Dec: fit_solver (A1, FIT_SOLVERS) for every fit_path; centerline_corridor_m (A4, None / 0 = off = 17 Dec)."""
    if method == 'centerline':
        return centerline_path(px, py, ds, smooth_m, wheelbase, margin, gm, clear_des, widen_max_m,
                               solver=fit_solver, corridor_m=centerline_corridor_m)
    if method == 'fit':
        return fit_path(px, py, ds, smooth_m, wheelbase, margin, gm, clear_des, widen_max_m, solver=fit_solver)
    if method != 'push':
        raise ValueError('method must be centerline, fit or push, got %r' % method)
    from scipy.sparse import diags
    from scipy.sparse.linalg import splu
    x0, y0, gap = resample_closed(np.asarray(px, float), np.asarray(py, float), ds)
    n = x0.size
    D2 = _d2(n)
    lu = splu((diags(np.ones(n)) + (smooth_m / ds) ** 4 * (D2.T @ D2)).tocsc())
    tx, ty = x0.copy(), y0.copy()
    x, y = lu.solve(tx), lu.solve(ty)
    kl, kr = kappa_limits(wheelbase, margin)
    half = max(1, int(round(0.4 / ds)))
    taper = 1.0 - np.abs(np.arange(-half, half + 1)) / (half + 1.0)
    it = 0
    for it in range(1, max_iter + 1):
        moved = False
        if gm is not None:                       # clearance: move the target down the distance gradient
            c, gx, gy = gm.lookup(x, y, cap=50.0)
            g = np.hypot(gx, gy)
            k = (c < clear_des) & (g > 1e-6)
            if k.any():
                step = np.minimum(0.02, clear_des - c[k])
                nx_, ny_ = tx[k] + step * gx[k] / g[k], ty[k] + step * gy[k] / g[k]
                ok = np.hypot(nx_ - x0[k], ny_ - y0[k]) <= max_shift_m
                idx = np.nonzero(k)[0][ok]
                if idx.size:
                    tx[idx], ty[idx] = nx_[ok], ny_[ok]
                    moved = True
        if widen:                                # too tight: move the target (+/- 0.4 m, tapered) away from the
            yaw_, _, kap_ = geometry(x, y)       # centre of curvature, 1 cm per iteration, never into clear_des
            bad = np.nonzero((kap_ > kl) | (kap_ < -kr))[0]
            if bad.size:
                w = np.zeros(n)
                sg = np.zeros(n)
                for b in bad:
                    j = np.arange(b - half, b + half + 1) % n
                    upd = taper > w[j]
                    w[j[upd]] = taper[upd]
                    sg[j[upd]] = -np.sign(kap_[b])
                cx_, cy_ = tx - 0.01 * w * sg * np.sin(yaw_), ty + 0.01 * w * sg * np.cos(yaw_)
                ok = (w > 0) & (np.hypot(cx_ - x0, cy_ - y0) <= widen_max_m)
                if gm is not None:
                    ok &= gm.lookup(cx_, cy_, cap=50.0)[0] >= clear_des
                if ok.any():
                    tx[ok], ty[ok] = cx_[ok], cy_[ok]
                    moved = True
        if not moved:
            break
        x, y = lu.solve(tx), lu.solve(ty)
    x, y, _ = resample_closed(np.append(x, x[0]), np.append(y, y[0]), ds)
    yaw, s, kap = geometry(x, y)
    return dict(x=x, y=y, yaw=yaw, s=s, kappa=kap, gap=gap, iters=it, kappa_left_max=kl, kappa_right_max=kr,
                feasible=bool(kap.max() <= kl + 1e-6 and -kap.min() <= kr + 1e-6),
                length=float(s[-1] + math.hypot(x[0] - x[-1], y[0] - y[-1])),
                max_dev_from_lap_m=float(np.max(np.hypot(*(np.array(_nearest(x, y, x0, y0)))))))


def _smooth_closed(px, py, ds, smooth_m):
    """resampled lap (closure gap spread) + its periodic smoothing spline -> (x0, y0, gap, x, y)"""
    from scipy.sparse import diags
    from scipy.sparse.linalg import splu
    x0, y0, gap = resample_closed(np.asarray(px, float), np.asarray(py, float), ds)
    n = x0.size
    D2 = _d2(n)
    lu = splu((diags(np.ones(n)) + (smooth_m / ds) ** 4 * (D2.T @ D2)).tocsc())
    return x0, y0, gap, lu.solve(x0), lu.solve(y0)


def corridor(gm, x, y, nx, ny, lap_tree, clear_des, max_move, step=0.01):
    """per point: the offsets n along (nx, ny) whose point is >= clear_des from an occupied cell and <= max_move from
    the driven lap (lap_tree) -> (lo, hi, want, blocked):
      0 feasible     -> [lo, hi] = the contiguous feasible interval around 0, want nan
      0 infeasible   -> [lo, hi] spans 0 and the feasible interval nearest 0, want = its nearest offset (a soft pull:
                        hard bounds there forced a jump next to a point that keeps 0 and made the line explode)
      none feasible  -> lo = hi = 0 (the point stays on the driven lap, where the car did pass), blocked"""
    offs = np.arange(-(max_move + 0.3), max_move + 0.3 + 1e-9, step)
    X = x[:, None] + offs[None, :] * nx[:, None]
    Y = y[:, None] + offs[None, :] * ny[:, None]
    dl = lap_tree.query(np.c_[X.ravel(), Y.ravel()])[0].reshape(X.shape)
    c = gm.lookup(X.ravel(), Y.ravel(), cap=50.0)[0].reshape(X.shape) if gm is not None else np.full(X.shape, 50.0)
    ok = (c >= clear_des) & (dl <= max_move)
    j0 = int(np.argmin(np.abs(offs)))
    lo, hi, want = np.zeros(len(x)), np.zeros(len(x)), np.full(len(x), np.nan)
    for i in range(len(x)):
        row = ok[i]
        if not row.any():
            continue                                             # blocked: lo = hi = 0
        if row[j0]:
            m = j0
        else:
            k = np.nonzero(row)[0]
            m = int(k[np.argmin(np.abs(k - j0))])
            want[i] = offs[m]
        a, b = m, m
        while a > 0 and row[a - 1]:
            a -= 1
        while b < len(offs) - 1 and row[b + 1]:
            b += 1
        lo[i], hi[i] = min(offs[a], 0.0), max(offs[b], 0.0)
    return lo, hi, want, ~ok.any(axis=1)


def bvls_sparse(A, b, lb, ub, tol=1e-10, max_iter=None):
    """21 Dec (A1): scipy 1.8 lsq_linear(A, b, (lb, ub), method='bvls') step by step (same start, init loop, loops A
    and B, termination tests and max_iter = n default), for a sparse A with full column rank (fit_path: the
    identity rows): each lstsq(A[:, F], b - A x_B) = the sparse solve of N_FF z = c_F - (N x_B)_F with N = A'A,
    c = A'b. -> (x, status) with scipy's status (0 = max_iter reached, 1 = KKT within tol, 2 = cost change < tol,
    3 = the unconstrained solution is inside the bounds)"""
    from scipy.sparse.linalg import spsolve
    A = A.tocsr()
    N = (A.T @ A).tocsc()
    c = A.T @ b
    n = A.shape[1]

    def solve(free, x_act):
        rhs = c[free] - (N @ x_act)[free]
        sub = N[free][:, free]
        return np.atleast_1d(spsolve(sub.tocsc(), rhs))

    x = np.atleast_1d(spsolve(N, c))                                    # x_lsq (lsq_linear: lstsq / lsmr)
    if np.all((x >= lb) & (x <= ub)):
        return x, 3
    x = x.copy()
    on_bound = np.zeros(n)
    mask = x <= lb
    x[mask] = lb[mask]
    on_bound[mask] = -1
    mask = x >= ub
    x[mask] = ub[mask]
    on_bound[mask] = 1
    free_set = on_bound == 0
    active_set = ~free_set
    free_set, = np.nonzero(free_set)
    r = A @ x - b
    cost = 0.5 * np.dot(r, r)
    g = A.T @ r
    iteration = 0
    while free_set.size > 0:                                            # initialisation loop
        iteration += 1
        z = solve(free_set, x * active_set)
        lbv = z < lb[free_set]
        ubv = z > ub[free_set]
        v = lbv | ubv
        if np.any(lbv):
            ind = free_set[lbv]
            x[ind] = lb[ind]
            active_set[ind] = True
            on_bound[ind] = -1
        if np.any(ubv):
            ind = free_set[ubv]
            x[ind] = ub[ind]
            active_set[ind] = True
            on_bound[ind] = 1
        ind = free_set[~v]
        x[ind] = z[~v]
        r = A @ x - b
        cost = 0.5 * np.dot(r, r)
        g = A.T @ r
        if np.any(v):
            free_set = free_set[~v]
        else:
            break
    max_iter = (n if max_iter is None else max_iter) + iteration
    status = None

    def kkt(g, on_bound):
        gk = g * on_bound
        f = on_bound == 0
        gk[f] = np.abs(g[f])
        return np.max(gk)
    optimality = kkt(g, on_bound)
    for iteration in range(iteration, max_iter):                       # loop A
        if optimality < tol:
            status = 1
        if status is not None:
            break
        on_bound[np.argmax(g * on_bound)] = 0
        while True:                                                     # loop B
            free_set = on_bound == 0
            active_set = ~free_set
            free_set, = np.nonzero(free_set)
            x_free = x[free_set]
            lb_free, ub_free = lb[free_set], ub[free_set]
            z = solve(free_set, x * active_set)
            lbv, = np.nonzero(z < lb_free)
            ubv, = np.nonzero(z > ub_free)
            v = np.hstack((lbv, ubv))
            if v.size > 0:
                alphas = np.hstack((lb_free[lbv] - x_free[lbv], ub_free[ubv] - x_free[ubv])) / (z[v] - x_free[v])
                i = np.argmin(alphas)
                i_free = v[i]
                alpha = alphas[i]
                x_free *= 1 - alpha
                x_free += alpha * z
                x[free_set] = x_free
                on_bound[free_set[i_free]] = -1 if i < lbv.size else 1
            else:
                x[free_set] = z
                break
        r = A @ x - b
        cost_new = 0.5 * np.dot(r, r)
        if cost - cost_new < tol * cost:
            status = 2
        cost = cost_new
        g = A.T @ r
        optimality = kkt(g, on_bound)
    return x, (0 if status is None else status)


def bounded_lsq(A, b, lo, hi, solver=FIT_SOLVER_DEFAULT):
    """21 Dec (A1): min |A x - b|^2 with lo <= x <= hi (A sparse) by one of FIT_SOLVERS -> (x, converged)"""
    from scipy.optimize import lsq_linear
    if solver == 'bvls_sparse':
        x, status = bvls_sparse(A, b, lo, hi)
        return x, bool(status > 0)
    if solver == 'bvls':
        res = lsq_linear(A.toarray(), b, bounds=(lo, hi), method='bvls')
    elif solver == 'trf':
        res = lsq_linear(A.toarray(), b, bounds=(lo, hi), method='trf', lsq_solver='exact', max_iter=FIT_TRF_MAX_ITER)
    elif solver == 'trf_lsmr':
        res = lsq_linear(A.tocsr(), b, bounds=(lo, hi), method='trf', lsq_solver='lsmr', tol=1e-12, lsmr_tol=1e-12,
                         max_iter=FIT_LSMR_MAX_ITER)
    else:
        raise ValueError('fit solver must be one of %s, got %r' % ('/'.join(FIT_SOLVERS), solver))
    return res.x, bool(res.status > 0)


def fit_path(px, py, ds, smooth_m, wheelbase, margin, gm=None, clear_des=0.45, max_move=0.6, outer=FIT_OUTER,
             target=KAPPA_TARGET, solver=FIT_SOLVER_DEFAULT):
    """11 Dec --method fit: the smallest move of the smoothed lap that keeps |kappa| <= margin x the per-side limit,
    every point >= clear_des from an occupied cell of gm (pass a despecked map) and <= max_move from the driven lap.
    Each outer step: offsets n along the normal = bounded sparse least squares (scipy lsq_linear) of
      move rows      n_i + d_i -> 0              (d_i = this point's offset from the driven lap along the normal)
      smooth rows    FIT_W_SMOOTH x (D2 n)_i / ds^2 -> 0
      curvature rows FIT_W_KAPPA x (kappa_i + kappa_i^2 n_i + (D2 n)_i / ds^2) -> target x limit, at every point that
                     ever exceeded target x its side's limit (active set, kept)
      pull rows      FIT_W_CLEAR x (n_i - want_i) where the point is closer than clear_des to a wall (corridor())
    with bounds = corridor(); then the path is moved, resampled and re-linearised. Stops early once feasible with no
    new point over the target for 5 steps. -> the build_path dict (+ kappa_lap = the smoothed lap's curvature)
    21 Dec (A1): solver = the bounded least squares (bounded_lsq, FIT_SOLVERS; default bvls = the 11 Dec solve);
    fit_solver / fit_unconverged (solves that stopped at their iteration cap) in the dict."""
    from scipy import sparse
    from scipy.spatial import cKDTree
    if solver not in FIT_SOLVERS:
        raise ValueError('fit solver must be one of %s, got %r' % ('/'.join(FIT_SOLVERS), solver))
    unconverged = 0
    x0, y0, gap, x, y = _smooth_closed(px, py, ds, smooth_m)
    kap_lap = geometry(x, y)[2]
    kl, kr = kappa_limits(wheelbase, margin)
    tree = cKDTree(np.c_[x0, y0])
    active, quiet, it, n_prev, blocked = {}, 0, 0, None, np.zeros(0, bool)
    for it in range(1, outer + 1):
        x, y, _ = resample_closed(np.append(x, x[0]), np.append(y, y[0]), ds)
        n = x.size
        yaw, _, kap = geometry(x, y)
        nx, ny = -np.sin(yaw), np.cos(yaw)
        if n != n_prev:                                          # resampling changed the count: restart the set
            active, n_prev = {}, n
        over = np.nonzero((kap > target * kl) | (kap < -target * kr))[0]
        new = sum(1 for v in over if int(v) not in active)
        for v in over:
            active[int(v)] = target * (kl if kap[v] > 0 else -kr)
        feasible = kap.max() <= kl + 1e-6 and -kap.min() <= kr + 1e-6
        quiet = quiet + 1 if (feasible and new == 0) else 0
        if quiet >= 5:
            break
        lo, hi, want, blocked = corridor(gm, x, y, nx, ny, tree, clear_des, max_move)
        _, jj = tree.query(np.c_[x, y])
        d = (x - x0[jj]) * nx + (y - y0[jj]) * ny
        D2 = _d2(n)
        rows, rhs = [sparse.identity(n, format='csr'), D2 * (FIT_W_SMOOTH / ds ** 2)], [-d, np.zeros(n)]
        pull = np.nonzero(np.isfinite(want))[0]                 # too close to a wall: soft pull into the corridor
        if pull.size:
            rows.append(sparse.csr_matrix((np.full(pull.size, FIT_W_CLEAR), (np.arange(pull.size), pull)),
                                          shape=(pull.size, n)))
            rhs.append(want[pull] * FIT_W_CLEAR)
        idx = np.array(sorted(active), dtype=int)
        if idx.size:
            K = D2[idx] / ds ** 2 + sparse.csr_matrix((kap[idx] ** 2, (np.arange(idx.size), idx)), shape=(idx.size, n))
            rows.append(K * FIT_W_KAPPA)
            rhs.append((np.array([active[k] for k in idx]) - kap[idx]) * FIT_W_KAPPA)
        lo_b = np.minimum(lo, hi - 1e-6)
        # 11 Dec: dense + bvls (exact): the sparse trf / LSMR solve stopped at its iteration cap on these stiff rows
        # (weights 1 .. 1.2e4) and returned kinks; n ~ 500 points -> ~1500 x 500, a few ms (21 Dec: minutes to hours
        # on the 20 Dec map, see FIT_SOLVERS)
        sol, ok = bounded_lsq(sparse.vstack(rows), np.concatenate(rhs), lo_b, np.maximum(hi, lo_b + 1e-6), solver)
        unconverged += 0 if ok else 1
        x, y = x + sol * nx, y + sol * ny
    x, y, _ = resample_closed(np.append(x, x[0]), np.append(y, y[0]), ds)
    yaw, s, kap = geometry(x, y)
    return dict(x=x, y=y, yaw=yaw, s=s, kappa=kap, gap=gap, iters=it, kappa_left_max=kl, kappa_right_max=kr,
                feasible=bool(kap.max() <= kl + 1e-6 and -kap.min() <= kr + 1e-6),
                length=float(s[-1] + math.hypot(x[0] - x[-1], y[0] - y[-1])),
                max_dev_from_lap_m=float(np.max(np.hypot(*(np.array(_nearest(x, y, x0, y0)))))),
                kappa_lap=dict(left=float(kap_lap.max()), right=float(-kap_lap.min())), method='fit',
                blocked_points=int(blocked.sum()), fit_solver=solver, fit_unconverged=unconverged)


# ---------------------------------------------------------------- 17 Dec (R): centre line of the free space

CL_ANCHOR_M = 3.0          # one anchor on the driven lap every this many metres (at least CL_ANCHORS_MIN)
CL_ANCHORS_MIN = 4
CL_SNAP_MAX_M = 1.0        # an anchor farther than this from the skeleton = no centre line (fallback: fit)
CL_LAP_PULL_M = 0.5        # edge weight x (1 + (distance to the driven lap / this)^2): picks the driven side of an
                           # island; the line itself stays on skeleton cells (the centre)
CL_LENGTH_RATIO = (0.6, 1.5)   # loop length / driven lap length outside this = wrong loop (fallback: fit)
CL_REFINE_M = 0.30         # the smoothed skeleton loop is moved along its normal onto the ridge of the distance
CL_REFINE_PASSES = 2       # transform (the exact centre between the walls; thinning is 1-2 cells off in bends),
CL_REFINE_SMOOTH_M = 0.30  # at most this far, each pass followed by a light smoothing of this length


class CenterlineError(Exception):
    pass


LINE_STEP = None           # 21 Dec (A3): the line step running now (printed when SESSION_LINE_TIMEOUT_S stops it)


def zhang_suen(mask):
    """binary thinning (Zhang & Suen 1984), numpy only (no scikit-image) -> 8-connected one-cell-wide skeleton"""
    img = np.pad(np.asarray(mask, bool), 1).astype(np.uint8)
    while True:
        changed = False
        for step in (0, 1):
            P = img
            p2, p3, p4 = P[:-2, 1:-1], P[:-2, 2:], P[1:-1, 2:]
            p5, p6, p7 = P[2:, 2:], P[2:, 1:-1], P[2:, :-2]
            p8, p9 = P[1:-1, :-2], P[:-2, :-2]
            nb = [p2, p3, p4, p5, p6, p7, p8, p9]
            B = sum(n.astype(np.int16) for n in nb)
            A = sum(((nb[k] == 0) & (nb[(k + 1) % 8] == 1)).astype(np.int16) for k in range(8))
            c = P[1:-1, 1:-1] == 1
            if step == 0:
                m = c & (B >= 2) & (B <= 6) & (A == 1) & ((p2 & p4 & p6) == 0) & ((p4 & p6 & p8) == 0)
            else:
                m = c & (B >= 2) & (B <= 6) & (A == 1) & ((p2 & p4 & p8) == 0) & ((p2 & p6 & p8) == 0)
            if m.any():
                img[1:-1, 1:-1][m] = 0
                changed = True
        if not changed:
            return img[1:-1, 1:-1].astype(bool)


def _nb8(sk):
    """number of 8-neighbours that are set, per cell"""
    P = np.pad(sk, 1).astype(np.int16)
    return (P[:-2, :-2] + P[:-2, 1:-1] + P[:-2, 2:] + P[1:-1, :-2] + P[1:-1, 2:] + P[2:, :-2] + P[2:, 1:-1]
            + P[2:, 2:])


def prune_spurs(sk, max_pass=100000):
    """remove end cells (<= 1 neighbour) until none is left: only loops (and the cells joining them) remain"""
    sk = sk.copy()
    for _ in range(max_pass):
        end = sk & (_nb8(sk) <= 1)
        if not end.any():
            break
        sk[end] = False
    return sk


def lap_distance_grid(gm, lap_xy, step=None):
    """21 Dec (A4): per map cell the distance (m) to the driven lap polyline (densified to res / 2)"""
    from scipy import ndimage
    step = step or gm.res / 2.0
    x, y, _ = resample_closed(np.asarray(lap_xy[:, 0], float), np.asarray(lap_xy[:, 1], float), step)
    i = np.clip(np.floor((x - gm.ox) / gm.res).astype(int), 0, gm.w - 1)
    j = np.clip(np.floor((y - gm.oy) / gm.res).astype(int), 0, gm.h - 1)
    on = np.zeros((gm.h, gm.w), bool)
    on[j, i] = True
    return ndimage.distance_transform_edt(~on) * gm.res


def free_region(gm, lap_xy, corridor_m=None):
    """cells the centre line may use: seen free, not occupied, + unknown pockets enclosed by free cells with no
    occupied cell in them (scan shadows), the 4-connected component holding the driven lap -> (mask, filled cells)
    21 Dec (A4): corridor_m > 0 -> only cells within corridor_m of the driven lap (after the pocket fill, before the
    component): an open room next to the track the car never drove no longer bends the skeleton. None / 0 = off."""
    from scipy import ndimage
    passable = gm.free & ~gm.occ
    lab, n = ndimage.label(~passable)
    border = set(np.unique(np.concatenate([lab[0], lab[-1], lab[:, 0], lab[:, -1]])))
    has_occ = set(np.unique(lab[gm.occ]))
    pocket = np.isin(lab, [k for k in range(1, n + 1) if k not in border and k not in has_occ])
    passable = passable | pocket
    if corridor_m:
        passable = passable & (lap_distance_grid(gm, lap_xy) <= float(corridor_m))
    lab, n = ndimage.label(passable)
    i = np.clip(((lap_xy[:, 0] - gm.ox) / gm.res).astype(int), 0, gm.w - 1)
    j = np.clip(((lap_xy[:, 1] - gm.oy) / gm.res).astype(int), 0, gm.h - 1)
    ids = lab[j, i]
    ids = ids[ids > 0]
    if not ids.size:
        raise CenterlineError('the driven lap is not on free map cells')
    return lab == np.bincount(ids).argmax(), int(pocket.sum())


def skeleton_loop(gm, lap_xy, ds=0.05, corridor_m=None):
    """the free space's skeleton loop along the driven lap (lap_xy, driving order) -> (x, y, info). Skeleton =
    zhang_suen of free_region, spurs pruned; graph of 8-neighbour cells, edge = step length x (1 + (d_lap /
    CL_LAP_PULL_M)^2); the loop = Dijkstra shortest paths between anchors spaced CL_ANCHOR_M along the lap, in
    the lap's order (so the loop runs the way the car drove). CenterlineError when there is no such loop."""
    from scipy import sparse
    from scipy.sparse.csgraph import dijkstra
    from scipy.spatial import cKDTree
    region, pockets = free_region(gm, lap_xy, corridor_m)
    rows = np.nonzero(region.any(axis=1))[0]
    cols = np.nonzero(region.any(axis=0))[0]
    r0, r1, c0, c1 = max(rows[0] - 1, 0), rows[-1] + 2, max(cols[0] - 1, 0), cols[-1] + 2
    sk_full = zhang_suen(region[r0:r1, c0:c1])
    sk = prune_spurs(sk_full)
    jj, ii = np.nonzero(sk)
    if jj.size < 8:
        raise CenterlineError('no loop in the skeleton of the free space (%d cells after pruning)' % jj.size)
    X = gm.ox + (ii + c0 + 0.5) * gm.res
    Y = gm.oy + (jj + r0 + 0.5) * gm.res
    lx, ly, _ = resample_closed(lap_xy[:, 0], lap_xy[:, 1], ds)
    lap_len = ds * lx.size
    d_lap = cKDTree(np.c_[lx, ly]).query(np.c_[X, Y])[0]
    idx = -np.ones(sk.shape, int)
    idx[jj, ii] = np.arange(jj.size)
    src, dst, w = [], [], []
    P = np.pad(idx, 1, constant_values=-1)
    H, W = sk.shape
    for dj, di in ((0, 1), (1, -1), (1, 0), (1, 1)):
        a, b = P[1:1 + H, 1:1 + W], P[1 + dj:1 + dj + H, 1 + di:1 + di + W]
        m = (a >= 0) & (b >= 0)
        pa, pb = a[m], b[m]
        step = gm.res * math.hypot(dj, di)
        pen = 1.0 + (0.5 * (d_lap[pa] + d_lap[pb]) / CL_LAP_PULL_M) ** 2
        src += [pa, pb]
        dst += [pb, pa]
        w += [step * pen, step * pen]
    G = sparse.csr_matrix((np.concatenate(w), (np.concatenate(src), np.concatenate(dst))), shape=(jj.size,) * 2)
    na = max(CL_ANCHORS_MIN, int(lap_len // CL_ANCHOR_M))
    ak = (np.arange(na) * lx.size) // na
    tree = cKDTree(np.c_[X, Y])
    dsnap, anchors = tree.query(np.c_[lx[ak], ly[ak]])
    if dsnap.max() > CL_SNAP_MAX_M:
        raise CenterlineError('lap point %.2f m from the skeleton (> %.1f m) at (%.2f, %.2f)' % (
            dsnap.max(), CL_SNAP_MAX_M, lx[ak][np.argmax(dsnap)], ly[ak][np.argmax(dsnap)]))
    loop = []
    for k in range(na):
        a, b = int(anchors[k]), int(anchors[(k + 1) % na])
        dist, pred = dijkstra(G, indices=a, return_predecessors=True)
        if not np.isfinite(dist[b]):
            raise CenterlineError('skeleton not connected between lap anchors %d and %d' % (k, (k + 1) % na))
        seg, v = [], b
        while v != a:
            seg.append(v)
            v = pred[v]
        loop += [a] + seg[::-1][:-1]
    loop = np.array(loop)
    keep = np.r_[True, loop[1:] != loop[:-1]]
    loop = loop[keep]
    repeated = loop.size - np.unique(loop).size        # out-and-back excursions (an anchor on a side loop)
    n_raw = loop.size
    loop = _loop_erase(loop)
    loop = np.roll(loop, -int(np.nonzero(loop == anchors[0])[0][0])) if (loop == anchors[0]).any() else loop
    px, py = X[loop], Y[loop]
    length = float(np.sum(np.hypot(np.diff(np.r_[px, px[0]]), np.diff(np.r_[py, py[0]]))))
    ratio = length / lap_len
    if not CL_LENGTH_RATIO[0] <= ratio <= CL_LENGTH_RATIO[1]:
        raise CenterlineError('skeleton loop %.2f m vs driven lap %.2f m: not one loop along the lap'
                              % (length, lap_len))
    info = dict(region_cells=int(region.sum()), unknown_pockets_filled=pockets, skeleton_cells=int(sk_full.sum()),
                pruned_cells=int(sk_full.sum() - sk.sum()), loop_cells=int(loop.size), cells_used_twice=int(repeated),
                excursion_cells_erased=int(n_raw - loop.size),
                anchors=int(na), anchor_snap_max_m=round(float(dsnap.max()), 3), loop_length_m=round(length, 3),
                lap_length_m=round(lap_len, 3), skeleton_max_dev_from_lap_m=round(float(d_lap[loop].max()), 3),
                corridor_m=float(corridor_m) if corridor_m else None)
    return px, py, info


def _loop_erase(seq):
    """cyclic loop erasure: while a cell occurs twice, the shorter of the two arcs between its visits is cut (an
    out-and-back excursion or a small side loop; the long arc is the lap) -> array"""
    seq = [int(v) for v in seq]
    while True:
        pos, hit = {}, None
        for i, v in enumerate(seq):
            if v in pos:
                hit = (pos[v], i)
                break
            pos[v] = i
        if hit is None:
            return np.array(seq, int)
        p, q = hit
        seq = seq[:p] + seq[q:] if q - p <= len(seq) - (q - p) else seq[p:q]


def narrow_lanes(path, clear, clear_des):
    """runs of points with clearance < clear_des -> [dict(s_from, s_to, clearance_min_m, lane_width_min_m)]"""
    low = np.asarray(clear) < clear_des
    out, n = [], low.size
    if not low.any():
        return out
    if low.all():
        starts = [0]
    else:
        starts = [i for i in range(n) if low[i] and not low[i - 1]]
    width = np.asarray(path['wall_left']) + np.asarray(path['wall_right']) if path.get('wall_left') is not None \
        else np.full(n, np.nan)
    for i0 in starts:
        k = [i0]
        while low[(k[-1] + 1) % n] and len(k) < n:
            k.append((k[-1] + 1) % n)
        k = np.array(k)
        out.append(dict(s_from=round(float(path['s'][k[0]]), 2), s_to=round(float(path['s'][k[-1]]), 2),
                        clearance_min_m=round(float(np.min(clear[k])), 3),
                        lane_width_min_m=round(float(np.nanmin(width[k])), 3) if np.isfinite(width[k]).any() else None))
    return out


def centerline_path(px, py, ds, smooth_m, wheelbase, margin, gm, clear_des=0.45, max_move=0.6,
                    solver=FIT_SOLVER_DEFAULT, corridor_m=None):
    """17 Dec --method centerline (DEFAULT): the skeleton loop of the free space (skeleton_loop), started at the
    point nearest the driven lap's first pose and running the way the car drove, smoothed (periodic spline,
    smooth_m) and resampled every ds. Feasible (|kappa| <= margin x the per-side limit) -> this line. Infeasible ->
    fit_path() started FROM the centre line (moves of at most max_move from it, clearance clear_des). No loop
    (CenterlineError) -> fit_path() from the driven lap as before, with the reason (centerline_failed).
    -> the build_path dict + method ('centerline' / 'centerline+fit' / 'fit (centerline failed)'), centerline info
    21 Dec: solver -> fit_path (A1); corridor_m -> free_region (A4, None = off). The step running is kept in
    LINE_STEP (A3: named when the time budget stops it)."""
    global LINE_STEP
    lap = np.c_[np.asarray(px, float), np.asarray(py, float)]
    x0, y0, _ = resample_closed(lap[:, 0], lap[:, 1], ds)
    try:
        LINE_STEP = 'centerline skeleton'
        cx, cy, info = skeleton_loop(gm, lap, ds, corridor_m)
    except CenterlineError as e:
        LINE_STEP = 'fit from the driven lap (centerline failed)'
        p = fit_path(px, py, ds, smooth_m, wheelbase, margin, gm, clear_des, max_move, solver=solver)
        p.update(method='fit (centerline failed)', centerline_failed=str(e), centerline=None)
        return p
    k = int(np.argmin(np.hypot(cx - lap[0, 0], cy - lap[0, 1])))
    cx, cy = np.roll(cx, -k), np.roll(cy, -k)
    _, _, gap, x, y = _smooth_closed(cx, cy, ds, smooth_m)
    x, y, _ = resample_closed(np.append(x, x[0]), np.append(y, y[0]), ds)
    offs = np.arange(-CL_REFINE_M, CL_REFINE_M + 1e-9, 0.01)
    shift = 0.0
    for _ in range(CL_REFINE_PASSES):
        yaw = geometry(x, y)[0]
        nx, ny = -np.sin(yaw), np.cos(yaw)
        X, Y = x[:, None] + offs[None, :] * nx[:, None], y[:, None] + offs[None, :] * ny[:, None]
        d = gm.lookup(X.ravel(), Y.ravel(), cap=50.0)[0].reshape(X.shape) - 1e-4 * np.abs(offs)[None, :]
        o = offs[np.argmax(d, axis=1)]
        shift = max(shift, float(np.abs(o).max()))
        x, y = x + o * nx, y + o * ny
        x, y = _smooth_closed(x, y, ds, CL_REFINE_SMOOTH_M)[3:5]
        x, y, _ = resample_closed(np.append(x, x[0]), np.append(y, y[0]), ds)
    k = int(np.argmin(np.hypot(x - lap[0, 0], y - lap[0, 1])))
    x, y = np.roll(x, -k), np.roll(y, -k)
    yaw, s, kap = geometry(x, y)
    kl, kr = kappa_limits(wheelbase, margin)
    feasible = bool(kap.max() <= kl + 1e-6 and -kap.min() <= kr + 1e-6)
    kap_lap = geometry(*_smooth_closed(px, py, ds, smooth_m)[3:5])[2]
    cl = dict(info, ridge_shift_max_m=round(shift, 3), feasible_before_fit=feasible,
              kappa_pct_of_lock_before_fit=dict(left=round(100 * float(kap.max()) / kappa_limits(wheelbase, 1.0)[0], 1),
                                                right=round(100 * float(-kap.min()) / kappa_limits(wheelbase, 1.0)[1], 1)))
    if not feasible:
        LINE_STEP = 'centerline+fit (fit_path from the centre line)'
        p = fit_path(x, y, ds, ds, wheelbase, margin, gm, clear_des, max_move, solver=solver)
        p.update(method='centerline+fit', centerline=cl, kappa_lap=dict(left=float(kap_lap.max()),
                                                                        right=float(-kap_lap.min())))
    else:
        p = dict(x=x, y=y, yaw=yaw, s=s, kappa=kap, gap=0.0, iters=0, kappa_left_max=kl, kappa_right_max=kr,
                 feasible=True, length=float(s[-1] + math.hypot(x[0] - x[-1], y[0] - y[-1])), method='centerline',
                 centerline=cl, blocked_points=0,
                 kappa_lap=dict(left=float(kap_lap.max()), right=float(-kap_lap.min())))
    p['gap'] = float(math.hypot(lap[0, 0] - lap[-1, 0], lap[0, 1] - lap[-1, 1]))     # the driven lap's closure gap
    p['max_dev_from_lap_m'] = float(np.max(np.hypot(*(np.array(_nearest(p['x'], p['y'], x0, y0))))))
    return p


def worst_point(path, wheelbase):
    """-> dict(side, s, pct_of_lock, kappa) at the largest |kappa| as a share of that side's 100 % lock"""
    kL, kR = kappa_limits(wheelbase, 1.0)
    k = np.asarray(path['kappa'])
    pct = np.where(k >= 0, k / kL, -k / kR) * 100.0
    i = int(np.argmax(pct))
    return dict(side='left' if k[i] >= 0 else 'right', s=round(float(path['s'][i]), 2),
                pct_of_lock=round(float(pct[i]), 1), kappa=round(float(k[i]), 4))


def wall_room(gm, x, y, yaw, max_m=WALL_RAY_MAX_M, step=None):
    """11 Dec: per point the distance along the left / right normal to the first occupied cell of gm (a despecked
    map) -> (left, right) arrays; max_m where nothing is within max_m"""
    step = step or gm.res / 2.0
    r = np.arange(0.0, max_m + 1e-9, step)
    out = []
    for sgn in (1.0, -1.0):
        nx, ny = -np.sin(yaw) * sgn, np.cos(yaw) * sgn
        X = np.asarray(x)[:, None] + r[None, :] * nx[:, None]
        Y = np.asarray(y)[:, None] + r[None, :] * ny[:, None]
        i = np.floor((X - gm.ox) / gm.res).astype(int)
        j = np.floor((Y - gm.oy) / gm.res).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < gm.w) & (j < gm.h)
        hit = inside & gm.occ[np.clip(j, 0, gm.h - 1), np.clip(i, 0, gm.w - 1)]
        first = np.where(hit.any(axis=1), np.argmax(hit, axis=1), -1)
        out.append(np.where(first >= 0, r[np.maximum(first, 0)], max_m))
    return out[0], out[1]


def _nearest(x, y, x0, y0):
    """per path point: offset to the nearest resampled lap point"""
    d = np.hypot(x[:, None] - x0[None, :], y[:, None] - y0[None, :])
    j = np.argmin(d, axis=1)
    return x - x0[j], y - y0[j]


def clearance(gm, x, y):
    return gm.lookup(np.asarray(x), np.asarray(y), cap=50.0)[0]


# ---------------------------------------------------------------- run folder I/O

def load_run(path):
    """run folder or bag dir -> (scans (stamps, ranges, meta), core (stamp, erpm), imu rows, laser x)"""
    import analyze as A
    p = Path(path).expanduser()
    bag = p / 'bag' if (p / 'bag' / 'metadata.yaml').exists() else p
    data = A.read_bag(bag)

    def st(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9
    sc = data.get('/scan') or []
    if not sc:
        raise SystemExit('no /scan in %s' % bag)
    m0 = sc[0][1]
    meta = dict(angle_min=float(m0.angle_min), angle_increment=float(m0.angle_increment))
    stamps = np.array([st(m.header) for _, m in sc])
    R = np.array([np.asarray(m.ranges, dtype=np.float32) for _, m in sc])
    core = np.array([(st(m.header), float(m.state.speed)) for _, m in data.get('/sensors/core') or []])
    imu = np.array([(st(m.header), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                     m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
                    for _, m in data.get('/imu/data_raw') or []])
    if len(core) < 10 or len(imu) < 300:
        raise SystemExit('need /sensors/core and /imu/data_raw in the bag (motion prior)')
    lx = float(vp.get(vp.load(), 'lidar.x_m'))
    for _, m in data.get('/tf_static') or []:
        for tr in m.transforms:
            if tr.child_frame_id.lstrip('/') == 'laser':
                lx = float(tr.transform.translation.x)
    return (stamps, R, meta), core, imu, lx


def write_outputs(out, tag, gm, tr, lap, path, clear, summary):
    out.mkdir(parents=True, exist_ok=True)
    with open(out / ('path_%s.csv' % tag), 'w', newline='') as fp:
        w = csv.writer(fp)
        wl, wr = path.get('wall_left'), path.get('wall_right')
        w.writerow(['x', 'y', 'yaw', 's', 'curvature'] + (['wall_left_m', 'wall_right_m'] if wl is not None else []))
        for i in range(len(path['x'])):
            w.writerow(['%.4f' % path['x'][i], '%.4f' % path['y'][i], '%.5f' % path['yaw'][i], '%.4f' % path['s'][i],
                        '%.5f' % path['kappa'][i]] + (['%.3f' % wl[i], '%.3f' % wr[i]] if wl is not None else []))
    with open(out / 'track_poses.csv', 'w', newline='') as fp:
        w = csv.writer(fp)
        w.writerow(['t', 'x', 'y', 'yaw', 'rms_m', 'inlier', 'info_min', 'info_max'])
        for r in tr:
            w.writerow(['%.4f' % r[0]] + ['%.4f' % v for v in r[1:4]] + ['%.4f' % r[4], '%.3f' % r[5],
                                                                          '%.1f' % r[6], '%.1f' % r[7]])
    (out / ('path_%s.json' % tag)).write_text(json.dumps(summary, indent=1))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, (ax, bx) = plt.subplots(1, 2, figsize=(16, 6.5), gridspec_kw=dict(width_ratios=[2.2, 1]))
        img = np.where(gm.occ, 0.0, np.where(gm.free, 1.0, 0.82))
        ax.imshow(img, origin='lower', cmap='gray', vmin=0, vmax=1,
                  extent=[gm.ox, gm.ox + gm.w * gm.res, gm.oy, gm.oy + gm.h * gm.res])
        i0, i1 = lap
        ax.plot(tr[i0:i1 + 1, 1], tr[i0:i1 + 1, 2], '-', color='#9c9c9c', lw=1.0, label='lap (matched scan poses)')
        sc = ax.scatter(path['x'], path['y'], c=path['kappa'], s=4, cmap='coolwarm',
                        vmin=-path['kappa_right_max'] / summary['steer_margin'],
                        vmax=path['kappa_left_max'] / summary['steer_margin'])
        fig.colorbar(sc, ax=ax, shrink=0.7, label='curvature 1/m (+ = left)')
        low = clear < summary['flag_m']
        ax.plot(path['x'][low], path['y'][low], 'o', mfc='none', color='#ec4647', ms=6,
                label='clearance < %.2f m (%d points)' % (summary['flag_m'], int(low.sum())))
        ax.plot(path['x'][0], path['y'][0], '^', color='#008a17', ms=10, label='s = 0')
        sp = summary.get('specks') or []
        if sp:
            ax.plot([q['x'] for q in sp], [q['y'] for q in sp], 'x', color='#b65c00', ms=6,
                    label='specks ignored (<= %d cells): %d' % (summary.get('speck_cells', SPECK_CELLS), len(sp)))
        pad = 1.0
        ax.set_xlim(path['x'].min() - pad, path['x'].max() + pad)
        ax.set_ylim(path['y'].min() - pad, path['y'].max() + pad)
        ax.set_aspect('equal')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='best')
        ax.set_title('%s: %.2f m, clearance min %.2f / mean %.2f m, |kappa| max %.2f 1/m' % (
            tag, path['length'], summary['clearance_min_m'], summary['clearance_mean_m'],
            float(np.abs(path['kappa']).max())), fontsize=9)
        bx.plot(path['s'], path['kappa'], color='#257de0', lw=1.2, label='curvature 1/m')
        bx.axhline(path['kappa_left_max'], ls=':', color='#666666')
        bx.axhline(-path['kappa_right_max'], ls=':', color='#666666')
        bx.plot(path['s'], clear, color='#f47230', lw=1.2, label='clearance m')
        bx.axhline(summary['flag_m'], ls='--', color='#ec4647', lw=0.8)
        bx.set_xlabel('s (m)')
        bx.grid(alpha=0.3)
        bx.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(out / ('path_%s.png' % tag), dpi=110)
        plt.close(fig)
    except ImportError:
        pass


class LineTimeout(Exception):
    pass


def line_timeout_s(value=None):
    """21 Dec (A3): the line time budget: value (CLI) or env SESSION_LINE_TIMEOUT_S or LINE_TIMEOUT_DEFAULT_S; <= 0 = off"""
    if value is None:
        value = os.environ.get('SESSION_LINE_TIMEOUT_S', LINE_TIMEOUT_DEFAULT_S)
    return float(value)


def build_path_budget(timeout_s, *args, **kw):
    """21 Dec (A3): build_path(*args, **kw) stopped after timeout_s (SIGALRM, main thread; <= 0 = no limit) ->
    path dict, LineTimeout(step) when stopped. LINE_STEP names the step running (centerline_path sets it)."""
    global LINE_STEP
    LINE_STEP = dict(fit='fit from the driven lap').get(kw.get('method', 'push'), kw.get('method', 'push'))
    if not timeout_s or timeout_s <= 0:
        return build_path(*args, **kw)

    def on_alarm(_signum, _frame):
        raise LineTimeout(LINE_STEP)
    old = signal.signal(signal.SIGALRM, on_alarm)
    signal.setitimer(signal.ITIMER_REAL, float(timeout_s))
    try:
        return build_path(*args, **kw)
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0.0)
        signal.signal(signal.SIGALRM, old)


def build_line(px, py, ds, smooth_m, wheelbase, margin, gm, clear_des, max_move, method, fit_solver,
               corridor_m, timeout_s, say=print):
    """21 Dec (A3): the line with its time budget: method as asked; a step that runs longer than timeout_s is printed
    in capitals and the line falls back to method fit from the driven lap (same solver, its own budget); a fallback
    that times out too -> SystemExit. -> (path dict, timeout record or None)"""
    import time as _t
    t0 = _t.monotonic()
    try:
        p = build_path_budget(timeout_s, px, py, ds, smooth_m, wheelbase, margin, gm, clear_des, widen_max_m=max_move,
                              method=method, fit_solver=fit_solver, centerline_corridor_m=corridor_m)
        return p, None
    except LineTimeout as e:
        step = str(e)
    say('LINE TIMEOUT: STEP %r (METHOD %s, FIT SOLVER %s) RAN LONGER THAN %.0f S (SESSION_LINE_TIMEOUT_S): STOPPED.'
        % (step, method.upper(), fit_solver, timeout_s))
    say('LINE FALLBACK: METHOD FIT FROM THE DRIVEN LAP (fit solver %s, budget %.0f s)' % (fit_solver, timeout_s))
    rec = dict(step=step, method=method, timeout_s=timeout_s, after_s=round(_t.monotonic() - t0, 1))
    try:
        p = build_path_budget(timeout_s, px, py, ds, smooth_m, wheelbase, margin, gm, clear_des, widen_max_m=max_move,
                              method='fit', fit_solver=fit_solver)
    except LineTimeout as e2:
        raise SystemExit('LINE TIMEOUT: THE FALLBACK (METHOD FIT FROM THE DRIVEN LAP, STEP %r) ALSO RAN LONGER THAN '
                         '%.0f S: NO RACING LINE. Try --fit-solver bvls_sparse or a longer SESSION_LINE_TIMEOUT_S.'
                         % (str(e2), timeout_s))
    p['method'] = 'fit (fallback: %s timed out after %.0f s)' % (step, timeout_s)
    rec['fallback'] = 'fit from the driven lap'
    return p, rec


def run(map_yaml, folder, out, tag, ds=0.05, smooth_m=0.6, margin=0.85, flag_m=0.35, clear_des=0.45, start=None,
        method='centerline', max_move=0.6, speck_cells=SPECK_CELLS, fit_solver=FIT_SOLVER_DEFAULT,
        corridor_m=None, timeout_s=None):
    gm = GridMap(map_yaml)
    gm_line, specks = despeck(gm, speck_cells)     # 11 Dec: specks ignored for the line, clearance and wall room
    scans, core, imu, lx = load_run(folder)
    gain = float(vp.get(vp.load(), 'drivetrain.speed_to_erpm_gain'))
    wheelbase = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    odo = odometry(core, imu, gain)
    mv = np.nonzero(np.abs(core[:, 1]) / gain > MOVE_MPS)[0]
    if not mv.size:
        raise SystemExit('the car never drove faster than %.1f m/s' % MOVE_MPS)
    t_move = core[mv[0], 0]
    tr, cands = locate_run(gm, scans, odo, lx, t_move - 0.5, start)
    lap = find_lap(tr, t_move + 2.0)
    if lap is None:
        raise SystemExit('no full lap closing within %.1f m found after the car started driving' % LAP_CLOSE_M)
    i0, i1 = lap
    timeout_s = line_timeout_s(timeout_s)
    path, timed_out = build_line(tr[i0:i1, 1], tr[i0:i1, 2], ds, smooth_m, wheelbase, margin, gm_line, clear_des,
                                 max_move, method, fit_solver, corridor_m, timeout_s)
    clear = clearance(gm_line, path['x'], path['y'])
    path['wall_left'], path['wall_right'] = wall_room(gm_line, path['x'], path['y'], path['yaw'])
    lap_kappa = path.get('kappa_lap') or (lambda k: dict(left=float(k.max()), right=float(-k.min())))(
        geometry(*_smooth_closed(tr[i0:i1, 1], tr[i0:i1, 2], ds, smooth_m)[3:5])[2])
    lockL, lockR = kappa_limits(wheelbase, 1.0)
    k0 = int(np.searchsorted(tr[:, 0], t_move))
    summary = dict(map=str(map_yaml), run=str(folder), tag=tag, ds_m=ds, smooth_m=smooth_m, steer_margin=margin,
                   steer_limits_rad=dict(left=STEER_LEFT, right=STEER_RIGHT), wheelbase_m=wheelbase,
                   kappa_limit=dict(left=round(path['kappa_left_max'], 4), right=round(path['kappa_right_max'], 4)),
                   kappa_max=dict(left=round(float(path['kappa'].max()), 4),
                                  right=round(float(-path['kappa'].min()), 4)),
                   length_m=round(path['length'], 3), points=len(path['x']), lap_closure_gap_m=round(path['gap'], 3),
                   lap=dict(t_start=round(tr[i0, 0] - scans[0][0], 2), t_end=round(tr[i1, 0] - scans[0][0], 2)),
                   start_pose_at_motion=[round(float(v), 4) for v in tr[k0, 1:4]],
                   global_candidates=[[round(sc, 3)] + [round(v, 3) for v in p] for sc, p in cands],
                   match_rms_m=dict(median=round(float(np.median(tr[:, 4])), 4), p99=round(float(np.percentile(tr[:, 4], 99)), 4)),
                   clearance_min_m=round(float(clear.min()), 3), clearance_mean_m=round(float(clear.mean()), 3),
                   flag_m=flag_m, flagged=[dict(s=round(float(path['s'][i]), 2), x=round(float(path['x'][i]), 3),
                                                y=round(float(path['y'][i]), 3), clearance_m=round(float(clear[i]), 3))
                                           for i in np.nonzero(clear < flag_m)[0]],
                   feasible=path['feasible'], clearance_iterations=path['iters'], clearance_target_m=clear_des,
                   max_deviation_from_lap_m=round(path['max_dev_from_lap_m'], 3),
                   # 11 Dec
                   method=path.get('method', method), method_requested=method, max_move_m=max_move,
                   # 21 Dec: fit solver (A1), time budget + what it stopped (A3), centre line corridor (A4)
                   fit_solver=fit_solver, fit_unconverged=path.get('fit_unconverged'), line_timeout_s=timeout_s,
                   line_timeout=timed_out, centerline_corridor_m=corridor_m,
                   kappa_target=KAPPA_TARGET if 'fit' in path.get('method', method) else None,
                   # 17 Dec (R): centre line details, why it fell back to fit, lanes narrower than --clear-m
                   centerline=path.get('centerline'), centerline_failed=path.get('centerline_failed'),
                   narrow_lanes=narrow_lanes(path, clear, clear_des),
                   kappa_pct_of_lock=dict(left=round(100 * float(path['kappa'].max()) / lockL, 1),
                                          right=round(100 * float(-path['kappa'].min()) / lockR, 1)),
                   kappa_lap_smoothed=dict(left=round(lap_kappa['left'], 4), right=round(lap_kappa['right'], 4),
                                           left_pct_of_lock=round(100 * lap_kappa['left'] / lockL, 1),
                                           right_pct_of_lock=round(100 * lap_kappa['right'] / lockR, 1)),
                   worst=worst_point(path, wheelbase),
                   speck_cells=speck_cells, specks_removed=len(specks), specks=specks,
                   blocked_points=path.get('blocked_points'),
                   clearance_min_with_specks_m=round(float(clearance(gm, path['x'], path['y']).min()), 3),
                   wall_room_min_m=dict(left=round(float(path['wall_left'].min()), 3),
                                        right=round(float(path['wall_right'].min()), 3)))
    write_outputs(Path(out), tag, gm, tr, lap, path, clear, summary)
    return summary


# ---------------------------------------------------------------- self-test

def _synthetic_track():
    """Oval room 9 x 5 m with an island (outer walls + island walls) as an occupancy grid; centre line = stadium
    with straights 4 m and radius 1.25 m."""
    res = 0.05
    W, H = int(12 / res), int(8 / res)
    occ = np.zeros((H, W), bool)
    ox, oy = -6.0, -4.0
    X, Y = np.meshgrid(ox + (np.arange(W) + 0.5) * res, oy + (np.arange(H) + 0.5) * res)

    def stadium(hx, r):        # distance-like field: <= 0 inside a stadium with half-straight hx and radius r
        dx = np.maximum(np.abs(X) - hx, 0.0)
        return np.hypot(dx, Y) - r
    occ |= np.abs(stadium(2.0, 2.0)) < 0.05          # outer wall (r 2.0)
    occ |= np.abs(stadium(2.0, 0.5)) < 0.05          # island (r 0.5)
    occ[:, :3] = occ[:, -3:] = True
    return GridMap(occ=occ, res=res, origin=(ox, oy))


def _stadium_pose(s, hx=2.0, r=1.25):
    """centreline of the synthetic track (counter-clockwise), s along it from (-hx, -r)"""
    L = 4 * hx + 2 * math.pi * r
    s = s % L
    if s < 2 * hx:
        return -hx + s, -r, 0.0
    s -= 2 * hx
    if s < math.pi * r:
        a = -math.pi / 2 + s / r
        return hx + r * math.cos(a), r * math.sin(a), a + math.pi / 2
    s -= math.pi * r
    if s < 2 * hx:
        return hx - s, r, math.pi
    s -= 2 * hx
    a = math.pi / 2 + s / r
    return -hx + r * math.cos(a), r * math.sin(a), a + math.pi / 2


def _raycast(gm, pose, laser_x, n=1440, rmax=12.0):
    x, y, th = pose
    lx, ly = x + laser_x * math.cos(th), y + laser_x * math.sin(th)
    ang = -math.pi + 2 * math.pi / n * np.arange(n)
    r = np.full(n, np.inf)
    steps = np.arange(0.02, rmax, 0.02)
    for k, a in enumerate(ang):
        if not (-135.75 <= math.degrees(a) <= 134.25):
            continue
        px, py = lx + steps * math.cos(th + a), ly + steps * math.sin(th + a)
        i = ((px - gm.ox) / gm.res).astype(int)
        j = ((py - gm.oy) / gm.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < gm.w) & (j < gm.h)
        hit = np.nonzero(ok & gm.occ[np.clip(j, 0, gm.h - 1), np.clip(i, 0, gm.w - 1)])[0]
        if hit.size:
            r[k] = steps[hit[0]]
    return r


def self_test_21dec(wheelbase):
    """21 Dec: A1 bvls_sparse = scipy bvls (random fit-like problems and the 11 Dec tight-corner fit), A3 the line time
    budget (stopped step named, fallback fit from the lap; fallback timing out too = SystemExit; env), A4 corridor"""
    import time as _t
    from scipy import sparse
    from scipy.optimize import lsq_linear
    rng = np.random.default_rng(7)
    # A1: fit_path-shaped problems (identity + stiff D2 + curvature rows), many points on the bounds
    worst, n_bound, statuses = 0.0, 0, set()
    for trial in range(12):
        n = 120
        D2 = _d2(n)
        idx = rng.choice(n, 25, replace=False)
        rows = [sparse.identity(n, format='csr'), D2 * 1200.0, (D2[idx] * 400.0 + sparse.csr_matrix(
            (np.full(25, 0.5), (np.arange(25), idx)), shape=(25, n))) * 30.0]
        A = sparse.vstack(rows).tocsr()
        b = np.concatenate([rng.normal(0, 0.3, n), np.zeros(n), rng.normal(0, 30.0, 25)])
        half = 0.02 if trial % 3 else 5.0                            # tight corridor / bounds never active
        lo, hi = -half - rng.uniform(0, 0.05, n), half + rng.uniform(0, 0.05, n)
        ref = lsq_linear(A.toarray(), b, bounds=(lo, hi), method='bvls')
        x, st = bvls_sparse(A, b, lo, hi)
        statuses.add(st)
        worst = max(worst, float(np.abs(x - ref.x).max()))
        n_bound += int(np.sum((x <= lo + 1e-12) | (x >= hi - 1e-12)))
        assert (ref.status > 0) == (st > 0), (ref.status, st)
    assert worst < 1e-8 and n_bound > 20 and 3 in statuses, (worst, n_bound, statuses)
    gm, _ = despeck(_synthetic_track())
    lap = _rounded_lap()
    t = {}
    for sv in ('bvls', 'bvls_sparse'):
        t0 = _t.process_time()
        t[sv] = build_path(lap[:, 0], lap[:, 1], 0.05, 0.4, wheelbase, 0.85, gm, 0.45, widen_max_m=0.6, method='fit',
                           fit_solver=sv)
        t[sv]['cpu'] = _t.process_time() - t0
    a, b2 = t['bvls'], t['bvls_sparse']
    assert a['feasible'] and b2['feasible'] and a['x'].size == b2['x'].size and b2['fit_solver'] == 'bvls_sparse'
    dpt = float(np.max(np.hypot(a['x'] - b2['x'], a['y'] - b2['y'])))
    assert dpt < 1e-3 and b2['fit_unconverged'] == 0, dpt
    try:
        bounded_lsq(sparse.identity(3, format='csr'), np.zeros(3), -np.ones(3), np.ones(3), 'nope')
        raise AssertionError('unknown solver accepted')
    except ValueError:
        pass
    assert FIT_SOLVER_DEFAULT == 'bvls_sparse' and 'bvls' in FIT_SOLVERS
    # A3: time budget. env / CLI value; a slow centre line step is stopped, named, and the line falls back to fit
    old_env = os.environ.pop('SESSION_LINE_TIMEOUT_S', None)
    try:
        assert line_timeout_s() == LINE_TIMEOUT_DEFAULT_S == 180.0 and line_timeout_s(5) == 5.0
        os.environ['SESSION_LINE_TIMEOUT_S'] = '42'
        assert line_timeout_s() == 42.0 and line_timeout_s(0) == 0.0
    finally:
        os.environ.pop('SESSION_LINE_TIMEOUT_S', None)
        if old_env is not None:
            os.environ['SESSION_LINE_TIMEOUT_S'] = old_env
    g3 = _stadium_grid(2.0, 2.0, 0.5)
    lap3 = _stadium_lap(2.0, 1.25)
    real_sk = globals()['skeleton_loop']
    said = []

    def slow_skeleton(*a, **k):
        _t.sleep(5.0)
        return real_sk(*a, **k)
    globals()['skeleton_loop'] = slow_skeleton
    try:
        p, rec = build_line(lap3[:, 0], lap3[:, 1], 0.05, 0.6, wheelbase, 0.85, g3, 0.45, 0.6, 'centerline',
                            'bvls_sparse', None, 2.0, say=said.append)
    finally:
        globals()['skeleton_loop'] = real_sk
    assert rec['step'] == 'centerline skeleton' and rec['fallback'] == 'fit from the driven lap', rec
    assert p['method'].startswith('fit (fallback: centerline skeleton timed out') and p['feasible'], p['method']
    assert said[0].startswith('LINE TIMEOUT: STEP ') and 'CENTERLINE' in said[0] and 'LINE FALLBACK' in said[1], said
    try:
        build_line(lap3[:, 0], lap3[:, 1], 0.05, 0.6, wheelbase, 0.85, g3, 0.45, 0.6, 'centerline', 'bvls_sparse',
                   None, 1e-3, say=said.append)
        raise AssertionError('fallback timeout not raised')
    except SystemExit as e:
        assert 'ALSO RAN LONGER' in str(e), e
    p0, rec0 = build_line(lap3[:, 0], lap3[:, 1], 0.05, 0.6, wheelbase, 0.85, g3, 0.45, 0.6, 'centerline',
                          'bvls_sparse', None, 0.0)
    assert rec0 is None and p0['method'] == 'centerline'                       # 0 = no limit, no SIGALRM left
    assert signal.getitimer(signal.ITIMER_REAL)[0] == 0.0
    # A4: corridor. Off (None / 0) = the 17 Dec region; 1.0 m keeps the open room next to the track out of it
    g4 = _stadium_grid(2.0, 2.0, 0.5, cut=lambda X, Y: (Y > 1.9) & (np.abs(X) < 1.5))
    lap4 = _stadium_lap(2.0, 1.25)
    r_off = free_region(g4, lap4)[0].sum()
    r_zero = free_region(g4, lap4, 0)[0].sum()
    r_one = free_region(g4, lap4, 1.0)[0].sum()
    assert r_off == r_zero and r_one < r_off, (r_off, r_zero, r_one)
    dl = lap_distance_grid(g4, lap4)
    reg = free_region(g4, lap4, 1.0)[0]
    assert dl[reg].max() <= 1.0 + 1e-9 and abs(dl[g4.h // 2, g4.w // 2] - 1.25) < 0.06, dl[g4.h // 2, g4.w // 2]
    pa = build_path(lap4[:, 0], lap4[:, 1], 0.05, 0.6, wheelbase, 0.85, g4, 0.45, widen_max_m=0.6, method='centerline')
    pb = build_path(lap4[:, 0], lap4[:, 1], 0.05, 0.6, wheelbase, 0.85, g4, 0.45, widen_max_m=0.6, method='centerline',
                    centerline_corridor_m=1.0)
    assert pa['centerline']['corridor_m'] is None and pb['centerline']['corridor_m'] == 1.0
    assert pb['centerline']['region_cells'] < pa['centerline']['region_cells']
    print('PASS: race_path 21 Dec A1: bvls_sparse = scipy bvls on 12 fit-shaped problems (max |dx| %.1e m, %d values on '
          'bounds, status 3 when the bounds never bind) and on the 11 Dec tight-corner fit (max point difference %.1e m;'
          ' cpu bvls %.2f s / sparse %.2f s); default fit solver bvls_sparse; unknown solver refused.'
          % (worst, n_bound, dpt, a['cpu'], b2['cpu']))
    print('PASS: race_path 21 Dec A3: SESSION_LINE_TIMEOUT_S (default 180 s, env, CLI, 0 = off); a centre line step over '
          'its budget is stopped and printed in capitals (step named), the line falls back to fit from the driven lap '
          '(feasible); a fallback over budget too = SystemExit; no timer left behind.')
    print('PASS: race_path 21 Dec A4: centerline_corridor_m off (None / 0) = the 17 Dec free region (%d cells); 1.0 m '
          'keeps only cells within 1.0 m of the driven lap (%d cells; an open room beside the track left out).'
          % (r_off, r_one))


def self_test():
    rng = np.random.default_rng(1)
    wheelbase = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    kl, kr = kappa_limits(wheelbase, 1.0)
    assert abs(kl - math.tan(0.349) / wheelbase) < 1e-12 and abs(kr - math.tan(0.315) / wheelbase) < 1e-12
    # 1. path builder on a noisy lap of a stadium with a tight (R 0.6 m < R_min ~0.71 m) bump: closed, smooth,
    #    within the limits, resampled at ds, closure gap spread
    s = np.arange(0.0, 4 * 2.0 + 2 * math.pi * 1.25, 0.02)
    P = np.array([_stadium_pose(v) for v in s])
    px = P[:, 0] + rng.normal(0, 0.01, len(s))
    py = P[:, 1] + rng.normal(0, 0.01, len(s)) + 0.15 * np.exp(-0.5 * ((P[:, 0] - 0.5) / 0.12) ** 2) * (P[:, 1] < 0)
    px[-20:] += 0.15                                        # the lap ends 0.15 m off its start
    path = build_path(px, py, 0.05, 0.4, wheelbase, 0.85)
    assert abs(np.diff(path['s']).mean() - 0.05) < 0.002, np.diff(path['s']).mean()
    assert path['kappa'].max() <= path['kappa_left_max'] + 1e-6 and -path['kappa'].min() <= path['kappa_right_max'] + 1e-6
    L = 4 * 2.0 + 2 * math.pi * 1.25
    assert abs(path['length'] - L) < 0.25, (path['length'], L)
    assert abs(path['kappa'][np.abs(path['x']) < 1.5].mean()) < 0.1                 # straights ~0
    turns = path['kappa'][(np.abs(path['x']) > 2.3)]
    assert abs(np.median(turns) - 1 / 1.25) < 0.08, np.median(turns)                 # bends ~1/R
    dclose = math.hypot(path['x'][0] - path['x'][-1], path['y'][0] - path['y'][-1])
    assert dclose < 0.06 and path['gap'] > 0.1, (dclose, path['gap'])
    yaw_jump = np.abs(np.angle(np.exp(1j * (path['yaw'][0] - path['yaw'][-1]))))
    assert yaw_jump < 0.02, yaw_jump
    # 2. a square (sharp corners) is reported as not feasible; with a map the path keeps clear_des from the walls
    sq = build_path(*_square(2.4), 0.05, 0.1, wheelbase, 0.85)
    assert not sq['feasible']
    gm0 = _synthetic_track()
    lap = np.array([_stadium_pose(v) for v in np.arange(0.0, 4 * 2.0 + 2 * math.pi * 1.25, 0.02)])
    wall = build_path(lap[:, 0], lap[:, 1] - 0.25 * (lap[:, 1] < 0), 0.05, 0.4, wheelbase, 0.85, gm0, 0.45)
    cl = clearance(gm0, wall['x'], wall['y'])
    assert cl.min() > 0.4 and wall['max_dev_from_lap_m'] <= 0.3 + 0.03, (cl.min(), wall['max_dev_from_lap_m'])
    # 3. scan matching on the synthetic room: global search finds the pose, tracking follows a lap within 3 cm
    gm = _synthetic_track()
    lx = 0.215
    truth = (-1.0, -1.25, 0.0)
    r = _raycast(gm, truth, lx)
    pts = scan_points(r, -math.pi, 2 * math.pi / 1440, lx)
    best = global_search(gm, pts)
    q = best[0][1]
    # the stadium is symmetric under a 180 deg rotation: either pose is a correct match
    ok = [math.hypot(q[0] - t[0], q[1] - t[1]) < 0.05 and abs(math.remainder(q[2] - t[2], 2 * math.pi)) < 0.03
          for t in (truth, (1.0, 1.25, math.pi))]
    assert any(ok), best[:2]
    stamps, R, poses = [], [], []
    for k, sv in enumerate(np.arange(1.0, 7.0, 0.1)):
        p = _stadium_pose(sv)
        poses.append(p)
        stamps.append(k * 0.1)
        R.append(_raycast(gm, p, lx))
    stamps = np.array(stamps)
    T = np.arange(0.0, stamps[-1] + 0.1, 0.01)
    Vv = np.full_like(T, 1.0) * 1.02                       # odometry 2 % long
    th = np.unwrap([poses[min(int(t / 0.1), len(poses) - 1)][2] for t in T])
    Wz = np.gradient(th, T)
    tr = track(gm, (stamps, np.array(R), dict(angle_min=-math.pi, angle_increment=2 * math.pi / 1440)),
               (T, Vv, Wz), (poses[0][0] + 0.1, poses[0][1], poses[0][2]), 0, len(stamps) - 1, lx)
    err = np.hypot(tr[:, 1] - np.array(poses)[:, 0], tr[:, 2] - np.array(poses)[:, 1])
    assert np.median(err[10:]) < 0.03 and err[10:].max() < 0.08, (np.median(err), err.max())  # straights = corridor
    half = P[:len(P) // 2]
    assert find_lap(np.column_stack([np.arange(len(half)) * 0.02, half, np.zeros((len(half), 4))]), 0.0) is None
    lapped = find_lap(np.column_stack([np.arange(len(P)) * 0.02, P, np.zeros((len(P), 4))]), 0.0)
    assert lapped is not None and lapped[1] > 0.9 * len(P), lapped
    self_test_11dec(wheelbase)
    self_test_lap()
    self_test_centerline(wheelbase)
    self_test_21dec(wheelbase)
    print('PASS: race_path: closed path resampled at 0.05 m, closure gap spread, |kappa| checked against %.0f %% '
          'of the steering limits (left %.3f / right %.3f 1/m at 0.349 / 0.315 rad, wheelbase %.3f m), sharp corners '
          'reported not feasible, clearance push keeps > 0.4 m, straights ~0 and bends ~1/R; scan-to-map global search and tracking (2 %% odometry scale error) '
          'median < 3 cm, max < 8 cm (the straights are a corridor); an open trajectory has no lap. No ROS.' % (85, 0.85 * kl, 0.85 * kr, wheelbase))


def self_test_lap():
    """17 Dec (L): find_lap without a time window / turn count. Synthetic: a stadium lap closes; a start that is never
    left by 2 m, a return with the opposite heading, a lap shorter than 5 m and a half lap do not; a long S-shaped lap
    whose heading count reaches 2 pi long before the return closes at the return. Real: the 16 Dec 175936 S-track
    poses (testdata/lap_175936.csv, every 5th scan-matched pose in maps_20261216c) must close near 91 s."""
    def T(pts, dt=0.05):
        a = np.asarray(pts, float)
        return np.column_stack([np.arange(len(a)) * dt, a[:, 0], a[:, 1], a[:, 2], np.zeros((len(a), 4))])
    s = np.arange(0.0, 2 * (4 * 2.0 + 2 * math.pi * 1.25), 0.05)
    lap2 = T([_stadium_pose(v) for v in s])
    i0, i1 = find_lap(lap2, 0.0)
    L1 = 4 * 2.0 + 2 * math.pi * 1.25
    assert abs(i1 * 0.05 - L1) < 0.11 and abs(lap2[i1, 1] - lap2[0, 1]) < 0.06, (i1, lap2[i1, 1:3])   # the first return
    assert find_lap(lap2[:len(s) // 4], 0.0) is None                                     # half a lap
    wig = T([(0.3 * math.sin(v), 0.0, 0.0) for v in np.arange(0, 60, 0.05)])            # never 2 m away
    assert find_lap(wig, 0.0) is None
    back = T([(v, 0.0, 0.0) for v in np.arange(0, 3.0, 0.05)] + [(3.0 - v, 0.0, math.pi) for v in np.arange(0, 3.0, 0.05)])
    assert find_lap(back, 0.0) is None                                                   # back, opposite heading
    small = np.arange(0.0, 2 * math.pi * 0.7, 0.05)                                     # loop R 0.7 = 4.4 m < 5 m
    circ = T([(1.2 * math.sin(v / 1.2), 1.2 - 1.2 * math.cos(v / 1.2), v / 1.2) for v in np.arange(0, 2 * math.pi * 1.2 + 0.3, 0.05)])
    assert find_lap(T([(0.7 * math.sin(v / 0.7), 0.7 - 0.7 * math.cos(v / 0.7), v / 0.7) for v in small]), 0.0) is None
    assert circ[find_lap(circ, 0.0)[1], 0] > 6.0                                         # R 1.2 (7.5 m) closes
    # S track: two full turns of heading before coming back (the turn count fired early on 16 Dec)
    pts, x, y, th = [], 0.0, 0.0, 0.0
    for seg_len, k in ((3.0, 0.0), (2 * math.pi * 1.0, 1.0), (1.0, 0.0), (math.pi * 1.0, -1.0), (1.0, 0.0),
                       (math.pi * 1.0, 1.0), (5.0, 0.0)):
        for _ in range(int(round(seg_len / 0.05))):
            pts.append((x, y, th))
            th += k * 0.05
            x += 0.05 * math.cos(th)
            y += 0.05 * math.sin(th)
    st = T(pts)
    r = find_lap(st, 0.0)
    near = [k for k in range(len(st)) if math.hypot(st[k, 1], st[k, 2]) < 0.6 and k > 200]
    assert (r is None and not near) or (r is not None and r[1] >= near[0]), (r, near[:3])
    f = HERE / 'testdata' / 'lap_175936.csv'
    rows = np.array([[float(v) for v in l.split(',')] for l in open(f) if l[0].isdigit() or l[0] == '-'])
    tr = np.column_stack([rows, np.zeros((len(rows), 4))])
    mv = int(np.nonzero(np.hypot(np.diff(rows[:, 1]), np.diff(rows[:, 2])) > 0.003)[0][0])
    lap = find_lap(tr, rows[mv, 0] + 2.0)
    assert lap is not None, 'the 175936 S-track lap must close'
    gap = math.hypot(rows[lap[1], 1] - rows[lap[0], 1], rows[lap[1], 2] - rows[lap[0], 2])
    assert gap <= LAP_CLOSE_M and 80.0 < rows[lap[1], 0] < 100.0, (rows[lap[1], 0], gap)
    print('PASS: race_path 17 Dec find_lap: stadium closes at the first return; half lap, never 2 m away, back with the '
          'opposite heading, a 4.4 m loop: no lap; S track with extra turns closes at the return; 16 Dec 175936 '
          '(testdata) closes at %.1f s, gap %.3f m, from %.1f s.' % (rows[lap[1], 0], gap, rows[lap[0], 0]))


def _rounded_lap(r_end=0.7, hx=2.0, r=1.25, step=0.02):
    """11 Dec: the synthetic track's lap with a too-tight right end (counter-clockwise): bottom straight to x = hx + a,
    quarter circle r_end, straight up, quarter circle r_end, top straight back, round left end r = 1.25 (feasible)"""
    a = r - r_end                                    # the rounded end reaches x = hx + a + r_end = hx + r
    pts = []
    for x in np.arange(-hx, hx + a, step):
        pts.append((x, -r))
    for t in np.arange(-math.pi / 2, 0.0, step / r_end):
        pts.append((hx + a + r_end * math.cos(t), -a + r_end * math.sin(t)))
    for y in np.arange(-a, a, step):
        pts.append((hx + r, y))
    for t in np.arange(0.0, math.pi / 2, step / r_end):
        pts.append((hx + a + r_end * math.cos(t), a + r_end * math.sin(t)))
    for x in np.arange(hx + a, -hx, -step):
        pts.append((x, r))
    for t in np.arange(math.pi / 2, 1.5 * math.pi, step / r):
        pts.append((-hx + r * math.cos(t), r * math.sin(t)))
    return np.array(pts)


def self_test_11dec(wheelbase):
    """11 Dec: speck removal, --method fit on a too-tight corner (feasible, clear, small move), wall room, CSV"""
    import tempfile
    gm = _synthetic_track()
    kl, kr = kappa_limits(wheelbase, 0.85)
    lockL, _ = kappa_limits(wheelbase, 1.0)
    # specks: 3 isolated blobs (1, 3, 8 cells) are removed, a 9-cell blob and the walls stay
    occ = gm.occ.copy()
    j0, i0 = int((-0.3 - gm.oy) / gm.res), int((0.0 - gm.ox) / gm.res)       # inside the corridor (y -1.25 side)
    occ[j0 - 20, i0] = True                                                  # 1 cell at (0.0, -1.3)
    occ[j0 - 20, i0 + 30:i0 + 33] = True                                     # 3 cells
    occ[j0 - 22:j0 - 20, i0 + 50:i0 + 54] = True                             # 8 cells (2 x 4)
    occ[j0 - 23:j0 - 20, i0 - 40:i0 - 37] = True                             # 9 cells (3 x 3): kept
    gs = GridMap(occ=occ, res=gm.res, origin=(gm.ox, gm.oy))
    g2, sp = despeck(gs, 8)
    assert len(sp) == 3 and sorted(q['cells'] for q in sp) == [1, 3, 8], sp
    assert int(gs.occ.sum() - g2.occ.sum()) == 12 and g2.occ[j0 - 22, i0 - 39] and g2.free[j0 - 20, i0]
    one = [q for q in sp if q['cells'] == 1][0]
    assert abs(one['y'] - (gm.oy + (j0 - 20 + 0.5) * gm.res)) < 1e-3 and abs(one['x'] - (gm.ox + (i0 + 0.5) * gm.res)) < 1e-3
    assert despeck(gs, 0)[1] == [] and despeck(gs, 9)[1].__len__() == 4
    assert np.array_equal(despeck(gm, 8)[0].occ, gm.occ)                     # a clean map: nothing removed
    # --method fit: right end with r 0.7 m (|kappa| 1.43 > the 85 % left limit 1.19, 100 %+ of the lock); the
    # 6 Dec push + widen loop cannot round it, fit does: feasible, >= 0.45 m from every wall, closed, small move
    lap = _rounded_lap(0.7)
    raw = build_path(lap[:, 0], lap[:, 1], 0.05, 0.4, wheelbase, 0.85, None, widen=False)
    assert raw['kappa'].max() > kl * 1.05, raw['kappa'].max()                 # the smoothed lap: well over 85 %
    push = build_path(lap[:, 0], lap[:, 1], 0.05, 0.4, wheelbase, 0.85, gm, 0.45)
    fit = build_path(lap[:, 0], lap[:, 1], 0.05, 0.4, wheelbase, 0.85, gm, 0.45, widen_max_m=0.6, method='fit')
    assert fit['blocked_points'] == 0
    assert fit['feasible'] and fit['kappa'].max() <= kl + 1e-6 and -fit['kappa'].min() <= kr + 1e-6, \
        (fit['kappa'].max(), fit['kappa'].min())
    assert fit['kappa'].max() >= 0.9 * KAPPA_TARGET * kl                    # used the room, not a needless detour
    cl = clearance(gm, fit['x'], fit['y'])
    assert cl.min() >= 0.45 - 0.02 and fit['max_dev_from_lap_m'] <= 0.6 + 0.03, (cl.min(), fit['max_dev_from_lap_m'])
    assert math.hypot(fit['x'][0] - fit['x'][-1], fit['y'][0] - fit['y'][-1]) < 0.06
    assert abs(np.diff(fit['s']).mean() - 0.05) < 0.002
    straight = (np.abs(fit['x']) < 1.0)
    assert np.abs(np.hypot(*_nearest(fit['x'][straight], fit['y'][straight], lap[:, 0], lap[:, 1]))).max() < 0.05
    wp = worst_point(fit, wheelbase)
    assert wp['side'] == 'left' and wp['pct_of_lock'] <= 85.0 + 1e-6, wp
    # a corridor too narrow for clear_des (1.5 m wide, clear 0.8 m) cannot be feasible: reported, not hidden
    tight = build_path(lap[:, 0], lap[:, 1], 0.05, 0.4, wheelbase, 0.85, gm, 0.8, widen_max_m=0.6, method='fit')
    assert not tight['feasible'] and worst_point(tight, wheelbase)['pct_of_lock'] > 85.0
    assert tight['blocked_points'] > 0 and np.abs(tight['kappa']).max() < 2.0 * lockL, np.abs(tight['kappa']).max()
    # a 9-cell obstacle ON the driven lap (y -1.3 at x -2.0; no offset clears it by 0.45 m there): those points stay
    # on the lap (blocked, reported) and the line stays smooth (no side-jumping; the bug found while writing this)
    onlap = build_path(lap[:, 0], lap[:, 1], 0.05, 0.4, wheelbase, 0.85, g2, 0.45, widen_max_m=0.6, method='fit')
    assert onlap['blocked_points'] > 0 and onlap['feasible'], (onlap['blocked_points'], onlap['kappa'].max())
    # the 6 Dec push path is still built and reported (default method of build_path stays push)
    assert push.get('method') is None and 'kappa_lap' not in push
    # wall room on the stadium centreline: island wall r 0.5 (+/- 0.05) and outer wall r 2.0 -> ~0.70 m each side
    cen = np.array([_stadium_pose(v) for v in np.arange(0.0, 4 * 2.0 + 2 * math.pi * 1.25, 0.05)])
    wl, wr = wall_room(gm, cen[:, 0], cen[:, 1], cen[:, 2])
    st = np.abs(cen[:, 0]) < 1.8
    assert np.all(np.abs(wl[st] - 0.70) <= 0.04) and np.all(np.abs(wr[st] - 0.70) <= 0.04), (wl[st].min(), wr[st].max())
    far = wall_room(GridMap(occ=np.zeros((20, 20), bool), res=0.05), np.array([0.5]), np.array([0.5]), np.array([0.0]))
    assert far[0][0] == WALL_RAY_MAX_M and far[1][0] == WALL_RAY_MAX_M
    # CSV: the first five columns as before, then wall_left_m / wall_right_m; pure_pursuit_driver.load_path reads it
    fit['wall_left'], fit['wall_right'] = wall_room(gm, fit['x'], fit['y'], fit['yaw'])
    with tempfile.TemporaryDirectory() as td:
        summ = dict(steer_margin=0.85, flag_m=0.35, clearance_min_m=float(cl.min()), clearance_mean_m=float(cl.mean()),
                    specks=sp)
        write_outputs(Path(td), 't', gm, np.column_stack([np.zeros(3), np.zeros((3, 7))]), (0, 2), fit, cl, summ)
        head = open(Path(td) / 'path_t.csv').readline().strip().split(',')
        assert head == ['x', 'y', 'yaw', 's', 'curvature', 'wall_left_m', 'wall_right_m'], head
        import pure_pursuit_driver as ppd
        lp = ppd.load_path(str(Path(td) / 'path_t.csv'))
        assert len(lp['x']) == len(fit['x']) and abs(lp['kappa'].max() - fit['kappa'].max()) < 1e-4
    print('PASS: race_path 11 Dec: specks (1 / 3 / 8-cell blobs) removed, 9-cell blob and walls kept; --method fit')
    print('      rounds an r 0.7 m end (smoothed lap %.0f %% of the lock; push loop %s) to %.0f %% (<= 85 %%), clearance'
          % (100 * raw['kappa'].max() / lockL, 'feasible' if push['feasible'] else 'INFEASIBLE',
             100 * fit['kappa'].max() / lockL))
    print('      >= 0.45 m, move %.2f m (straights < 5 cm), closed; a corridor too narrow is reported infeasible;'
          % fit['max_dev_from_lap_m'])
    print('      an obstacle on the driven lap: %d points blocked (kept on the lap), line still smooth.'
          % onlap['blocked_points'])
    print('      wall_left/right_m along the normal (0.70 m on the stadium), CSV first five columns unchanged and read')
    print('      by pure_pursuit_driver.load_path.')


def _stadium_grid(hx, r_out, r_in, extra=None, cut=None, res=0.05):
    """occupancy grid: stadium outer wall r_out, island r_in (None = no island), extra(X, Y) -> more occupied,
    cut(X, Y) -> cells made free"""
    W, H = int((2 * hx + 2 * r_out + 2.0) / res), int((2 * r_out + 2.0) / res)
    ox, oy = -(hx + r_out + 1.0), -(r_out + 1.0)
    X, Y = np.meshgrid(ox + (np.arange(W) + 0.5) * res, oy + (np.arange(H) + 0.5) * res)

    def st(r):
        return np.hypot(np.maximum(np.abs(X) - hx, 0.0), Y) - r
    occ = np.abs(st(r_out)) < 0.05
    if r_in is not None:
        occ |= np.abs(st(r_in)) < 0.05
    if extra is not None:
        occ |= extra(X, Y)
    if cut is not None:
        occ &= ~cut(X, Y)
    return GridMap(occ=occ, res=res, origin=(ox, oy))


def _stadium_lap(hx, r, n=600, cw=False):
    pts = np.array([_stadium_pose(s, hx, r)[:2] for s in np.linspace(0, 4 * hx + 2 * math.pi * r, n, endpoint=False)])
    return pts[::-1] if cw else pts


def self_test_centerline(wheelbase):
    """17 Dec (R): --method centerline on synthetic stadium tracks (corridor 1.5 m, centre r 1.25)"""
    from scipy.spatial import cKDTree
    true_c = _stadium_lap(2.0, 1.25, 2000)
    ct = cKDTree(true_c)
    gm = _stadium_grid(2.0, 2.0, 0.5)
    res = {}
    for cw in (False, True):
        lap = _stadium_lap(2.0, 0.85, cw=cw)                  # driven 0.40 m off the centre, near the island
        p = build_path(lap[:, 0], lap[:, 1], 0.05, 0.6, wheelbase, 0.85, gm, 0.45, widen_max_m=0.6, method='centerline')
        dev = ct.query(np.c_[p['x'], p['y']])[0]
        c = clearance(gm, p['x'], p['y'])
        assert p['method'] == 'centerline' and p['feasible'], p['method']
        assert dev.max() < 0.07, dev.max()                     # on the corridor centre, not on the driven lap
        assert c.min() > 0.62, c.min()                         # 0.75 - wall half thickness - smoothing
        assert abs(p['length'] - (8.0 + 2 * math.pi * 1.25)) < 0.3, p['length']
        assert math.hypot(p['x'][0] - lap[0, 0], p['y'][0] - lap[0, 1]) < 0.45     # s = 0 next to the lap start
        h_lap = math.atan2(lap[1, 1] - lap[0, 1], lap[1, 0] - lap[0, 0])
        assert abs(math.remainder(p['yaw'][0] - h_lap, 2 * math.pi)) < math.radians(20)   # the driven direction
        assert np.allclose(np.diff(p['s']), 0.05, atol=0.004)
        res[cw] = dev.max()
    # a niche in the outer wall (spur of the skeleton, pruned) + a box on the bottom straight at the centre: two
    # lanes of 0.55 m; the lap passes below it -> the line takes the lower lane, which is reported as narrow

    def extra(X, Y):
        niche = ((np.abs(np.abs(X) - 0.325) < 0.05) & (Y > 1.95) & (Y < 2.75)) | ((np.abs(X) < 0.375) &
                                                                                 (np.abs(Y - 2.725) < 0.05))
        return niche | ((np.abs(X) < 0.15) & (np.abs(Y + 1.25) < 0.15))          # niche walls + the box
    g2 = _stadium_grid(2.0, 2.0, 0.5, extra, cut=lambda X, Y: (np.abs(X) < 0.275) & (np.abs(Y - 2.0) < 0.1))
    lap = _stadium_lap(2.0, 1.25)
    lap[:, 1] = np.where((np.abs(lap[:, 0]) < 1.0) & (lap[:, 1] < 0), -1.70, lap[:, 1])
    p = build_path(lap[:, 0], lap[:, 1], 0.05, 0.3, wheelbase, 0.85, g2, 0.45, widen_max_m=0.6, method='centerline')
    assert p['method'] in ('centerline', 'centerline+fit') and p['centerline']['pruned_cells'] > 5, p['centerline']
    at0 = np.abs(p['x']) < 0.05
    assert at0.any() and (p['y'][at0 & (p['y'] < 0)] < -1.45).all(), p['y'][at0]      # lower lane
    assert (p['y'][at0 & (p['y'] > 0)] < 1.6).all()                                    # not into the niche
    p['wall_left'], p['wall_right'] = wall_room(g2, p['x'], p['y'], p['yaw'])
    nl = narrow_lanes(p, clearance(g2, p['x'], p['y']), 0.45)
    assert len(nl) == 1 and nl[0]['clearance_min_m'] < 0.3 and nl[0]['lane_width_min_m'] < 0.6, nl
    # centre r 0.8 (island r 0.1, outer r 1.5): 89 % of the left lock (> 85 %) -> fit started from the centre line
    g3 = _stadium_grid(1.5, 1.5, 0.1)
    lap = _stadium_lap(1.5, 0.8)
    p3 = build_path(lap[:, 0], lap[:, 1], 0.05, 0.6, wheelbase, 0.85, g3, 0.45, widen_max_m=0.6, method='centerline')
    assert p3['method'] == 'centerline+fit' and not p3['centerline']['feasible_before_fit'] and p3['feasible'], \
        (p3['method'], p3['centerline'])
    assert clearance(g3, p3['x'], p3['y']).min() > 0.43
    # no loop in the free space (no island): fit from the driven lap as before, with the reason
    g4 = _stadium_grid(2.0, 2.0, None)
    lap = _stadium_lap(2.0, 1.25)
    p4 = build_path(lap[:, 0], lap[:, 1], 0.05, 0.6, wheelbase, 0.85, g4, 0.45, widen_max_m=0.6, method='centerline')
    assert p4['method'] == 'fit (centerline failed)' and 'loop' in p4['centerline_failed'], p4.get('centerline_failed')
    # loop erasure: an out-and-back excursion and a wrap past the start are cut, the lap is kept
    assert list(_loop_erase([1, 2, 3, 9, 8, 9, 3, 4, 5, 6])) == [1, 2, 3, 4, 5, 6]
    assert list(_loop_erase([1, 2, 3, 4, 5, 6, 7, 8, 2])) == [2, 3, 4, 5, 6, 7, 8]
    sk = zhang_suen(np.pad(np.ones((9, 30), bool), 3))
    assert sk.sum() >= 15 and prune_spurs(sk).sum() == 0                 # a bar thins to a line, a line prunes away
    print('PASS: race_path 17 Dec centerline: skeleton loop of the free space on the corridor centre (%.3f / %.3f m '
          'off, CCW / CW lap driven 0.40 m off-centre), s = 0 at the lap start, driving direction kept, 0.05 m;'
          % (res[False], res[True]))
    print('      niche spur pruned, box: the lap\'s lane taken and reported narrow (%.2f m, width %.2f m); centre r 0.8 '
          'infeasible -> fit from the centre line (feasible, clearance >= 0.45); no loop -> fit from the lap '
          '(centerline_failed); cyclic loop erasure. No ROS.' % (nl[0]['clearance_min_m'], nl[0]['lane_width_min_m']))


def _square(side):
    """closed square of points (4 sharp corners), counter-clockwise"""
    n = 40
    t = np.linspace(0, 1, n, endpoint=False)
    xs = np.concatenate([t * side, np.full(n, side), side - t * side, np.zeros(n)])
    ys = np.concatenate([np.zeros(n), t * side, np.full(n, side), side - t * side])
    return xs, ys


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml')
    ap.add_argument('run', help='run folder (with bag/) or bag dir of a driving lap on that map')
    ap.add_argument('--out', required=True)
    ap.add_argument('--tag', default=None, help='output name (default: the run date, e.g. 20261205)')
    ap.add_argument('--ds', type=float, default=0.05)
    ap.add_argument('--smooth-m', type=float, default=0.6, help='smoothing length (m)')
    ap.add_argument('--clear-m', type=float, default=0.45,
                    help='push the path away from occupied cells closer than this (at most 0.5 m off the lap)')
    ap.add_argument('--steer-margin', type=float, default=0.85,
                    help='path curvature <= this x the steering limit (headroom for the controller)')
    ap.add_argument('--flag-m', type=float, default=0.35)
    ap.add_argument('--method', choices=('centerline', 'fit', 'push'), default='centerline',
                    help='17 Dec: centerline (default) = skeleton loop of the free space, fit started from it only '
                         'when infeasible; fit (11 Dec) = minimal move of the driven lap inside the corridor with the '
                         'curvature limit; push = the 6 Dec clearance push + widen loop')
    ap.add_argument('--max-move-m', type=float, default=0.6,
                    help='largest move of the line from the driven lap (centerline: from the centre line, if fit runs)')
    ap.add_argument('--speck-cells', type=int, default=SPECK_CELLS,
                    help='ignore occupied blobs of <= this many cells (0 = keep every cell)')
    ap.add_argument('--fit-solver', choices=FIT_SOLVERS, default=FIT_SOLVER_DEFAULT,
                    help='21 Dec: bounded least squares inside fit_path (default %s = the bvls algorithm on the '
                         'sparse normal equations; bvls = the 11 Dec dense solve, > 25 min on the 20 Dec map)'
                         % FIT_SOLVER_DEFAULT)
    ap.add_argument('--line-timeout-s', type=float, default=None,
                    help='21 Dec: stop the line step after this many seconds and fall back to --method fit from the '
                         'driven lap (default: env SESSION_LINE_TIMEOUT_S, else %.0f; 0 = no limit)'
                         % LINE_TIMEOUT_DEFAULT_S)
    ap.add_argument('--centerline-corridor-m', type=float, default=None,
                    help='21 Dec: centre line only through free cells within this distance of the driven lap '
                         '(default off = 17 Dec: the whole free component)')
    ap.add_argument('--start-pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'),
                    help='known pose of the car (map frame, rad) when it starts driving: skips the global search '
                         '(e.g. 0 0 0 on a map built from this run, whose origin is the start)')
    a = ap.parse_args()
    tag = a.tag or Path(a.run).expanduser().resolve().name[:8]
    s = run(a.map_yaml, a.run, a.out, tag, a.ds, a.smooth_m, a.steer_margin, a.flag_m, a.clear_m, a.start_pose,
            a.method, a.max_move_m, a.speck_cells, a.fit_solver, a.centerline_corridor_m, a.line_timeout_s)
    print(json.dumps({k: v for k, v in s.items() if k not in ('flagged', 'specks')}, indent=1))
    print('specks ignored (<= %d cells): %d %s' % (a.speck_cells, s['specks_removed'],
                                                   ' '.join('(%.2f, %.2f)' % (q['x'], q['y']) for q in s['specks'])))
    if not s['feasible']:
        w = s['worst']
        print('INFEASIBLE: the line needs %.0f %% of the %s steering lock at s = %.2f m (limit %.0f %%)'
              % (w['pct_of_lock'], w['side'], w['s'], 100 * a.steer_margin))
    print('flagged points (clearance < %.2f m): %d' % (a.flag_m, len(s['flagged'])))
    print('line method: %s%s, fit solver %s, line time budget %s' % (
        s['method'], ' (centre line failed: %s)' % s['centerline_failed'] if s.get('centerline_failed') else '',
        s['fit_solver'], ('%.0f s' % s['line_timeout_s']) if s['line_timeout_s'] > 0 else 'off'))
    if s.get('line_timeout'):
        print('LINE TIMEOUT: STEP %r STOPPED AFTER %.0f S; LINE = METHOD FIT FROM THE DRIVEN LAP'
              % (s['line_timeout']['step'], s['line_timeout']['timeout_s']))
    for q in s.get('narrow_lanes') or []:
        print('NARROW LANE: s %.2f-%.2f m, clearance min %.3f m < %.2f m, lane width min %s m'
              % (q['s_from'], q['s_to'], q['clearance_min_m'], a.clear_m, q['lane_width_min_m']))
    print('-> %s/path_%s.csv / .json / .png, track_poses.csv' % (a.out, tag))
    return 0


if __name__ == '__main__':
    sys.exit(main())
