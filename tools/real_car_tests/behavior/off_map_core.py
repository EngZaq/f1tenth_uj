"""Boxes = scan points that are NOT on the saved map (22 Dec). NumPy, no ROS.

Why: obstacle_detector_core looks for a short piece that stands apart from its neighbours. A box that touches or
nearly touches a wall does not stand apart: it is one cluster with the wall (too long = wall), or its centre lies
within the map filter's reach of the wall (= that wall). In the 22 Dec closed-loop check the planner then saw such a
box only ~0.35 m before it and stopped (BLOCKED), although 0.8-1.0 m were free: gate X1's own setup.

Here the known walls are removed first, point by point:
  1. scan points -> map frame with the car pose at the scan stamp,
  2. a point within wall_tol of an occupied map cell is that wall: dropped,
  3. the rest is split into groups (gap > join_m) of at least min_points points and min_size m,
  4. a group longer than chunk_m is cut into pieces, one circle each (a box across the lane blocks all of it).
Needs a good pose and the map of TODAY's track: a wall that moved more than wall_tol becomes a box (the car then
slows down, goes around it or stops; it never ignores something real because of it).
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class OffMapParams:
    max_range: float = 4.0      # m
    wall_tol: float = 0.15      # m, map cell size + AMCL error + a little hose movement
    join_m: float = 0.15        # m, points closer than this (in beam order) belong together
    min_points: int = 6
    min_size: float = 0.08      # m
    chunk_m: float = 0.35       # m
    max_bearing: float = math.radians(100.0)
    align: bool = False         # 23 Dec: first fit the scan to the map's walls (below), then look for boxes
    align_reach: float = 0.30   # m, only points this near a wall take part (a box does not pull the fit)
    align_max_m: float = 0.15   # m and rad: a larger correction is not believed, the given pose is used
    align_max_rad: float = math.radians(4.0)
    # 23 Dec evening (opt-in): on the new track the pose was 8 cm / 1.5 deg off (std), 19 cm / 3.6 deg (p95), and walls
    # 0.18-0.28 m from the map's walls became boxes. strong = wide search first, then fine, little trust in the pose
    strong: bool = False
    strong_stages: tuple = ((0.60, 0.25, 5), (0.30, 0.08, 5))      # (reach m, Huber m, iterations)
    strong_sigma: tuple = (0.15, math.radians(4.0))                 # expected pose error (m, rad)
    strong_max: tuple = (0.40, math.radians(9.0))
    strong_min_gain: float = 0.02   # the fit must put at least this much more of the scan on the walls


def grow(occ, cells):
    """occupied cells grown by a disc of `cells` cells"""
    out = occ.copy()
    n = int(math.ceil(cells))
    R, C = occ.shape
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            if i * i + j * j <= cells * cells + 1e-9:
                out[max(i, 0):R + min(i, 0), max(j, 0):C + min(j, 0)] |= \
                    occ[max(-i, 0):R + min(-i, 0), max(-j, 0):C + min(-j, 0)]
    return out


def wall_distance(grid, reach):
    """distance (m) from every cell to the nearest occupied cell, capped at reach"""
    n = int(math.ceil(reach / grid.res))
    occ, (R, C) = grid.occ, grid.occ.shape
    D = np.full(occ.shape, float(reach))
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            d = math.hypot(i, j) * grid.res
            if d < reach:
                a = D[max(i, 0):R + min(i, 0), max(j, 0):C + min(j, 0)]
                a[occ[max(-i, 0):R + min(-i, 0), max(-j, 0):C + min(-j, 0)] & (a > d)] = d
    return D


class OffMapDetector:
    def __init__(self, grid, p=None):
        self.p = p or OffMapParams()
        self.wall = type(grid)(grow(grid.occ, self.p.wall_tol / grid.res), grid.res, grid.ox, grid.oy)
        self.n_wall_points = 0
        self.fix = (0.0, 0.0, 0.0)          # last correction (m, m, rad)
        if self.p.align:
            reach = max(s[0] for s in self.p.strong_stages) if self.p.strong else self.p.align_reach
            self.dist = wall_distance(grid, reach + 0.10)
            self.gy, self.gx = np.gradient(self.dist, grid.res)

    def align_strong(self, r, a, pose, lidar_x):
        """align() for a large pose error: a wide stage, then a fine one. Kept only when clearly more of the scan lies on
        the walls (within 0.08 m) than with the given pose; else align() as before."""
        p, g = self.p, self.wall
        k = np.arange(0, r.size, max(1, r.size // 240))
        rk, ak = r[k], a[k]
        bx, by = lidar_x + rk * np.cos(ak), rk * np.sin(ak)

        def look(d):
            c, s = math.cos(pose[2] + d[2]), math.sin(pose[2] + d[2])
            rx, ry = c * bx - s * by, s * bx + c * by
            u = np.clip((pose[0] + d[0] + rx - g.ox) / g.res - 0.5, 0, self.dist.shape[1] - 1.001)
            v = np.clip((pose[1] + d[1] + ry - g.oy) / g.res - 0.5, 0, self.dist.shape[0] - 1.001)
            i, j = v.astype(int), u.astype(int)
            fv, fu = v - i, u - j
            w = ((1 - fv) * (1 - fu), (1 - fv) * fu, fv * (1 - fu), fv * fu)
            return rx, ry, lambda M: w[0] * M[i, j] + w[1] * M[i, j + 1] + w[2] * M[i + 1, j] + w[3] * M[i + 1, j + 1]
        d = np.zeros(3)
        sx, sy = p.strong_sigma
        W = np.diag([1 / sx ** 2, 1 / sx ** 2, 1 / sy ** 2]) * 0.03 ** 2
        e0 = look(d)[2](self.dist)
        for reach, hub, iters in p.strong_stages:
            for _ in range(iters):
                rx, ry, at = look(d)
                e = at(self.dist)
                m = e < reach
                if m.sum() < 60:
                    return self.align(r, a, pose, lidar_x)
                gx, gy, e = at(self.gx)[m], at(self.gy)[m], e[m]
                J = np.stack([gx, gy, -gx * ry[m] + gy * rx[m]], axis=1)
                h = 1.0 / np.maximum(1.0, e / hub)
                A = (J * h[:, None]).T @ J + m.sum() / 60.0 * W
                step = np.linalg.solve(A, -(J * h[:, None]).T @ e - m.sum() / 60.0 * W @ d)
                d = d + np.clip(step, -0.10, 0.10)
        e1 = look(d)[2](self.dist)
        gain = np.mean(e1 < 0.08) - np.mean(e0 < 0.08)
        if math.hypot(d[0], d[1]) > p.strong_max[0] or abs(d[2]) > p.strong_max[1] or gain < p.strong_min_gain:
            return self.align(r, a, pose, lidar_x)
        self.fix = tuple(d)
        return pose[0] + d[0], pose[1] + d[1], pose[2] + d[2]

    def align(self, r, a, pose, lidar_x, iters=4):
        """small pose correction that puts the wall points on the map's walls (damped least squares on the distance to
        the nearest wall). 22 Dec bags: AMCL is about 5 cm / 0.8 deg off, enough to make walls look like boxes."""
        p, g = self.p, self.wall
        k = np.arange(0, r.size, max(1, r.size // 240))
        r, a = r[k], a[k]                                          # a = angle in the car frame
        bx, by = lidar_x + r * np.cos(a), r * np.sin(a)
        x, y, th = pose
        W = np.diag([1 / 0.06 ** 2, 1 / 0.06 ** 2, 1 / 0.02 ** 2]) * 0.03 ** 2      # pose sigma / range sigma
        d = np.zeros(3)
        for _ in range(iters):
            c, s = math.cos(th + d[2]), math.sin(th + d[2])
            rx, ry = c * bx - s * by, s * bx + c * by
            u = (x + d[0] + rx - g.ox) / g.res - 0.5
            v = (y + d[1] + ry - g.oy) / g.res - 0.5
            i, j = np.floor(v).astype(int), np.floor(u).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < self.dist.shape[0] - 1) & (j < self.dist.shape[1] - 1)
            i, j, fv, fu = i[ok], j[ok], (v - np.floor(v))[ok], (u - np.floor(u))[ok]
            w = ((1 - fv) * (1 - fu), (1 - fv) * fu, fv * (1 - fu), fv * fu)
            at = lambda M: w[0] * M[i, j] + w[1] * M[i, j + 1] + w[2] * M[i + 1, j] + w[3] * M[i + 1, j + 1]
            e = at(self.dist)
            near = e < p.align_reach
            if near.sum() < 60:
                self.fix = (0.0, 0.0, 0.0)
                return pose
            gx, gy, e = at(self.gx)[near], at(self.gy)[near], e[near]
            J = np.stack([gx, gy, -gx * ry[ok][near] + gy * rx[ok][near]], axis=1)
            h = 1.0 / np.maximum(1.0, e / 0.08)                    # Huber: far points count less
            step = np.linalg.solve((J * h[:, None]).T @ J + near.sum() / 60.0 * W,
                                   -(J * h[:, None]).T @ e - near.sum() / 60.0 * W @ d)
            d = d + np.clip(step, -0.08, 0.08)
        if math.hypot(d[0], d[1]) > p.align_max_m or abs(d[2]) > p.align_max_rad:
            self.fix = (0.0, 0.0, 0.0)
            return pose
        self.fix = tuple(d)
        return x + d[0], y + d[1], th + d[2]

    def __call__(self, scan, pose, lidar_x):
        """-> (x, y, r) arrays in the map frame; pose = rear axle (x, y, yaw) at the scan stamp"""
        p = self.p
        none = np.zeros(0), np.zeros(0), np.zeros(0)
        r = np.asarray(scan.ranges, float)
        a = float(scan.angle_min) + float(scan.angle_increment) * np.arange(r.size)
        with np.errstate(invalid='ignore'):
            ok = np.isfinite(r) & (r >= scan.range_min) & (r <= min(p.max_range, scan.range_max)) & \
                (np.abs(a) <= p.max_bearing)
        if p.align and p.strong:                # walls up to 10 m, all round: they fix the angle best
            with np.errstate(invalid='ignore'):
                far = np.isfinite(r) & (r >= scan.range_min) & (r <= min(10.0, scan.range_max))
            if far.sum() > 100:
                pose = self.align_strong(r[far], a[far], pose, lidar_x)
        r, a = r[ok], a[ok]
        if p.align and not p.strong and r.size > 100:
            pose = self.align(r, a, pose, lidar_x)
        a = a + pose[2]
        lx, ly = pose[0] + lidar_x * math.cos(pose[2]), pose[1] + lidar_x * math.sin(pose[2])
        x, y = lx + r * np.cos(a), ly + r * np.sin(a)
        wall = self.wall.occupied(x, y)
        self.n_wall_points = int(wall.sum())
        x, y, r = x[~wall], y[~wall], r[~wall]
        if x.size < p.min_points:
            return none
        cut = np.flatnonzero(np.hypot(np.diff(x), np.diff(y)) > p.join_m) + 1
        out = []
        for g in np.split(np.arange(x.size), cut):
            if g.size < p.min_points:
                continue
            gx, gy = x[g], y[g]
            ext = math.hypot(np.ptp(gx), np.ptp(gy))
            if ext < p.min_size:
                continue
            along = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(gx), np.diff(gy)))])
            n = max(1, int(math.ceil(ext / p.chunk_m)))
            which = np.minimum((along / max(along[-1], 1e-9) * n).astype(int), n - 1)
            for k in range(n):
                m = which == k
                if m.sum() < 2:
                    continue
                cx, cy = 0.5 * (gx[m].min() + gx[m].max()), 0.5 * (gy[m].min() + gy[m].max())
                rad = max(0.05, float(np.hypot(gx[m] - cx, gy[m] - cy).max()))
                out.append((cx, cy, rad))
        if not out:
            return none
        return tuple(np.array(v) for v in zip(*out))


def self_test():
    from map_core import OccGrid
    occ = np.zeros((60, 200), bool)
    occ[4], occ[44] = True, True                       # walls at y = 0.2 and 2.2, 5 cm cells
    g = OccGrid(occ, 0.05, 0.0, 0.0)
    det = OffMapDetector(g)
    pose, n = (1.0, 1.2, 0.0), 1081
    ang = -math.radians(135) + np.arange(n) * math.radians(0.25)

    def scan(box, shift=0.0):
        r = np.full(n, np.inf)
        for i, a in enumerate(ang):
            for d in np.arange(0.1, 6.0, 0.01):
                px, py = pose[0] + 0.215 + d * math.cos(a), pose[1] + d * math.sin(a)
                if py <= 0.225 + shift or py >= 2.225 + shift or (box and box[0] <= px <= box[1] and box[2] <= py <= box[3]):
                    r[i] = d
                    break
        from types import SimpleNamespace
        return SimpleNamespace(ranges=r, angle_min=ang[0], angle_increment=math.radians(0.25), range_min=0.05, range_max=30.0)
    assert det(scan(None), pose, 0.215)[0].size == 0, 'empty lane'
    assert det(scan(None, 0.08), pose, 0.215)[0].size == 0, 'pose 8 cm off: still no box'
    x, y, r = det(scan((3.5, 3.8, 0.2, 0.8)), pose, 0.215)      # touches the right wall
    assert x.size >= 1 and (y + r).max() > 0.75 and abs(x.min() - 3.5) < 0.2, (x, y, r)
    x, y, r = det(scan((3.5, 3.8, 0.2, 2.2)), pose, 0.215)      # across the whole lane
    gaps = np.sort(np.concatenate([y - r, y + r]))
    assert x.size >= 3 and gaps[0] < 0.45 and gaps[-1] > 1.95, (x, y, r)
    bad = (pose[0], pose[1] + 0.07, math.radians(1.8))        # 7 cm + 1.8 deg off (22 Dec p95: 6 cm, 1.8 deg)
    da = OffMapDetector(g, OffMapParams(align=True))
    assert det(scan(None), bad, 0.215)[0].size > 0 and da(scan(None), bad, 0.215)[0].size == 0, 'align: walls stay walls'
    assert -0.11 < da.fix[1] < -0.03 and -math.radians(2.5) < da.fix[2] < -math.radians(0.7), da.fix   # damped: part of it
    x, y, r = da(scan((3.5, 3.8, 0.2, 0.8)), bad, 0.215)
    assert x.size >= 1 and (y + r).max() > 0.75, 'align: the box at the wall is still seen'
    print('PASS off_map_core: align: walls stay walls at a 7 cm + 1.8 deg pose error, empty lane 0 boxes (also 8 cm pose error), box touching a wall seen, box across the lane covered')


if __name__ == '__main__':
    self_test()
