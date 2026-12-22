#!/usr/bin/env python3
"""gen_vectors.py (14 Dec, item D): test vectors for test_guard_core from the numpy lines of
physical_path_guard.swept_path_guard (python impl, lines "dx=..." to "farthest=..." and the colliding np.any), in
exact hex floats. Cases: straight / left / right / full-lock trajectories at 0.80 m and the 2.0 m/s speed-dependent
travel, rays at exactly +-90 deg (the parallel rule), ranges with inf / nan / 0 / near obstacles. 17 Dec (G4): three
polyline trajectories from physical_path_guard.plan_trajectory (an S-bend plan, a plan offset 0.15 m with a kink, a
right-hand plan at the 3.0 m/s brake-table length), appended after the 14 Dec cases (those stay byte-identical).
    python3 gen_vectors.py > vectors.txt"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[3] / 'f1tenth_bringup' / 'scripts'))
import physical_path_guard as g  # noqa: E402


def numpy_sweep(steer, travel, angles, ranges, margin, unknown_end, poses=None):
    if poses is None:
        cx, cy, co, si = g._trajectory(steer, travel)
    else:                                 # 17 Dec G4: a polyline (plan) trajectory, as swept_path_guard(trajectory=)
        cx, cy = poses[:, 0][:, None], poses[:, 1][:, None]
        co, si = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    ox = co * (g.LIDAR_X_M - cx) + si * (g.LIDAR_Y_M - cy)
    oy = -si * (g.LIDAR_X_M - cx) + co * (g.LIDAR_Y_M - cy)
    dx = co * np.cos(angles)[None, :] + si * np.sin(angles)[None, :]
    dy = -si * np.cos(angles)[None, :] + co * np.sin(angles)[None, :]
    x0, x1 = g.REAR_BODY_X_M - margin, g.FRONT_BODY_X_M + margin
    y0, y1 = -g.BODY_HALF_WIDTH_M - margin, g.BODY_HALF_WIDTH_M + margin
    nx, fx = g._slab_interval(ox, dx, x0, x1)
    ny, fy = g._slab_interval(oy, dy, y0, y1)
    entry = np.maximum(np.maximum(nx, ny), 0.)
    ray_exit = np.minimum(fx, fy)
    intersect = ray_exit >= entry
    possible = intersect & (ray_exit >= g.UNKNOWN_START_M) & (entry <= unknown_end)
    farthest = np.max(np.where(possible, np.minimum(ray_exit, unknown_end), 0.), axis=0)
    hit = np.any(intersect & (ranges[None, :] >= entry) & (ranges[None, :] <= ray_exit), axis=0)
    return dict(ox=ox.ravel(), oy=oy.ravel(), co=co.ravel(), si=si.ravel(), ca=np.cos(angles), sa=np.sin(angles),
                ranges=ranges, box=[x0, x1, y0, y1, g.UNKNOWN_START_M, unknown_end], farthest=farthest,
                hit=hit.astype(int))


def hx(a):
    return ' '.join(float(v).hex() for v in a)


def main():
    rng = np.random.default_rng(20261214)
    angles = np.concatenate([np.linspace(-math.pi / 2, math.pi / 2, 181), [math.pi / 2, -math.pi / 2, 0.0]])
    out = []
    t2 = g.speed_dependent_travel(2.0, decel_mps2=2.2)
    for name, steer, travel, ue in (('straight_080', 0.0, g.LOOKAHEAD_TRAVEL_M, g.UNKNOWN_END_M),
                                    ('left_030', 0.30, g.LOOKAHEAD_TRAVEL_M, g.UNKNOWN_END_M),
                                    ('right_034', -0.34, g.LOOKAHEAD_TRAVEL_M, g.UNKNOWN_END_M),
                                    ('left_049_2mps', 0.49, t2, max(g.UNKNOWN_END_M, t2 + 0.4)),
                                    ('straight_4mps', 0.0, g.speed_dependent_travel(4.0, decel_mps2=2.2), 6.0)):
        r = rng.uniform(0.05, 3.0, angles.size)
        r[rng.random(angles.size) < 0.1] = np.inf
        r[rng.random(angles.size) < 0.03] = np.nan
        r[rng.random(angles.size) < 0.03] = 0.0
        r[90:95] = [0.25, 0.30, 0.35, 0.5, 1.0]
        v = numpy_sweep(steer, travel, angles, r, g.EXTRA_MARGIN_M, ue)
        out.append('case %s' % name)
        out.append('n %d %d' % (v['ox'].size, angles.size))
        for k in ('ox', 'oy', 'co', 'si', 'ca', 'sa', 'ranges', 'box', 'farthest'):
            out.append('%s %s' % (k, hx(v[k])))
        out.append('hit %s' % ' '.join(str(int(x)) for x in v['hit']))
    rng2 = np.random.default_rng(20261217)
    t = np.arange(0.0, 3.0, 0.05)
    plans = (('plan_sbend', t, 0.3 * np.sin(t * 2.0), 1.10),
             ('plan_offset_kink', t, 0.15 + np.where(t > 0.6, 0.4 * (t - 0.6), 0.0), 0.88),
             ('plan_right_3mps', 1.2 * np.sin(t / 1.2), -(1.2 - 1.2 * np.cos(t / 1.2)), 1.458))
    for name, px, py, length in plans:
        poses = g.plan_trajectory(px, py, length)
        r = rng2.uniform(0.05, 3.0, angles.size)
        r[rng2.random(angles.size) < 0.1] = np.inf
        r[rng2.random(angles.size) < 0.03] = np.nan
        r[90:95] = [0.25, 0.30, 0.35, 0.5, 1.0]
        ue = max(g.UNKNOWN_END_M, length + 0.4)
        v = numpy_sweep(0.0, length, angles, r, g.EXTRA_MARGIN_M, ue, poses=poses)
        out.append('case %s' % name)
        out.append('n %d %d' % (v['ox'].size, angles.size))
        for k in ('ox', 'oy', 'co', 'si', 'ca', 'sa', 'ranges', 'box', 'farthest'):
            out.append('%s %s' % (k, hx(v[k])))
        out.append('hit %s' % ' '.join(str(int(x)) for x in v['hit']))
    print('\n'.join(out))


if __name__ == '__main__':
    main()
