"""The mux's swept-path check, only the fields reactive_driver.select() uses, about 3x faster (23 Dec). NumPy.

Same geometry, same order of tests and same thresholds as physical_path_guard.swept_path_guard on the arc of the
commanded steer; it leaves out the report (closest returns, sector list) and computes the ray angles once.
--self-test compares ready / reason / nearest obstacle / ray count with the original on random scans.
The mux keeps using the original: this one only chooses the planner's steering.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / 'src' / 'f1tenth_bringup' / 'scripts'))
import physical_path_guard as g  # noqa: E402

_rays = {}


def _angles(amin, da, n):
    key = (amin, da, n)
    if key not in _rays:
        aa = amin + np.arange(n) * da
        sec = np.abs(aa) <= np.pi / 2
        a = aa[sec]
        _rays.clear()
        _rays[key] = (sec, a, np.cos(a)[None, :], np.sin(a)[None, :])
    return _rays[key]


def guard_lite(scan, speed_mps, steer_rad, lookahead_travel_m=None, unknown_end_m=None):
    """27 Dec AC: lookahead_travel_m / unknown_end_m as the mux passes them (brake_table mode); None = the fixed
    defaults of swept_path_guard (0.80 / 1.20 m), bit for bit as before."""
    look = g.LOOKAHEAD_TRAVEL_M if lookahead_travel_m is None else float(lookahead_travel_m)
    uend = g.UNKNOWN_END_M if unknown_end_m is None else float(unknown_end_m)
    kw = {} if lookahead_travel_m is None and unknown_end_m is None else dict(lookahead_travel_m=look, unknown_end_m=uend)
    amin, da = float(scan.angle_min), float(scan.angle_increment)
    rmin, rmax = float(scan.range_min), float(scan.range_max)
    rr = np.asarray(scan.ranges, dtype=np.float64)
    if rr.ndim != 1 or rr.size < 1000 or not (da > 0 and rmin >= 0 and rmax > rmin and speed_mps >= 0) \
            or not math.isfinite(steer_rad) or abs(steer_rad) > .5:
        return g.swept_path_guard(scan, speed_mps, steer_rad, **kw)       # odd input: the original decides
    sec, ang, ca, sa = _angles(amin, da, rr.size)
    if ang.size < 40:
        return g.swept_path_guard(scan, speed_mps, steer_rad, **kw)
    ranges = rr[sec]
    cx, cy, co, si = g._trajectory(steer_rad, look)
    m = g.EXTRA_MARGIN_M
    ox = co * (g.LIDAR_X_M - cx) + si * (g.LIDAR_Y_M - cy)
    oy = -si * (g.LIDAR_X_M - cx) + co * (g.LIDAR_Y_M - cy)
    dx = co * ca
    dx += si * sa
    dy = co * sa
    dy -= si * ca
    if (np.abs(dx) < 1e-10).any() or (np.abs(dy) < 1e-10).any():   # a ray parallel to a body side
        return g.swept_path_guard(scan, speed_mps, steer_rad, **kw)
    t1, t2 = (g.REAR_BODY_X_M - m - ox) / dx, (g.FRONT_BODY_X_M + m - ox) / dx
    t3, t4 = (-g.BODY_HALF_WIDTH_M - m - oy) / dy, (g.BODY_HALF_WIDTH_M + m - oy) / dy
    entry = np.maximum(np.maximum(np.minimum(t1, t2), np.minimum(t3, t4)), 0.)
    out = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
    cross = out >= entry
    far = np.where(cross & (out >= g.UNKNOWN_START_M) & (entry <= uend),
                   np.minimum(out, uend), 0.).max(axis=0)
    rel = far > 0
    used = int(np.count_nonzero(rel))
    if used < 30:
        return dict(ready=False, reason='NO_RELEVANT_FORWARD_RAYS', nearest_obstacle_m=None)
    valid = np.isfinite(ranges) & (ranges > rmin) & (ranges <= rmax)
    hit = valid & (cross & (ranges >= entry) & (ranges <= out)).any(axis=0)
    unk = rel & ~valid
    n_unk = int(np.count_nonzero(unk))
    d = dict(ready=False, nearest_obstacle_m=round(float(ranges[hit].min()), 3) if hit.any() else None,
             relevant_ray_count=used)
    if hit.any():
        return dict(d, reason='MEASURED_OBSTACLE_IN_SWEPT_PATH')
    if (used - n_unk) / used < g.MIN_SWEPT_KNOWN_FRACTION:
        return dict(d, reason='SWEEP_INSUFFICIENT_MEASURED_COVERAGE')
    if n_unk:
        i = np.flatnonzero(unk)
        start = np.r_[0, np.flatnonzero(np.diff(i) > 1) + 1]
        n = np.diff(np.r_[start, i.size])
        w = 2 * np.maximum.reduceat(far[i], start) * np.sin(n * da / 2)
        if round(float(w.max()), 4) > g.MAX_UNKNOWN_INTERSECTION_WIDTH_M:
            return dict(d, reason='SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE')
    if not (rel & valid).any():
        return dict(d, reason='NO_MEASURED_FORWARD_RANGES')
    return dict(d, ready=True, reason='SWEEP_PRECONDITION_PASS_NOT_SAFETY_CERTIFIED')


def same(scan, v, st, **kw):
    a, b = g.swept_path_guard(scan, v, st, **kw), guard_lite(scan, v, st, **kw)
    return all(a.get(k) == b.get(k) for k in ('ready', 'reason', 'nearest_obstacle_m', 'relevant_ray_count'))


def self_test(n=400):
    from types import SimpleNamespace
    rng = np.random.default_rng(3)
    seen = set()
    for k in range(n):
        r = np.full(1081, rng.uniform(0.6, 4.0)) + rng.normal(0, 0.02, 1081)
        for _ in range(rng.integers(0, 4)):
            i = rng.integers(200, 880)
            r[i:i + rng.integers(1, 60)] = rng.choice([np.inf, rng.uniform(0.2, 1.5)])
        sc = SimpleNamespace(ranges=r, angle_min=-math.radians(135), angle_increment=math.radians(0.25),
                             range_min=0.05, range_max=30.0)
        st = float(rng.uniform(-0.35, 0.35)) if k % 10 else 0.0
        assert same(sc, 0.5, st), (k, st)
        for L in (0.5, 0.85, 1.10, 1.50):                    # 27 Dec AC: the brake-table lengths too
            assert same(sc, 0.5, st, lookahead_travel_m=L, unknown_end_m=max(g.UNKNOWN_END_M, L + g.SPEED_TRAVEL_ZONE_EXTRA_M)), (k, st, L)
        seen.add(guard_lite(sc, 0.5, st)['reason'])
    assert len(seen) >= 3, seen
    print('PASS guard_lite: same ready / reason / nearest / ray count as swept_path_guard on %d scans (%d reasons)'
          % (n, len(seen)))


if __name__ == '__main__':
    self_test()
