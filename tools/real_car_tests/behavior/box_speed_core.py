"""Reactive box speed (21 Dec, opt-in): race at the profile speed while the line is clear, brake for a box on it.

Used by pure_pursuit_driver.py (controller pp, mpc or mpc_shadow alike: it only lowers the SPEED, never the steering).

Each scan:
  1. detector (obstacle_detector_core, same settings as the behaviour planner) -> boxes in the map frame,
  2. map filter: a box within its radius + map_tol of an occupied cell of the saved map is that wall (hoses, cartons),
  3. confirmed in 2 scans in a row (within confirm_tol), remembered memory_s after it was last seen,
  4. only boxes ON the line count: |lateral offset| - radius < corridor_m (car half-width 0.155 + margin),
     ahead of the car along the line by at most range_m,
  5. gap = arc distance to the box - its radius - front_m (rear axle -> front bumper),
     v_cap = sqrt(2 a (gap - d_stop - v t_react)), 0 below v_min -> the car comes to rest d_stop before the box.

The race driver cannot steer around the box (it follows the line); with this layer it detects, slows down from any
race speed and stops before the box instead of the guard latching. Going around stays with the behaviour driver.
Pure numpy, no ROS: tested by --self-test of this file and of pure_pursuit_driver.py.
"""
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from obstacle_detector_core import DetectorParams, detect  # noqa: E402
from follow_core import EMPTY_MEMORY, confirm_obstacles, remember_obstacles  # noqa: E402
from map_core import on_map_wall  # noqa: E402

MODES = ('off', 'shadow', 'on')


@dataclass
class BoxSpeedParams:
    mode: str = 'off'              # off | shadow (compute + status only) | on (cap the published speed)
    a_brake: float = 2.0           # m/s^2 used for the cap (below the car's measured braking)
    t_react: float = 0.30          # s, scan age + command delay (sim fit: 0.27 s command -> braking)
    d_stop: float = 0.60           # m, gap left at rest (> the guard's brake-table length at low speed)
    v_min: float = 0.10            # m/s, a cap below this is 0
    corridor_m: float = 0.30       # m, box counts when |d| - r < this
    range_m: float = 4.0           # m along the line
    front_m: float = 0.35          # m, rear axle -> front bumper
    lidar_x: float = 0.215         # m, LiDAR ahead of the rear axle
    inflate: float = 0.07          # m, the LiDAR sees one face
    map_tol: float = 0.10          # m
    confirm_tol: float = 0.30      # m
    memory_s: float = 1.0          # s
    detector: DetectorParams = field(default_factory=lambda: DetectorParams(max_detect_range=4.0))

    def check(self):
        if self.mode not in MODES:
            raise ValueError('box_speed %r: %s' % (self.mode, ' | '.join(MODES)))
        for k, lo, hi in (('a_brake', 0.3, 6.0), ('t_react', 0.0, 1.0), ('d_stop', 0.3, 3.0), ('v_min', 0.0, 0.5),
                          ('corridor_m', 0.1, 1.0), ('range_m', 1.0, 10.0), ('memory_s', 0.0, 5.0)):
            v = getattr(self, k)
            if not (lo <= v <= hi):
                raise ValueError('box_%s %r outside %s..%s' % (k, v, lo, hi))
        return self


def cap_from_gap(gap, v, p):
    """speed cap (m/s) for a box `gap` m ahead of the bumper, car at `v` m/s; inf when gap is None"""
    if gap is None:
        return math.inf
    room = gap - p.d_stop - max(0.0, v) * p.t_react
    vc = math.sqrt(2.0 * p.a_brake * room) if room > 0 else 0.0
    return vc if vc >= p.v_min else 0.0


def boxes_in_map(ranges, angle_min, angle_inc, range_min, range_max, pose, p):
    """scan -> (x, y, r) of boxes in the map frame (rear-axle pose at the scan stamp); r includes inflate"""
    obs, _ = detect(np.asarray(ranges, float), angle_min, angle_inc, range_min, range_max, p.detector)
    if not obs:
        return np.zeros(0), np.zeros(0), np.zeros(0)
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    lx, ly = x + p.lidar_x * c, y + p.lidar_x * s
    ox = np.array([o.x for o in obs])
    oy = np.array([o.y for o in obs])
    return lx + c * ox - s * oy, ly + s * ox + c * oy, np.array([o.radius for o in obs]) + p.inflate


def along_line(path, k_car, bx, by):
    """-> (ahead m along the line from point k_car, signed lateral m) for points (bx, by); nearest path point"""
    P = path
    d2 = (P['x'][None, :] - bx[:, None]) ** 2 + (P['y'][None, :] - by[:, None]) ** 2
    kb = np.argmin(d2, axis=1)
    nx, ny = -np.sin(P['yaw'][kb]), np.cos(P['yaw'][kb])
    lat = (bx - P['x'][kb]) * nx + (by - P['y'][kb]) * ny
    ahead = P['s'][kb] - P['s'][k_car]
    if P['closed']:
        ahead = np.mod(ahead, P['length'])
    return ahead, lat


class BoxSpeed:
    """update(scan..., pose_at_scan, now) each scan; cap(k_car, v, now) each tick -> (v_cap, info)"""

    def __init__(self, path, p, grid=None):
        self.path, self.p, self.grid = path, p.check(), grid
        self.prev = (np.zeros(0), np.zeros(0))
        self.mem = EMPTY_MEMORY
        self.n_seen = self.n_wall = 0

    def update(self, ranges, angle_min, angle_inc, range_min, range_max, pose, now):
        if pose is None:
            return
        mx, my, mr = boxes_in_map(ranges, angle_min, angle_inc, range_min, range_max, pose, self.p)
        self.n_seen = int(mx.size)
        if self.grid is not None and mx.size:
            wall = on_map_wall(self.grid, mx, my, mr - self.p.inflate, self.p.map_tol)
            self.n_wall = int(wall.sum())
            mx, my, mr = mx[~wall], my[~wall], mr[~wall]
        else:
            self.n_wall = 0
        ok = confirm_obstacles(*self.prev, mx, my, self.p.confirm_tol)
        self.prev = (mx, my)
        self.mem = remember_obstacles(self.mem, mx[ok], my[ok], mr[ok], now, self.p.memory_s, self.p.confirm_tol)

    def boxes(self, now):
        mx, my, mr, mt = (np.atleast_1d(a) for a in self.mem)
        keep = now - mt <= self.p.memory_s
        return mx[keep], my[keep], mr[keep]

    def cap(self, k_car, v, now):
        mx, my, mr = self.boxes(now)
        info = dict(box_n=int(mx.size), box_gap_m=None, box_lat_m=None, box_cap_mps=None,
                    box_seen=self.n_seen, box_on_wall=self.n_wall)
        if mx.size == 0:
            return math.inf, info
        ahead, lat = along_line(self.path, k_car, mx, my)
        on = (np.abs(lat) - mr < self.p.corridor_m) & (ahead > 0) & (ahead <= self.p.range_m)
        if not on.any():
            return math.inf, info
        j = np.flatnonzero(on)[np.argmin(ahead[on])]
        gap = float(ahead[j] - mr[j] - self.p.front_m)
        vc = cap_from_gap(gap, v, self.p)
        info.update(box_gap_m=round(gap, 3), box_lat_m=round(float(lat[j]), 3), box_cap_mps=round(vc, 3))
        return vc, info


# ---------------------------------------------------------------- tests (no ROS)

def fake_scan(pose, boxes, lidar_x=0.215, n=1081, fov=math.radians(270), rmax=12.0):
    """LaserScan ranges from rear-axle pose; boxes = [(x, y, half side)] axis-aligned squares; no walls"""
    x, y, th = pose
    lx, ly = x + lidar_x * math.cos(th), y + lidar_x * math.sin(th)
    a = -fov / 2 + np.arange(n) * fov / (n - 1)
    r = np.full(n, rmax)
    for bx, by, h in boxes:
        for i, ang in enumerate(a):
            dx, dy = math.cos(th + ang), math.sin(th + ang)
            t0, t1 = -1e9, 1e9
            for o, dd, lo, hi in ((lx, dx, bx - h, bx + h), (ly, dy, by - h, by + h)):
                if abs(dd) < 1e-12:
                    if not lo <= o <= hi:
                        t0, t1 = 1, 0
                    continue
                ta, tb = sorted(((lo - o) / dd, (hi - o) / dd))
                t0, t1 = max(t0, ta), min(t1, tb)
            if t0 <= t1 and t0 > 0:
                r[i] = min(r[i], t0)
    return r, -fov / 2, fov / (n - 1)


def straight_path(L=20.0, ds=0.05):
    x = np.arange(0.0, L, ds)
    y = np.zeros_like(x)
    s = x.copy()
    return dict(x=x, y=y, yaw=np.zeros_like(x), s=s, kappa=np.zeros_like(x), length=float(L), closed=False,
                n=len(x), seg=np.full(len(x), ds))


def run_straight(v_race, box_x, box_y=0.0, h=0.15, p=None, dt=0.025, a_car=None, T=12.0):
    """1-D test: car on a straight line at v_race (accel limited), box at (box_x, box_y); the car obeys the cap with
    braking a_car (default the cap's own a_brake + 20 %), command applied t_react late.
    -> dict(min_gap, v_at_box, stopped, first_cap_gap)"""
    p = p or BoxSpeedParams(mode='on')
    P = straight_path(max(box_x + 6.0, 20.0))
    bs = BoxSpeed(P, p)
    a_car = a_car or p.a_brake * 1.2
    x, v, t = 0.0, v_race, 0.0
    pipe = [v_race] * max(1, int(round(p.t_react / dt)))
    min_gap, first = math.inf, None
    while t < T:
        r, a0, ai = fake_scan((x, 0.0, 0.0), [(box_x, box_y, h)])
        bs.update(r, a0, ai, 0.02, 30.0, (x, 0.0, 0.0), t)
        k = int(np.argmin(np.abs(P['x'] - x)))
        vc, inf = bs.cap(k, v, t)
        if first is None and inf['box_gap_m'] is not None:
            first = inf['box_gap_m']
        pipe.append(min(v_race, vc))
        vcmd = pipe.pop(0)
        v = max(vcmd, v - a_car * dt) if vcmd < v else min(vcmd, v + 2.0 * dt)
        x += v * dt
        t += dt
        gap = box_x - h - (x + p.front_m)
        min_gap = min(min_gap, gap)
        if abs(box_y) < h + 0.155 and gap < 0:
            break
    return dict(min_gap=round(min_gap, 3), v_end=round(v, 3), stopped=v < 0.05, first_cap_gap=first)


def self_test():
    p = BoxSpeedParams(mode='on')
    assert cap_from_gap(None, 3.0, p) == math.inf
    assert cap_from_gap(0.5, 1.0, p) == 0.0
    assert abs(cap_from_gap(3.0, 0.0, p) - math.sqrt(2 * 2.0 * 2.4)) < 1e-9
    for bad in (dict(mode='fast'), dict(a_brake=0.0), dict(d_stop=0.1)):
        try:
            BoxSpeedParams(**bad).check()
            raise AssertionError('accepted %r' % bad)
        except ValueError:
            pass
    rows = []
    # range 6 m: at 2.5-3 m/s the 4 m default leaves no reserve (doc: 3.4 m needed at 3 m/s)
    for v, rng in ((1.0, 4.0), (1.5, 4.0), (2.0, 4.0), (2.5, 6.0), (3.0, 6.0)):
        q = BoxSpeedParams(mode='on', range_m=rng, detector=DetectorParams(max_detect_range=rng))
        r = run_straight(v, box_x=9.0, p=q)
        rows.append((v, rng, r))
        assert r['stopped'] and r['min_gap'] > 0.3, ('box on line', v, rng, r)
    q = BoxSpeedParams(mode='on')
    r = run_straight(3.0, box_x=9.0, p=q)
    rows.append((3.0, 4.0, r))
    r_off = run_straight(2.0, box_x=9.0, box_y=0.8, p=q, T=6.0)      # box beside the line: no slow-down
    assert not r_off['stopped'] and r_off['v_end'] > 1.9, r_off
    for v, rng, r in rows:
        print('  race %.1f m/s, range %.0f m: first seen at gap %s m, rest at gap %.2f m, %s' % (
            v, rng, r['first_cap_gap'], r['min_gap'], 'stopped' if r['stopped'] else 'NOT STOPPED'))
    print('  box 0.8 m beside the line at 2.0 m/s: no slow-down (v %.2f)' % r_off['v_end'])
    print('PASS: box_speed_core')
    return rows


if __name__ == '__main__':
    self_test()
