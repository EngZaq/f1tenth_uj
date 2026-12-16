#!/usr/bin/env python3
"""Moving objects on the path (M2, task 2.2): classify a track and predict where it goes. NumPy only, no ROS.

Input: tracker_core track dicts (map frame) and the racing path (frenet_core.Path, the same CSV the planner follows).

  F24 frenet_velocity(path, x, y, vx, vy) -> (s, d, vs, vd)   velocity along (vs) and across (vd) the path
  F25 classify(...)                        -> STATIC / SAME / ONCOMING / CROSSING / UNSURE   (one sample)
  F26 ClassVote                            hysteresis: a class must hold `hold_s` before it is reported
  F27 predict_sd(...)                      constant-velocity prediction over `horizon_s`, in (s, d)
  F28 corridor_window(...)                 when the predicted object is inside the car's corridor |d - d_car| <= w
  F30 DisplacementGate                     a moving class also needs the track to have MOVED disp_min in disp_window

Classes (MotionParams):
  STATIC    speed < v_static (0.10 m/s: a still box reads < 0.06 m/s at 4 cm detector noise, 95 %)
  UNSURE    the velocity is not known well enough yet (std_vel > max_std_vel) -> treated as static by the caller
  CROSSING  |vd| >= cross_ratio * |vs| (heading at least 45 deg off the path direction)
  SAME      moving along the path, same direction as the car (vs > 0)
  ONCOMING  moving along the path against the car (vs < 0)
  F30 (16 Dec, real bags): SAME / ONCOMING / CROSSING only if the track also moved >= disp_min (0.35 m) within the last
  disp_window (3 s, or since it was first tracked); else STATIC. On run 181248 (15 Dec) the still boxes, seen from the
  driving car, read up to 0.30 m/s (the detector sees a different face as the car passes, so the box centre slides)
  but drifted at most 0.27 m for any window: without the gate they caused 2 YIELDs and 2 TRAILs while driving, with
  it none. Cost: an object slower than about 0.12 m/s counts as still (the planner treats it as a box), and a moving
  one is called moving 0.35 m after it is first tracked (0.9 s at 0.4 m/s, 1.4 s at 0.25 m/s).
"""
from dataclasses import dataclass

import numpy as np

from frenet_core import _frame, xy_to_sd

STATIC, SAME, ONCOMING, CROSSING, UNSURE = 'STATIC', 'SAME', 'ONCOMING', 'CROSSING', 'UNSURE'


@dataclass
class MotionParams:
    v_static: float = 0.10        # m/s, below = STATIC
    cross_ratio: float = 1.0      # |vd| / |vs| at or above = CROSSING (1.0 = 45 deg)
    max_std_vel: float = 0.10     # m/s, track velocity 1-sigma above this = UNSURE
    hold_s: float = 0.2           # s a new class must hold before ClassVote reports it
    disp_min: float = 0.35        # m a track must have moved within disp_window to be called moving (F30)
    disp_window: float = 3.0      # s (still boxes on 181248: drift stays below 0.27 m for any window)
    horizon_s: float = 1.5        # s of prediction
    step_s: float = 0.1           # s between prediction points

    def __post_init__(self):
        for k in ('v_static', 'cross_ratio', 'max_std_vel', 'horizon_s', 'step_s', 'disp_min', 'disp_window'):
            v = getattr(self, k)
            if not (np.isfinite(v) and v > 0):
                raise ValueError('%s must be finite and > 0, got %r' % (k, v))
        if not (np.isfinite(self.hold_s) and self.hold_s >= 0):
            raise ValueError('hold_s must be finite and >= 0')


def frenet_velocity(path, x, y, vx, vy):
    """F24: (s, d) of the point and its velocity split into along-path vs (+ = driving direction) and across-path
    vd (+ = left). Scalars."""
    s, d = xy_to_sd(path, float(x), float(y))
    _, _, h, _ = _frame(path, np.array([s]))
    c, sn = float(np.cos(h[0])), float(np.sin(h[0]))
    return s, d, vx * c + vy * sn, -vx * sn + vy * c


def classify(vs, vd, std_vel, p=MotionParams()):
    """F25: one sample -> class string."""
    if not all(np.isfinite(v) for v in (vs, vd, std_vel)):
        return UNSURE
    if std_vel > p.max_std_vel:
        return UNSURE
    if np.hypot(vs, vd) < p.v_static:
        return STATIC
    if abs(vd) >= p.cross_ratio * abs(vs):
        return CROSSING
    return SAME if vs > 0 else ONCOMING


class ClassVote:
    """F26: per track id, the reported class changes only after the new one held `hold_s` (first sample = reported at
    once). Drop ids that are gone with forget(ids)."""

    def __init__(self, p=MotionParams()):
        self.p = p
        self.state = {}          # id -> [reported, candidate, candidate_since]

    def update(self, tid, cls, t):
        st = self.state.get(tid)
        if st is None:
            self.state[tid] = [cls, cls, t]
            return cls
        if cls == st[0]:
            st[1], st[2] = cls, t
        elif cls != st[1]:
            st[1], st[2] = cls, t
        if st[1] != st[0] and t - st[2] >= self.p.hold_s:
            st[0] = st[1]
        return st[0]

    def forget(self, keep_ids):
        for k in list(self.state):
            if k not in keep_ids:
                del self.state[k]


class DisplacementGate:
    """F30: per track id, the positions of the last `disp_window` s. moved(id, t, x, y) -> distance from the oldest
    kept position (the first one while the track is younger than the window). gate(cls, ...) turns a moving class into
    STATIC when the track has not moved `disp_min`."""

    def __init__(self, p=MotionParams()):
        self.p = p
        self.hist = {}           # id -> list of (t, x, y), oldest first

    def moved(self, tid, t, x, y):
        h = self.hist.setdefault(tid, [])
        h.append((t, x, y))
        while len(h) > 1 and t - h[1][0] >= self.p.disp_window:      # keep one point at or before t - window
            h.pop(0)
        return float(np.hypot(x - h[0][1], y - h[0][2]))

    def gate(self, cls, tid, t, x, y):
        d = self.moved(tid, t, x, y)
        return STATIC if cls in (SAME, ONCOMING, CROSSING) and d < self.p.disp_min else cls

    def forget(self, keep_ids):
        for k in list(self.hist):
            if k not in keep_ids:
                del self.hist[k]


def predict_sd(path, x, y, vx, vy, p=MotionParams()):
    """F27: times t (k,), and the predicted object's Frenet (s, d) at those times (constant velocity, map frame,
    then converted). t[0] = 0."""
    t = np.arange(0.0, p.horizon_s + 1e-9, p.step_s)
    px, py = x + vx * t, y + vy * t
    s, d = xy_to_sd(path, px, py)
    return t, np.asarray(s, float), np.asarray(d, float)


def corridor_window(t, s_obj, d_obj, s_car, d_car, half_width, s_ahead_max, path_length=None):
    """F28: first and last prediction time at which the object is in the car's corridor: |d - d_car| <= half_width
    and 0 <= (s - s_car) <= s_ahead_max (ahead of the car, wrapped on a closed path of length path_length).
    -> (t_in, t_out) or None."""
    ds = np.asarray(s_obj, float) - float(s_car)
    if path_length:
        ds = np.mod(ds, path_length)
    inside = (np.abs(np.asarray(d_obj, float) - d_car) <= half_width) & (ds >= 0) & (ds <= s_ahead_max)
    if not inside.any():
        return None
    k = np.flatnonzero(inside)
    return float(t[k[0]]), float(t[k[-1]])


# ---------------------------------------------------------------- F29 the moving-object layer (task 2.3)
from dataclasses import field  # noqa: E402

from tracker_core import Tracker, TrackerParams  # noqa: E402

NONE, TRAIL, YIELD = 'NONE', 'TRAIL', 'YIELD'


@dataclass
class MovingParams:
    """Behaviour toward moving objects on the path. Defaults for the 0.18 m car at 0.3-0.7 m/s."""
    tracker: TrackerParams = field(default_factory=TrackerParams)
    motion: MotionParams = field(default_factory=MotionParams)
    corridor_half: float = 0.40   # m: car half 0.155 + box half 0.125 + 0.12 margin, around the car's d
    look_s: float = 3.0           # m of path ahead of the car front that counts
    front_m: float = 0.305        # m, car front ahead of the rear axle (the planner's s is the rear axle)
    obj_half: float = 0.125       # m, assumed half size of the object along the path
    gap_min: float = 1.0          # m, car front -> object kept while trailing: more than the mux's 0.8 m check
    time_gap: float = 1.0         # s, the trail gap grows with the object's speed
    k_gap: float = 0.8            # 1/s, trail speed correction per m of gap error
    clear_s: float = 0.5          # s with no conflict before driving on after a YIELD (requirement: <= 1 s)
    ignore_tol: float = 0.35      # m: the planner ignores detections this close to a moving track

    def __post_init__(self):
        for k in ('corridor_half', 'look_s', 'front_m', 'obj_half', 'gap_min', 'time_gap', 'k_gap', 'ignore_tol'):
            v = getattr(self, k)
            if not (np.isfinite(v) and v > 0):
                raise ValueError('%s must be finite and > 0, got %r' % (k, v))
        if not (np.isfinite(self.clear_s) and 0 <= self.clear_s <= 1.0):
            raise ValueError('clear_s must be in [0, 1] s (requirement: go <= 1 s after the path is clear)')


class MovingLayer:
    """F29: step(t, dets_xy, s_car, d_car, path) once per NEW scan -> dict(action NONE / TRAIL / YIELD, v_limit,
    reason, objects). moving_xy() = positions of moving tracks (for the planner to ignore: it would try to swerve
    around a moving box as if it stood still)."""

    def __init__(self, p=None):
        self.p = p or MovingParams()
        self.tracker = Tracker(self.p.tracker)
        self.vote = ClassVote(self.p.motion)
        self.gate = DisplacementGate(self.p.motion)
        self.yield_until = -np.inf
        self.objects = []
        self.t = None

    def moving_xy(self):
        return np.array([(o['x'], o['y']) for o in self.objects if o['cls'] in (SAME, ONCOMING, CROSSING)],
                        float).reshape(-1, 2)

    def step(self, t, dets_xy, s_car, d_car, path):
        p = self.p
        self.t = t
        tracks = self.tracker.step(t, dets_xy)
        ids = {o['id'] for o in tracks}
        self.vote.forget(ids)
        self.gate.forget(ids)
        L = path.length if path.closed else None
        s_front = s_car + p.front_m
        objs, conflict, v_lim, why = [], None, np.inf, None
        for o in tracks:
            s, d, vs, vd = frenet_velocity(path, o['x'], o['y'], o['vx'], o['vy'])
            cls = self.vote.update(o['id'], self.gate.gate(classify(vs, vd, o['std_vel'], p.motion), o['id'], t,
                                                           o['x'], o['y']), t)
            ds = s - s_front
            if L:
                ds = (ds + L / 2) % L - L / 2                  # signed, nearest way round
            o2 = dict(o, s=float(s), d=float(d), vs=float(vs), vd=float(vd), cls=cls, ds=float(ds))
            objs.append(o2)
            if cls in (CROSSING, ONCOMING):
                tt, ps, pd = predict_sd(path, o['x'], o['y'], o['vx'], o['vy'], p.motion)
                w = corridor_window(tt, ps - p.obj_half, pd, s_front, d_car, p.corridor_half, p.look_s, L)
                if w is not None:
                    conflict = (o['id'], cls, w)
            elif cls == SAME and abs(d - d_car) <= p.corridor_half and 0.0 <= ds <= p.look_s:
                gap = ds - p.obj_half
                v = max(0.0, vs + p.k_gap * (gap - (p.gap_min + p.time_gap * max(vs, 0.0))))
                if v < v_lim:
                    v_lim, why = v, 'trail id %d gap %.2f m' % (o['id'], gap)
        self.objects = objs
        if conflict is not None:
            self.yield_until = t + p.clear_s
            why = 'yield id %d %s in corridor %.1f-%.1f s' % (conflict[0], conflict[1], *conflict[2])
        if t < self.yield_until:
            return dict(action=YIELD, v_limit=0.0, reason=why or 'yield: clear for %.2f s' % (t - self.yield_until
                                                                                               + p.clear_s),
                        objects=objs)
        if np.isfinite(v_lim):
            return dict(action=TRAIL, v_limit=float(v_lim), reason=why, objects=objs)
        return dict(action=NONE, v_limit=np.inf, reason=None, objects=objs)
