#!/usr/bin/env python3
"""Moving-object tracker (M2, task 2.1): constant-velocity Kalman filter per object. NumPy only, no ROS.

Input every scan: object centres from the box detector, in the MAP frame (so the car's own motion is not seen as
object motion), and the scan time. Output: tracks with position, velocity and its uncertainty.

  F20 merge_close(points, dist)            detections closer than `dist` -> one (two legs of a person, a box
                                           split by a silent beam)
  F21 KalmanCV                             state [x, y, vx, vy]; predict(dt) with white-acceleration noise q_a,
                                           update(z) with position noise r
  F22 associate(pred, dets, gate)          gated nearest neighbour, globally greedy by distance
  F23 Tracker.step(t, dets) -> tracks      predict -> merge -> associate -> update / start / drop

Rules (TrackerParams): a track is confirmed after `confirm_hits` updates (one stray detection never makes a
track the car reacts to); a tentative track is dropped at its first miss; a confirmed one after `drop_s` seconds
with no detection (a box hidden for a moment behind another keeps its id).
Accuracy (16 Dec, 150 seeds, detector noise 2 / 4 cm, 30 Hz): a 0.3 m/s object's speed is within 0.05 m/s (95 %)
after 1.0 s, not after 0.5 s (no filter can: 15 points over 0.5 s with 2 cm noise leave ~0.036 m/s of spread);
a still box reads < 0.03 / 0.06 m/s (95 %); a box that stops reads < 0.1 m/s ~0.7 s later. q_accel 0.3 is the
balance: 0.2 is no more accurate and slower to see a stop, 0.5-1.0 react faster but read noisier speeds.
Why constant velocity and not constant acceleration: boxes on a string and walking people change speed slowly;
a CA model doubles the noise of the velocity estimate for the 1.5 s prediction the behaviour layer needs.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class TrackerParams:
    gate_m: float = 0.4            # max distance predicted position -> detection for a match
    merge_m: float = 0.35          # detections closer than this are one object
    q_accel: float = 0.3           # m/s^2, white-acceleration noise of the CV model (tuned 16 Dec, see doc)
    r_pos: float = 0.04            # m, detector position noise (1 sigma)
    p0_vel: float = 1.0            # m/s, initial velocity uncertainty (1 sigma)
    confirm_hits: int = 3          # updates before a track is confirmed
    drop_s: float = 0.5            # s without a detection before a confirmed track is dropped
    max_dt: float = 1.0            # s, a larger gap between steps resets nothing but is clamped for predict

    def __post_init__(self):
        for k in ('gate_m', 'merge_m', 'q_accel', 'r_pos', 'p0_vel', 'drop_s', 'max_dt'):
            v = getattr(self, k)
            if not (np.isfinite(v) and v > 0):
                raise ValueError('%s must be finite and > 0, got %r' % (k, v))
        if int(self.confirm_hits) != self.confirm_hits or self.confirm_hits < 1:
            raise ValueError('confirm_hits must be an integer >= 1, got %r' % (self.confirm_hits,))


def merge_close(points, dist):
    """F20: (N, 2) -> (M, 2), M <= N. Points closer than `dist` (chained) become their centroid. NaN / inf rows are
    dropped first. Order of the result = order of each group's first point."""
    p = np.asarray(points, float).reshape(-1, 2)
    p = p[np.all(np.isfinite(p), axis=1)]
    n = len(p)
    if n <= 1:
        return p.copy()
    d = np.hypot(p[:, None, 0] - p[None, :, 0], p[:, None, 1] - p[None, :, 1])
    group = -np.ones(n, int)
    g = 0
    for i in range(n):                     # union by flood fill: n is a handful of objects, not beams
        if group[i] >= 0:
            continue
        stack = [i]
        group[i] = g
        while stack:
            j = stack.pop()
            for k in np.flatnonzero((d[j] < dist) & (group < 0)):
                group[k] = g
                stack.append(k)
        g += 1
    return np.array([p[group == k].mean(axis=0) for k in range(g)])


class KalmanCV:
    """F21: constant-velocity Kalman filter, state [x, y, vx, vy]."""

    def __init__(self, z, p):
        self.x = np.array([z[0], z[1], 0.0, 0.0], float)
        self.P = np.diag([p.r_pos ** 2, p.r_pos ** 2, p.p0_vel ** 2, p.p0_vel ** 2])
        self.p = p

    def predict(self, dt):
        dt = float(min(max(dt, 0.0), self.p.max_dt))
        if dt == 0.0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = self.p.q_accel ** 2
        G = np.array([[0.5 * dt * dt, 0.0], [0.0, 0.5 * dt * dt], [dt, 0.0], [0.0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + q * (G @ G.T)

    def update(self, z):
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
        R = np.eye(2) * self.p.r_pos ** 2
        y = np.asarray(z, float) - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P
        self.P = 0.5 * (self.P + self.P.T)          # keep it symmetric


def associate(pred, dets, gate):
    """F22: pred (T, 2), dets (D, 2) -> list of (track index, detection index), each used once, every pair closer
    than `gate`; the closest pairs are taken first (greedy global nearest neighbour)."""
    pred = np.asarray(pred, float).reshape(-1, 2)
    dets = np.asarray(dets, float).reshape(-1, 2)
    if len(pred) == 0 or len(dets) == 0:
        return []
    d = np.hypot(pred[:, None, 0] - dets[None, :, 0], pred[:, None, 1] - dets[None, :, 1])
    pairs, used_t, used_d = [], set(), set()
    for flat in np.argsort(d, axis=None):
        i, j = divmod(int(flat), d.shape[1])
        if d[i, j] >= gate:
            break
        if i in used_t or j in used_d:
            continue
        pairs.append((i, j))
        used_t.add(i)
        used_d.add(j)
    return pairs


@dataclass
class Track:
    id: int
    kf: KalmanCV
    t_last: float
    hits: int = 1
    confirmed: bool = False

    def as_dict(self):
        x, y, vx, vy = (float(v) for v in self.kf.x)
        P = self.kf.P
        return dict(id=self.id, x=x, y=y, vx=vx, vy=vy, speed=float(np.hypot(vx, vy)),
                    std_pos=float(np.sqrt(max(P[0, 0], P[1, 1]))), std_vel=float(np.sqrt(max(P[2, 2], P[3, 3]))),
                    hits=self.hits, confirmed=self.confirmed, t_last=self.t_last)


@dataclass
class Tracker:
    """F23: Tracker().step(t, detections_map_frame) -> list of track dicts (confirmed ones only by default)."""
    p: TrackerParams = field(default_factory=TrackerParams)
    tracks: list = field(default_factory=list)
    t: float = None
    next_id: int = 1

    def step(self, t, dets, all_tracks=False):
        t = float(t)
        if not np.isfinite(t):
            raise ValueError('t must be finite')
        if self.t is not None and t < self.t:
            raise ValueError('time went back: %.3f < %.3f' % (t, self.t))
        dt = 0.0 if self.t is None else t - self.t
        self.t = t
        for tr in self.tracks:
            tr.kf.predict(dt)
        z = merge_close(dets, self.p.merge_m)
        pairs = associate([tr.kf.x[:2] for tr in self.tracks], z, self.p.gate_m)
        hit_t = {i for i, _ in pairs}
        hit_d = {j for _, j in pairs}
        for i, j in pairs:
            tr = self.tracks[i]
            tr.kf.update(z[j])
            tr.hits += 1
            tr.t_last = t
            tr.confirmed = tr.confirmed or tr.hits >= self.p.confirm_hits
        keep = []
        for i, tr in enumerate(self.tracks):
            if i in hit_t:
                keep.append(tr)
            elif tr.confirmed and t - tr.t_last <= self.p.drop_s:
                keep.append(tr)                       # missed, kept on its prediction
        for j in range(len(z)):
            if j not in hit_d:
                keep.append(Track(self.next_id, KalmanCV(z[j], self.p), t,
                                  confirmed=self.p.confirm_hits <= 1))
                self.next_id += 1
        self.tracks = keep
        return [tr.as_dict() for tr in self.tracks if all_tracks or tr.confirmed]
