"""The way around a box in the MIDDLE of the line (23 Dec): search over the whole sideways path. NumPy, no ROS.

Why: local_planner_core offers one shape only: shift NOW over 2 / 3 / 4 m, hold one offset, come back. In the
closed-loop check (22 Dec map) that never passed a 0.30 m box standing on the line:
  - it cannot wait: with a bend before the box, the shift starts in the bend and needs too much steering;
  - it holds one offset from the start to the box, also through a narrow spot on the way there;
  - the return falls in the next bend, and then the whole candidate is refused, or no return is found after the box.
Here the sideways position d is free at every 0.25 m of the next 6 m. Dynamic programming over (d, slope) finds the
cheapest path that
  - stays margin away from every box and keep_out away from the walls (the line itself is always allowed),
  - needs no more steering than the car has, up to 0.4 m past the last box (after that: as little as possible; it is
    planned again every tick),
  - is close to the line, changes direction gently, and stays near the plan of the tick before (no left/right flips).
Same input and output as local_planner_core.plan, so the follower, the speed cap, the FSM and the guard are unchanged.
"""
from dataclasses import dataclass
import math

import numpy as np

from frenet_core import sd_to_xy
from local_planner_core import PlanResult
from off_map_core import wall_distance


@dataclass
class SwerveParams:
    horizon: float = 6.0        # m of path planned
    ds: float = 0.25            # m between stations
    dq: float = 0.0667          # slope step (dd/ds); d moves in steps of ds * dq = 1.7 cm
    q_max: float = 0.6          # largest slope (31 deg to the line)
    u: tuple = (-6, -4, -2, -1, 0, 1, 2, 4, 6)      # slope change per station, in dq
    d_max: float = 1.3          # m
    past: float = 0.4           # m past the last box: steering and walls are hard limits up to there
    clear_ref: float = 0.35     # m beside a box / wall_ref from a wall: less room than this costs
    wall_ref: float = 0.40
    w_d: float = 0.15           # per station and m off the line
    w_box: float = 1.0          # per station, times (missing room / clear_ref)^2
    w_wall: float = 0.6
    w_tight: float = 1.0        # per station, between margin_min and margin
    w_k: float = 0.10           # per station, times (curvature of the car's path)^2
    w_u: float = 0.10           # per station, times (d'')^2
    w_keep: float = 0.25        # per station and m away from the plan of the tick before
    w_soft: float = 20.0        # steering beyond the limit after `past`


class WallDist:
    """distance (m, up to reach) from map points to the nearest wall cell"""
    def __init__(self, grid, reach=0.6):
        self.g, self.D = grid, wall_distance(grid, reach)

    def __call__(self, x, y):
        g = self.g
        i = np.clip(np.floor((y - g.oy) / g.res).astype(int), 0, self.D.shape[0] - 1)
        j = np.clip(np.floor((x - g.ox) / g.res).astype(int), 0, self.D.shape[1] - 1)
        return self.D[i, j]


def line_curvature(path):
    """signed curvature of the line at its points, averaged over about 0.3 m"""
    if path.closed:
        dh = (np.roll(path.h, -1) - np.roll(path.h, 1) + np.pi) % (2 * np.pi) - np.pi
        k = dh / np.maximum((np.roll(path.s, -1) - np.roll(path.s, 1)) % path.length, 1e-6)
    else:
        k = np.gradient(path.h, path.s)
    n = max(1, int(round(0.3 / max(path.length / path.s.size, 1e-6)))) | 1
    ext = np.concatenate([k[-n:], k, k[:n]]) if path.closed else np.pad(k, n, mode='edge')
    return np.convolve(ext, np.ones(n) / n, mode='same')[n:-n]


def swerve(path, kappa, s0, d0, slope0, obs_s, obs_d, obs_r, half_width, margin, room, keep_out, k_left, k_right,
           wall_dist=None, prev=None, p=SwerveParams(), margin_min=None):
    """-> (PlanResult, reason). obs_* in the path frame; room = (left, right) per path point; wall_dist(x, y) -> m to
    the nearest wall (optional, exact in corners); prev = (s, d) of the last plan or None. index 0 = found, -1 = none.
    margin_min (< margin): a swerve already under way may be finished with this much room; less than margin costs."""
    none = PlanResult(-1, float('nan'), float('nan'))
    N = int(round(p.horizon / p.ds)) + 1
    s = s0 + p.ds * np.arange(N)
    per = path.length if path.closed else None
    q = s % path.length if path.closed else np.clip(s, 0, path.length)
    left, right, kr = (np.interp(q, path.s, w, period=per) for w in (room[0], room[1], kappa))
    dd = p.ds * p.dq                                                  # d grid: a slope step moves d by one cell
    J = int(p.d_max / dd)
    # d grid with the car on it, only as wide as the lane allows somewhere in the horizon
    lo_ = min(float((keep_out - right).min()), 0.0, d0) - 0.02 - dd
    hi_ = max(float((left - keep_out).max()), 0.0, d0) + 0.02 + dd
    j0, j1 = max(-J, int(math.floor((lo_ - d0) / dd))), min(J, int(math.ceil((hi_ - d0) / dd)))
    d = d0 + dd * np.arange(j0, j1 + 1)
    M = int(round(p.q_max / p.dq))
    slopes = p.dq * np.arange(-M, M + 1)
    X, Y = sd_to_xy(path, np.broadcast_to(s[:, None], (N, d.size)), np.broadcast_to(d, (N, d.size)))
    # --- boxes: only those that can be reached in this horizon
    far = None
    clr = np.full((N, d.size), np.inf)
    hit = np.zeros((N, d.size), bool)
    tight = np.zeros((N, d.size))
    hard = margin if margin_min is None else min(margin, margin_min)
    if np.size(obs_s):
        rel = np.asarray(obs_s, float) - s0
        if path.closed:
            rel = (rel + path.length / 2) % path.length - path.length / 2
        r = np.broadcast_to(np.asarray(obs_r, float), rel.shape)
        k = (rel > -0.6) & (rel < p.horizon + 0.5)
        ox, oy = sd_to_xy(path, np.asarray(obs_s)[k], np.asarray(obs_d)[k])
        for x_, y_, r_, e, od in zip(np.atleast_1d(ox), np.atleast_1d(oy), r[k], rel[k], np.asarray(obs_d)[k]):
            c = np.hypot(X - x_, Y - y_) - r_ - half_width
            lat = abs(od - d0) - r_ - half_width
            m = hard
            if e < 0:
                m = 0.0                                               # behind the rear axle: driving on moves away
            elif e <= 0.5 and lat >= 0:
                m = min(hard, max(0.0, lat - 0.01))                 # beside: the gap the car has now is enough
            hit |= c < m
            if hard < margin and e > 0:
                tight = np.maximum(tight, np.clip((margin - c) / (margin - hard), 0, 1))
            clr = np.minimum(clr, c)
            if e > 0:
                far = max(far or 0.0, e + r_)
    n_hard = N if far is None else min(N, int(math.ceil((far + p.past) / p.ds)) + 1)
    if far is None:
        n_hard = min(N, 3)
    # --- walls: as local_planner_core.outside_room (the line and offsets up to the car's own are always allowed)
    hi = np.maximum(np.maximum(left - keep_out, 0.0), d0) + 0.02
    lo = np.minimum(np.minimum(keep_out - right, 0.0), d0) - 0.02
    out = (d[None] > hi[:, None]) | (d[None] < lo[:, None])
    gap = np.minimum(left[:, None] - d[None], right[:, None] + d[None])
    if wall_dist is not None:
        gap = np.minimum(gap, wall_dist(X, Y))
        off = np.abs(d) > max(0.05, abs(d0)) + 1e-9
        out |= (gap < keep_out - 0.02) & off[None]
    bad = hit | out
    cost = p.w_d * np.abs(d)[None] + p.w_wall * np.clip(1 - (gap - half_width) / (p.wall_ref - half_width), 0, 1) ** 2 \
        + p.w_box * np.clip(1 - np.where(np.isfinite(clr), clr, 9.0) / p.clear_ref, 0, 1) ** 2
    cost = cost + p.w_tight * tight
    if prev is not None and np.size(prev[0]) > 2:
        ps = prev[0][0] + (s0 - prev[0][0]) % path.length if path.closed else s0
        dp = np.interp(ps + p.ds * np.arange(N), prev[0], prev[1], right=np.nan)
        w = np.isfinite(dp)
        cost[w] += p.w_keep * np.abs(d[None] - dp[w, None])
    cost = np.where(bad, np.inf, cost).astype(np.float32)
    # --- search: V[slope, d]; one spare row / column of inf catches everything outside the grid
    S, D, U = slopes.size, d.size, np.asarray(p.u)
    V = np.full((S + 1, D + 1), np.inf, np.float32)
    V[int(np.clip(round(slope0 / p.dq), -M, M)) + M, -j0] = 0.0
    back = np.zeros((N, S, D), np.int8)
    den = np.maximum(1.0 - kr[:, None] * d[None], 0.15)               # <= 0.15: past the centre of the bend
    d2 = U * p.dq / p.ds
    k = (d2[:, None, None] + (kr[:, None] * den)[None]) / (den ** 2)[None]        # (U, N, D) curvature of the car's path
    over = np.maximum(np.maximum(k - k_left, -k - k_right), 0.0)
    pen = p.w_k * k * k + p.w_u * (d2 ** 2)[:, None, None]
    lim = np.where((np.arange(N)[None, :, None] < n_hard - 1) & (U != 0)[:, None, None], np.inf, p.w_soft * over * over + pen)
    pen = np.where(over > 0, lim, pen).astype(np.float32)
    src = np.arange(S)[None] - U[:, None]                             # slope row before the change u
    src = np.where((src >= 0) & (src < S), src, S)
    row = np.arange(S)[:, None]
    col = np.arange(D)[None] - np.arange(-M, M + 1)[:, None]          # d cell before the step
    col = np.where((col >= 0) & (col < D), col, D)
    B = np.full((S, D + 1), np.inf, np.float32)
    for i in range(1, N):
        W = V[src, :D] + pen[:, i - 1][:, None, :]                    # (U, S, D)
        b = W.argmin(axis=0)
        B[:, :D] = W.min(axis=0)
        back[i] = np.take_along_axis(b, np.minimum(col, D - 1), 1)
        V[:S, :D] = B[row, col] + cost[i][None]
        if not np.isfinite(V).any():
            return none, 'NO_WAY_%.1f' % (i * p.ds)
    V = V[:S, :D]
    V = V + (2.0 * np.abs(d)[None] * p.w_d + 0.5 * np.abs(slopes)[:, None]).astype(np.float32)
    a, j = np.unravel_index(int(np.argmin(V)), V.shape)
    out_d = np.zeros(N)
    for i in range(N - 1, 0, -1):
        out_d[i] = d[j]
        u = int(U[back[i, a, j]])
        j -= a - M
        a -= u
    out_d[0] = d0
    # 0.1 m points for the follower, corners rounded (the slope changes at the stations)
    sf = np.arange(0.0, p.horizon + 0.05, 0.1)
    kn = np.concatenate([[0.0], p.ds * (np.arange(N - 1) + 0.5), [p.ds * (N - 1)]])
    sl = np.diff(out_d) / p.ds
    slk = np.concatenate([[slope0], sl, [sl[-1]]])
    slf = np.interp(sf, kn, slk)
    df = d0 + np.concatenate([[0.0], np.cumsum((slf[1:] + slf[:-1]) / 2 * 0.1)])
    e = np.interp(sf, p.ds * np.arange(N), out_d) - df                # what the rounding moved: put back smoothly
    df = df + np.convolve(np.pad(e, 4, mode='edge'), np.ones(9) / 9, mode='valid') * np.clip(sf / 0.5, 0, 1)
    x, y = sd_to_xy(path, s0 + sf, df)
    top = float(df[np.argmax(np.abs(df))])
    return PlanResult(0, top if abs(top) > 0.05 else 0.0, p.horizon, np.asarray(x), np.asarray(y), s0 + sf, df, 1, 1), None


def self_test():
    from frenet_core import _build
    n = 200                                                           # straight 10 m, then a left bend of 1 m radius
    x = np.linspace(0, 10, n)
    b = np.linspace(0, np.pi, 63)[1:]
    path = _build(np.r_[x, 10 + np.sin(b)], np.r_[0 * x, 1 - np.cos(b)], np.full(n + 62, np.nan), False)
    kap = line_curvature(path)
    assert abs(kap[60]) < 1e-6 and abs(kap[n + 30] - 1.0) < 0.05, kap[n + 30]
    wide, KO, H = np.full(path.s.size, 0.9), 0.22, 0.125

    def go(s0, d0, boxes, room=wide, slope=0.0, **k):
        o = np.array(boxes, float).reshape(-1, 3)
        return swerve(path, kap, s0, d0, slope, o[:, 0], o[:, 1], o[:, 2], H, 0.13, (room, room), KO, 1.2, 1.1, **k)

    def gap(r, s, w):
        return float(np.min(np.hypot(r.s - s, r.d))) - w - H
    r, why = go(4.0, 0.0, [])
    assert r.index == 0 and np.abs(r.d).max() < 0.02 and r.offset == 0.0, 'no box: the line'
    r, why = go(4.0, 0.0, [(7.0, 0.0, 0.2)])
    assert r.index == 0 and gap(r, 7.0, 0.2) > 0.10 and abs(r.d[-1]) < 0.1, (why, r.d)
    assert np.abs(r.d).max() < 0.9 - KO + 0.03, 'inside the lane'
    k = np.gradient(np.gradient(r.d, 0.1), 0.1)
    assert np.abs(k[2:-2]).max() < 1.5, np.abs(k).max()
    r, why = go(6.6, 0.0, [(9.6, 0.0, 0.2)])                          # the return falls in the bend
    assert r.index == 0 and gap(r, 9.6, 0.2) > 0.10, why
    assert go(4.0, 0.0, [(7.0, 0.0, 0.2)], np.full(path.s.size, 0.55))[0].index == -1, 'no room: none'
    assert go(4.0, 0.0, [(7.0, -0.6, 0.35), (7.0, 0.0, 0.35), (7.0, 0.6, 0.35)])[0].index == -1, 'lane blocked: none'
    assert go(6.2, 0.0, [(7.0, 0.0, 0.2)])[0].index == -1, 'too close to swerve: none'
    q = (6.35, 0.20, [(7.0, 0.0, 0.2)])                               # late: the car is behind its plan
    a, b_ = go(*q)[0].index, go(*q, margin_min=0.03)[0].index
    assert (a, b_) == (-1, 0), ('a swerve under way may be finished with the small margin', a, b_)
    print('PASS swerve_core: no box = the line; box on the line passed inside the lane and the steering limit; return in '
          'a bend; no room / lane blocked / too close = none; a started swerve can be finished')


if __name__ == '__main__':
    self_test()
