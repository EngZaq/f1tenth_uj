#!/usr/bin/env python3
"""Local planner core (M5): candidate paths around obstacles, in the Frenet frame.
NumPy only, no ROS.

A candidate is a sideways offset d(s) from the global route: start at the car's
current offset d0, move smoothly to a target offset d1 over a length L, then hold d1
(and later come back). The shape is a quintic "smoothstep", so the offset, its slope
AND its curvature are continuous: the steering never has to jump.
"""
import numpy as np


def quintic_offset(d0, d1, L, s, slope0=0.0):
    """F10: smooth sideways shift from d0 (at s=0) to d1 (at s=L).

    Default (slope0 = 0): d(s) = d0 + (d1 - d0) * (10u^3 - 15u^4 + 6u^5), u = s / L.
    slope0 = the car's current sideways slope dd/ds (3 Dec): the shift starts with that
    slope, so a path re-planned every cycle CONTINUES the shift already under way.
    With slope 0 at every re-plan, the shift restarted flat each cycle, the target slid
    ahead with the car and the car never reached the offset (Gym run R3a, 3 Dec).
    Boundary conditions: d(0)=d0, d'(0)=slope0, d''(0)=0, d(L)=d1, d'(L)=0, d''(L)=0.
    Returns (d, dd_ds, d2d_ds2) for s (scalar or array). Before 0: d0; after L: d1.
    Peak |d''| = 5.7735 * |d1 - d0| / L^2 when slope0 = 0.
    """
    if L <= 0:
        raise ValueError("L must be > 0")
    s = np.asarray(s, dtype=float)
    u = np.clip(s / L, 0.0, 1.0)
    inside = (s > 0) & (s < L)
    D, P = d1 - d0, slope0 * L
    a3, a4, a5 = 10 * D - 6 * P, -15 * D + 8 * P, 6 * D - 3 * P
    d = d0 + P * u + a3 * u**3 + a4 * u**4 + a5 * u**5
    d1s = np.where(inside, (P + 3 * a3 * u**2 + 4 * a4 * u**3 + 5 * a5 * u**4) / L, 0.0)
    d2s = np.where(inside, (6 * a3 * u + 12 * a4 * u**2 + 20 * a5 * u**3) / L**2, 0.0)
    return d, d1s, d2s


def frenet_slope(path, s0, yaw):
    """Car's sideways slope dd/ds from its heading: tan(yaw - route heading at s0),
    clipped to +/-1 (45 deg) so a car turned across the route cannot blow up a shift."""
    from frenet_core import _frame
    _, _, h, _ = _frame(path, np.asarray([s0], float))
    e = (yaw - float(h[0]) + np.pi) % (2 * np.pi) - np.pi
    return float(np.clip(np.tan(e), -1.0, 1.0))


def min_shift_length(delta_d, kappa_max):
    """Shortest L for which a shift of delta_d stays within curvature kappa_max on a
    straight route: 5.7735 |delta_d| / L^2 <= kappa_max."""
    if kappa_max <= 0:
        raise ValueError("kappa_max must be > 0")
    return float(np.sqrt(5.7735 * abs(delta_d) / kappa_max))


def make_candidates(path, s0, d0, offsets, L, hold, ds=0.1, L_back=None, slope0=0.0):
    """F11: one candidate per target offset, sampled every ds along the route.

    Each candidate, measured from the car at s0 (offset d0):
      [0, L]               shift d0 -> target   (quintic)
      [L, L+hold]          hold target          (pass the obstacle)
      [L+hold, L+hold+Lb]  shift target -> 0    (quintic, back to the route)
    Lb = L_back (default L). offsets: 1-D array of target offsets (m, + = left).
    Returns dict with
      s   (n,)    absolute route s (not wrapped; frenet_core wraps on a closed path)
      d   (k, n)  offset of each candidate,   d1, d2: its first/second derivative
      x, y (k, n) world points (path frame)
      offsets (k,)
    Candidate with target 0 = "stay on / return to the line".
    """
    if L <= 0 or hold < 0 or ds <= 0:
        raise ValueError("need L > 0, hold >= 0, ds > 0")
    Lb = L if L_back is None else L_back
    if Lb <= 0:
        raise ValueError("L_back must be > 0")
    from frenet_core import sd_to_xy
    offsets = np.atleast_1d(np.asarray(offsets, dtype=float))
    total = L + hold + Lb
    u = np.arange(0.0, total + ds / 2, ds)                 # distance ahead of the car
    k, n = offsets.size, u.size
    d = np.empty((k, n)); d1 = np.empty((k, n)); d2 = np.empty((k, n))
    out_ = u <= L + hold
    for j, tgt in enumerate(offsets):                      # loop over a handful of candidates
        a = quintic_offset(d0, tgt, L, u, slope0)
        b = quintic_offset(tgt, 0.0, Lb, u - (L + hold))
        for arr, i in ((d, 0), (d1, 1), (d2, 2)):
            arr[j] = np.where(out_, a[i], b[i])
    s = s0 + u
    x, y = sd_to_xy(path, np.broadcast_to(s, d.shape), d)
    return {"s": s, "d": d, "d1": d1, "d2": d2, "x": np.asarray(x), "y": np.asarray(y),
            "offsets": offsets}


WHEELBASE = 0.33   # m


def kappa_max_from_steer(delta_max, wheelbase=WHEELBASE):
    """Largest curvature (1/m) the car can follow: tan(delta_max) / wheelbase."""
    if not (0 < delta_max < np.pi / 2):
        raise ValueError("delta_max must be in (0, pi/2)")
    return float(np.tan(delta_max) / wheelbase)


def path_curvature(x, y):
    """F12a: signed curvature (1/m, + = turning left) along polylines.

    x, y: (n,) or (k, n) world points, evenly or unevenly spaced (n >= 3).
    kappa = (x' y'' - y' x'') / (x'^2 + y'^2)^1.5 with derivatives over the
    point index (np.gradient); this is parameter-independent, so spacing does not matter.
    """
    x, y = np.atleast_2d(np.asarray(x, float)), np.atleast_2d(np.asarray(y, float))
    if x.shape[-1] < 3:
        raise ValueError("need at least 3 points")
    dx, dy = np.gradient(x, axis=-1), np.gradient(y, axis=-1)
    ddx, ddy = np.gradient(dx, axis=-1), np.gradient(dy, axis=-1)
    den = (dx * dx + dy * dy) ** 1.5
    k = np.where(den > 1e-12, (dx * ddy - dy * ddx) / np.where(den > 1e-12, den, 1.0), 0.0)
    return k if np.ndim(x) > 1 and x.shape[0] > 1 else k[0]


def feasible(cands, kappa_max, margin=0.0, kappa_max_right=None):
    """F12b: which candidates the car can steer.

    A candidate is feasible if its largest |curvature| <= kappa_max * (1 - margin).
    kappa_max_right (11 Dec, car: the locks differ, 0.349 left / 0.315 right): when given, kappa_max is the LEFT
    limit (curvature > 0) and kappa_max_right the right one (curvature < 0).
    Returns (ok (k,) bool, peak (k,) largest |curvature| per candidate).
    """
    if kappa_max <= 0 or (kappa_max_right is not None and kappa_max_right <= 0):
        raise ValueError("kappa_max must be > 0")
    k = np.atleast_2d(path_curvature(cands["x"], cands["y"]))
    peak = np.max(np.abs(k), axis=1)
    if kappa_max_right is None:
        return peak <= kappa_max * (1.0 - margin), peak
    ok = (k.max(axis=1) <= kappa_max * (1.0 - margin)) & (-k.min(axis=1) <= kappa_max_right * (1.0 - margin))
    return ok, peak


def relevant_obstacles(s, d, r, max_abs_d):
    """F13a: keep only obstacles that can be on the track: |d| <= max_abs_d.

    The detector sometimes reports a short piece of wall as an obstacle
    (N2 sim check, 2 Dec: d = -0.78 and -0.63 m, outside the track). Those must not
    make the car swerve. Returns a boolean mask over the obstacles.
    """
    d = np.atleast_1d(np.asarray(d, float))
    return np.abs(d) <= max_abs_d


def collides(cands, obs_x, obs_y, obs_r, half_width=0.155, margin=0.10):
    """F13b: which candidates pass too close to an obstacle.

    A candidate collides if any of its points comes within
    obs_r + half_width + margin of an obstacle centre (car body as a disc of the
    car's half-width around the path; margin for tracking and steering error).
    Distances are in world coordinates (exact, also in corners).
    Returns (hit (k,) bool, clearance (k,) m) where clearance = smallest
    (distance - obs_r - half_width) over the candidate; +inf if there are no obstacles.
    margin may be one value or one per obstacle (plan() lowers it for a box the car is
    already closer to than the margin, so the car is not trapped beside it).
    """
    obs_x = np.atleast_1d(np.asarray(obs_x, float))
    obs_y = np.atleast_1d(np.asarray(obs_y, float))
    obs_r = np.broadcast_to(np.asarray(obs_r, float), obs_x.shape)
    x, y = np.atleast_2d(cands["x"]), np.atleast_2d(cands["y"])
    k = x.shape[0]
    if obs_x.size == 0:
        return np.zeros(k, bool), np.full(k, np.inf)
    dist = np.hypot(x[:, :, None] - obs_x[None, None, :], y[:, :, None] - obs_y[None, None, :])
    gap = dist - obs_r[None, None, :] - half_width                 # (k, n, m) free space
    clearance = gap.min(axis=(1, 2))
    m = np.broadcast_to(np.asarray(margin, float), obs_x.shape)
    hit = (gap < m[None, None, :]).any(axis=(1, 2))
    return hit, clearance


def cost(offsets, last_offset, clearance, w_offset=1.0, w_change=0.5, w_clear=0.5, clear_ref=0.4):
    """F14: cost of each candidate (lower is better).

      w_offset * |target|                  stay near the racing line
    + w_change * |target - last_offset|    keep the previous choice (no zig-zag)
    + w_clear  * max(0, clear_ref - clearance) / clear_ref
                                           prefer room around the obstacle
    clearance: from collides() (inf when there is no obstacle -> no penalty).
    """
    offsets = np.asarray(offsets, float)
    clearance = np.broadcast_to(np.asarray(clearance, float), offsets.shape)
    room = np.where(np.isfinite(clearance), np.maximum(0.0, clear_ref - clearance) / clear_ref, 0.0)
    return w_offset * np.abs(offsets) + w_change * np.abs(offsets - last_offset) + w_clear * room


def select(ok, hit, c):
    """F15a: index of the cheapest candidate that is feasible and collision-free, or None."""
    ok, hit, c = np.asarray(ok, bool), np.asarray(hit, bool), np.asarray(c, float)
    valid = ok & ~hit
    if not valid.any():
        return None
    return int(np.flatnonzero(valid)[np.argmin(c[valid])])


from dataclasses import dataclass, field  # noqa: E402


@dataclass
class PlannerParams:
    offsets: tuple = (-0.6, -0.45, -0.3, -0.15, 0.0, 0.15, 0.3, 0.45, 0.6)   # m
    shift_lengths: tuple = (2.0, 3.0, 4.0)     # m; longer shifts keep big offsets steerable
    hold: float = 1.0                          # m, offset held at least this far past the furthest box ahead
    horizon: float = 6.0                       # m, boxes further ahead do not set the hold yet
    beside: float = 0.5                        # m, box centre at most this far ahead of the rear axle = beside the car
    ds: float = 0.1                            # m sampling
    max_steer: float = 0.4189                  # rad (sim); car value from S0.4
    wheelbase: float = WHEELBASE               # m, sim 0.33; car 0.26 (team vehicle_params)
    feas_margin: float = 0.05                  # keep 5 % steering in reserve
    half_width: float = 0.155                  # m, car half-width
    margin: float = 0.10                       # m, extra clearance
    max_abs_d: float = 0.6                     # m, obstacles beyond this are off the track
    w_offset: float = 1.0
    w_change: float = 0.5
    w_clear: float = 0.5
    w_length: float = 0.05                     # per m of shift length: prefer the quicker shift
    kappa_max_left: float = None               # 1/m; set both (car, 11 Dec): per-side limits replace max_steer
    kappa_max_right: float = None


@dataclass
class PlanResult:
    index: int            # chosen candidate, -1 if none
    offset: float         # target offset of the choice (nan if none)
    L: float              # shift length of the choice (nan if none)
    x: np.ndarray = field(repr=False, default=None)    # chosen path, world
    y: np.ndarray = field(repr=False, default=None)
    s: np.ndarray = field(repr=False, default=None)
    d: np.ndarray = field(repr=False, default=None)
    n_feasible: int = 0
    n_free: int = 0       # feasible and collision-free


def outside_room(s, d, d0, path, left, right, keep_out, tol=0.02):
    """22 Dec: per candidate, does d(s) leave the free lane at ANY point of the candidate itself?
    left / right = free room per path point (map_core.lane_room), keep_out = car half-width + wall margin.
    The race line itself (d = 0) is always allowed, and so is an offset not larger than the car's own one now
    (d0): the car must be able to come back from where it is. -> (N,) bool"""
    ps, per = path.s, path.length if path.closed else None
    q = s % path.length if path.closed else s
    hi = np.maximum(np.maximum(np.interp(q, ps, left, period=per) - keep_out, 0.0), d0) + tol
    lo = np.minimum(np.minimum(keep_out - np.interp(q, ps, right, period=per), 0.0), d0) - tol
    return ((d > hi) | (d < lo)).any(axis=1)


def plan(path, s0, d0, last_offset, obs_s, obs_d, obs_r, p=PlannerParams(), slope0=0.0, room=None):
    """F15b: one planning cycle. Candidates for every (shift length, offset) pair,
    feasibility (F12), obstacles on the track only (F13a), collision (F13b),
    cost (F14), select (F15a). Obstacles are given in Frenet (s, d) + radius.
    slope0 = the car's sideways slope dd/ds now (see frenet_slope), so a shift under way
    continues instead of restarting flat each cycle.
    room = (left, right, keep_out) (22 Dec): walls checked point by point along each candidate; None = off."""
    from frenet_core import sd_to_xy
    obs_s = np.atleast_1d(np.asarray(obs_s, float))
    obs_d = np.atleast_1d(np.asarray(obs_d, float))
    obs_r = np.broadcast_to(np.asarray(obs_r, float), obs_s.shape)
    keep = relevant_obstacles(obs_s, obs_d, obs_r, p.max_abs_d) if obs_s.size else np.zeros(0, bool)
    ox, oy = sd_to_xy(path, obs_s[keep], obs_d[keep]) if keep.any() else (np.zeros(0), np.zeros(0))
    per_side = p.kappa_max_left is not None and p.kappa_max_right is not None
    kmax = p.kappa_max_left if per_side else kappa_max_from_steer(p.max_steer, p.wheelbase)
    kright = p.kappa_max_right if per_side else None
    # Hold the offset until `hold` m past the furthest obstacle ahead (within the horizon).
    # A fixed 1 m hold made every offset candidate shift back right at a box 5 m ahead:
    # all candidates hit, the car stopped and never got closer (offline loop, 3 Dec).
    # Margin per obstacle: for a box BESIDE the car (centre at most `beside` m ahead of
    # the rear axle) that the car is already sideways clear of but inside the margin
    # (tracking error while passing), the margin is lowered to that sideways gap, so
    # paths that keep the gap are accepted. A fixed margin made every path 'collide'
    # and stopped the car beside the box (offline loop, 3 Dec). Boxes ahead keep the
    # full margin (a box straight ahead still stops the car).
    marg = np.full(int(keep.sum()), p.margin)
    if keep.any():
        rel = obs_s[keep] - s0
        if path.closed:
            rel = (rel + path.length / 2) % path.length - path.length / 2
        lat = np.abs(obs_d[keep] - d0) - obs_r[keep] - p.half_width
        beside = (rel <= p.beside) & (lat >= 0)
        marg = np.where(beside, np.clip(lat - 0.01, 0.0, p.margin), p.margin)
        marg = np.where(rel < 0, 0.0, marg)        # centre behind the rear axle: driving on only moves away
    far = None
    if keep.any():
        ahead = obs_s[keep] - s0
        if path.closed:
            ahead = ahead % path.length
        inside = (ahead > 0) & (ahead <= p.horizon)
        if inside.any():
            far = float((ahead[inside] + obs_r[keep][inside]).max())
    best = None
    n_feas = n_free = 0
    for L in p.shift_lengths:                    # loop over 3 lengths, not over points
        hold = p.hold if far is None else max(p.hold, far + p.hold - L)
        c = make_candidates(path, s0, d0, p.offsets, L, hold, p.ds, slope0=slope0)
        ok, _ = feasible(c, kmax, p.feas_margin, kright)
        hit, clr = collides(c, np.atleast_1d(ox), np.atleast_1d(oy), obs_r[keep], p.half_width, marg)
        if room is not None:
            # up to 0.4 m past the box (rear axle clear of it): there the car already steers back to the line,
            # and that return is planned (and wall-checked) again every tick
            m = np.ones(c["s"].size, bool) if far is None else (c["s"] - s0) <= max(far + 0.4, 1.0)
            hit = hit | outside_room(c["s"][m], c["d"][:, m], d0, path, *room)
        cst = cost(c["offsets"], last_offset, clr, p.w_offset, p.w_change, p.w_clear) + p.w_length * L
        n_feas += int(ok.sum())
        n_free += int((ok & ~hit).sum())
        j = select(ok, hit, cst)
        if j is not None and (best is None or cst[j] < best[0]):
            best = (cst[j], j, L, c)
    if best is None:
        return PlanResult(-1, float("nan"), float("nan"), n_feasible=n_feas, n_free=0)
    _, j, L, c = best
    return PlanResult(j, float(c["offsets"][j]), float(L), c["x"][j], c["y"][j], c["s"], c["d"][j],
                      n_feas, n_free)
