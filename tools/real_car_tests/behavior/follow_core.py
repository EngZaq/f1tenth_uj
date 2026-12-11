#!/usr/bin/env python3
"""Path following for the local planner (M5, N3). NumPy only, no ROS.

F17 pure_pursuit     steering that follows a path (the local path, changes every cycle)
F18 confirm_obstacles keep only obstacles seen in two messages in a row
F19 speed_command    speed from the route speed, a cap, and a lower cap while avoiding
Decision 007: our node follows /local_path itself, because the team's Pure Pursuit
reads a fixed waypoint file. Same algorithm and lookahead as the team's (0.8 m).
"""
import numpy as np


def pure_pursuit(x, y, yaw, path_x, path_y, lookahead, wheelbase, max_steer):
    """F17: steering angle (rad, + = left) to follow the path, and the target index.

    Pose (x, y, yaw) is the rear-axle point in the path's frame. Target = the first
    path point, at or after the point nearest to the car, that is at least
    `lookahead` m away; if none is, the last point. In the car frame the target is
    at (xc, yc); the arc through it has curvature 2*yc/ld^2, so
    steer = atan(wheelbase * 2*yc / ld^2), clamped to +/-max_steer.
    Returns (0.0, -1) for an empty path.
    """
    if lookahead <= 0 or wheelbase <= 0 or max_steer <= 0:
        raise ValueError("lookahead, wheelbase and max_steer must be > 0")
    px, py = np.asarray(path_x, float), np.asarray(path_y, float)
    if px.size == 0:
        return 0.0, -1
    dx, dy = px - x, py - y
    dist = np.hypot(dx, dy)
    near = int(np.argmin(dist))
    far = np.flatnonzero(dist[near:] >= lookahead)
    i = near + int(far[0]) if far.size else px.size - 1
    c, s = np.cos(yaw), np.sin(yaw)
    xc = c * dx[i] + s * dy[i]
    yc = -s * dx[i] + c * dy[i]
    ld2 = xc * xc + yc * yc
    if ld2 < 1e-9:
        return 0.0, i
    steer = np.arctan(wheelbase * 2.0 * yc / ld2)
    return float(np.clip(steer, -max_steer, max_steer)), i


def confirm_obstacles(prev_x, prev_y, cur_x, cur_y, tol):
    """F18: mask of current obstacles that have a previous-message obstacle within
    `tol` m (same frame). One stray detection in one scan never makes the car swerve."""
    cx, cy = np.atleast_1d(np.asarray(cur_x, float)), np.atleast_1d(np.asarray(cur_y, float))
    pxx, pyy = np.atleast_1d(np.asarray(prev_x, float)), np.atleast_1d(np.asarray(prev_y, float))
    if cx.size == 0 or pxx.size == 0:
        return np.zeros(cx.size, bool)
    d = np.hypot(cx[:, None] - pxx[None, :], cy[:, None] - pyy[None, :])
    return d.min(axis=1) <= tol


def speed_command(v_path, v_max, avoiding, v_avoid):
    """F19: forward speed (m/s).

    v_path: route speed at the car (nan or <= 0 = none in the file -> v_max).
    Result = min(v_path, v_max), and also <= v_avoid while the car is off the line.
    """
    if v_max < 0 or v_avoid < 0:
        raise ValueError("speeds must be >= 0")
    v = v_max if (v_path is None or not np.isfinite(v_path) or v_path <= 0) else min(float(v_path), v_max)
    if avoiding:
        v = min(v, v_avoid)
    return float(v)


def remember_obstacles(mem, new_x, new_y, new_r, t, keep, tol):
    """F20: obstacle memory in the map frame.

    mem: (x, y, r, t_seen) arrays of remembered obstacles. A new (confirmed) obstacle
    within `tol` m of a remembered one replaces it (fresh position and time); other new
    ones are added; remembered ones not seen again are kept while t - t_seen <= keep.
    Why: in the Gym the detector lost the box for ~1.5 s in a corner; the planner went
    back to the line and met the box again 0.6 m ahead -> STOP BLOCKED (run R3a, 3 Dec).
    Returns the new memory (x, y, r, t_seen).
    """
    mx, my, mr, mt = (np.atleast_1d(np.asarray(a, float)) for a in mem)
    nx, ny, nr = (np.atleast_1d(np.asarray(a, float)) for a in (new_x, new_y, new_r))
    if mx.size and nx.size:
        seen = (np.hypot(mx[:, None] - nx[None, :], my[:, None] - ny[None, :]) <= tol).any(axis=1)
    else:
        seen = np.zeros(mx.size, bool)
    old = (~seen) & (t - mt <= keep)
    return (np.concatenate([mx[old], nx]), np.concatenate([my[old], ny]),
            np.concatenate([mr[old], nr]), np.concatenate([mt[old], np.full(nx.size, float(t))]))


EMPTY_MEMORY = (np.zeros(0), np.zeros(0), np.zeros(0), np.zeros(0))


def stitch_start(prev_s, prev_d, s0, d0_car, slope_car, length, closed, tol):
    """F21: where the next plan starts (d, slope, stitched?).

    If the car is within `tol` m (sideways) of the previous plan at its current s, the
    new plan starts ON the previous plan (its d and slope there), not at the car. The
    shift then builds up across cycles even when the car lags behind its path in a
    corner. Starting at the car every cycle left the car at d = 0.05 while +0.30 was
    planned, and stopped it blocked before two boxes every lap (Gym full stack, 4 Dec).
    Farther than `tol` from the plan (or no plan, or s outside it): start at the car.
    prev_s is the previous plan's (unwrapped) s; s0 is in [0, length) on a closed route.
    """
    ps, pd = np.asarray(prev_s, float), np.asarray(prev_d, float)
    if ps is None or ps.size < 2:
        return float(d0_car), float(slope_car), False
    s = s0
    if closed:                                   # bring s0 next to the previous plan
        s = ps[0] + (s0 - ps[0]) % length
    if not (ps[0] <= s <= ps[-1]):
        return float(d0_car), float(slope_car), False
    d_plan = float(np.interp(s, ps, pd))
    if abs(d0_car - d_plan) > tol:
        return float(d0_car), float(slope_car), False
    slope = float(np.interp(s, ps, np.gradient(pd, ps)))
    return d_plan, slope, True
