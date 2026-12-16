#!/usr/bin/env python3
"""Frenet frame along a path (M4). NumPy only, no ROS.

s = distance along the path (m), d = sideways offset (m, + = LEFT of the driving direction).

The path is a polyline (the team route: 0.1 m spacing). Positions are interpolated
linearly between points, but the heading is interpolated SMOOTHLY (linear in s between
vertex headings). So the sideways direction n(s) turns continuously around corners and
    sd_to_xy(xy_to_sd(p)) == p   exactly (Newton tolerance)
for |d| below the local corner radius (0.92 m on the team route; we need +-0.6 m).
With plain segment normals every point on the outside of a corner would map to the
same corner point, and the round trip would fail by several cm.
"""
from dataclasses import dataclass
from pathlib import Path as _P

import numpy as np


@dataclass
class Path:
    x: np.ndarray        # (n,) m
    y: np.ndarray        # (n,) m
    s: np.ndarray        # (n,) m, s[0] = 0, increasing
    speed: np.ndarray    # (n,) m/s (nan if the file has none)
    h: np.ndarray        # (n,) rad, vertex heading (unwrapped, smooth)
    length: float        # m, total length (incl. the closing segment if closed)
    closed: bool


def _wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def _build(x, y, speed, closed=None):
    x, y = np.asarray(x, float), np.asarray(y, float)
    if x.size < 2:
        raise ValueError("path needs at least 2 points")
    seg = np.hypot(np.diff(x), np.diff(y))
    if np.any(seg <= 0):
        raise ValueError("path has repeated points")
    gap = float(np.hypot(x[-1] - x[0], y[-1] - y[0]))
    if closed is None:
        closed = gap < 2.0 * float(np.median(seg))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    length = float(s[-1] + (gap if closed else 0.0))
    # segment headings (incl. closing segment if closed), vertex heading = bisector
    xe = np.append(x, x[0]) if closed else x
    ye = np.append(y, y[0]) if closed else y
    th = np.unwrap(np.arctan2(np.diff(ye), np.diff(xe)))
    if closed:
        # vertex i: incoming segment i-1 (vertex 0: the closing segment), outgoing segment i
        prev = np.concatenate([[th[0] - _wrap(th[0] - th[-1])], th[:-1]])
        h = prev + _wrap(th - prev) / 2.0
    else:
        h = np.empty(x.size)
        h[0], h[-1] = th[0], th[-1]
        h[1:-1] = th[:-1] + _wrap(th[1:] - th[:-1]) / 2.0
    h = np.unwrap(h)
    return Path(x, y, s, np.asarray(speed, float), h, length, bool(closed))


def load_path(csv_file, speed_csv=None):
    """F7: load a path.

    Team route format (';', '#' comments): s;x;y;psi;kappa;vx;ax  -> speed = vx.
    Centerline format (',' with header x_m,y_m,...)                -> speed = nan.
    Team race path (car, race_path.py, header x,y,yaw,s,curvature)   -> speed = nan, always
        closed (the first point is not repeated), F7c 9 Dec.
    speed_csv (optional): team speed profile with column planned_speed_mps, one row
    per path point; replaces the speed. Closed if the last point is within two
    spacings of the first.
    """
    f = _P(csv_file).expanduser()
    if not f.is_file():
        raise FileNotFoundError(str(f))
    text = f.read_text()
    first = next(line for line in text.splitlines() if line.strip() and not line.startswith('#'))
    closed = None
    if ';' in first:
        a = np.loadtxt(f, delimiter=';', comments='#', ndmin=2)
        x, y, speed = a[:, 1], a[:, 2], a[:, 5]
    else:
        a = np.genfromtxt(f, delimiter=',', names=True)
        cols = a.dtype.names or ()
        if 'x_m' in cols:
            x, y = a['x_m'], a['y_m']
        elif {'x', 'y', 'yaw', 's', 'curvature'} <= set(cols):          # team race_path.py (F7c)
            x, y = np.atleast_1d(a['x']), np.atleast_1d(a['y'])
            if not (np.isfinite(x).all() and np.isfinite(y).all()):
                raise ValueError(f"{f.name}: non-finite x / y in a race_path file")
            closed = True
        else:
            raise ValueError(f"{f.name}: unknown path format, columns {cols}")
        speed = np.full(x.size, np.nan)
    if speed_csv is not None:
        sp = np.genfromtxt(_P(speed_csv).expanduser(), delimiter=',', names=True)['planned_speed_mps']
        if sp.size != x.size:
            raise ValueError(f"speed profile has {sp.size} rows, path has {x.size} points")
        speed = sp
    return _build(x, y, speed, closed)


def _frame(path, s):
    """Position c(s), heading h(s) for s (array), wrapped (closed) or clipped (open)."""
    s = np.asarray(s, float)
    n = path.x.size
    if path.closed:
        s = np.mod(s, path.length)
        X, Y = np.append(path.x, path.x[0]), np.append(path.y, path.y[0])
        # closing vertex = vertex 0 again, heading continued (unwrapped) from the last vertex
        H = np.append(path.h, path.h[-1] + _wrap(path.h[0] - path.h[-1]))
        S = np.append(path.s, path.length)
    else:
        s = np.clip(s, 0.0, path.length)
        X, Y, H, S = path.x, path.y, path.h, path.s
    i = np.clip(np.searchsorted(S, s, side='right') - 1, 0, len(S) - 2)
    t = (s - S[i]) / (S[i + 1] - S[i])
    cx = X[i] + t * (X[i + 1] - X[i])
    cy = Y[i] + t * (Y[i + 1] - Y[i])
    h = H[i] + t * (H[i + 1] - H[i])
    return cx, cy, h, s


def sd_to_xy(path, s, d):
    """F9: world point of Frenet coordinates (s, d). Arrays or scalars."""
    cx, cy, h, _ = _frame(path, s)
    d = np.asarray(d, float)
    return cx - d * np.sin(h), cy + d * np.cos(h)


def xy_to_sd(path, x, y, iters=8):
    """F8: Frenet coordinates (s, d) of world points. Arrays or scalars.

    Start: projection onto the nearest polyline segment. Then Newton on
    g(s) = (p - c(s)) . t(s) = 0, so that p = c(s) + d n(s) exactly.
    Open paths: s is clipped to [0, length] (points beyond the ends get the end s).
    """
    px, py = np.atleast_1d(np.asarray(x, float)), np.atleast_1d(np.asarray(y, float))
    X, Y, S = path.x, path.y, path.s
    if path.closed:
        X, Y, S = np.append(X, X[0]), np.append(Y, Y[0]), np.append(S, path.length)
    ax, ay = X[:-1], Y[:-1]
    bx, by = X[1:] - ax, Y[1:] - ay
    L2 = bx * bx + by * by
    rx, ry = px[:, None] - ax[None, :], py[:, None] - ay[None, :]       # (m, segments)
    t = np.clip((rx * bx + ry * by) / L2, 0.0, 1.0)
    dist2 = (rx - t * bx) ** 2 + (ry - t * by) ** 2
    k = np.argmin(dist2, axis=1)
    rows = np.arange(px.size)
    s = S[:-1][k] + t[rows, k] * np.sqrt(L2[k])
    for _ in range(iters):
        cx, cy, h, s = _frame(path, s)
        g = (px - cx) * np.cos(h) + (py - cy) * np.sin(h)
        eps = 1e-4
        cx2, cy2, h2, _ = _frame(path, s + eps)
        g2 = (px - cx2) * np.cos(h2) + (py - cy2) * np.sin(h2)
        dg = (g2 - g) / eps
        ok = np.abs(dg) > 1e-9
        step = np.where(ok, -g / np.where(ok, dg, 1.0), 0.0)
        s = s + np.clip(step, -0.2, 0.2)
        if np.max(np.abs(step)) < 1e-7:
            break
    cx, cy, h, s = _frame(path, s)
    d = -(px - cx) * np.sin(h) + (py - cy) * np.cos(h)
    if np.ndim(x) == 0 and np.ndim(y) == 0:
        return float(s[0]), float(d[0])
    return s, d


def transform_2d(x, y, tx, ty, yaw):
    """Point(s) in a child frame -> parent frame, for a 2D transform (tx, ty, yaw)
    of the child in the parent (e.g. laser -> map from TF). Arrays or scalars."""
    c, sn = np.cos(yaw), np.sin(yaw)
    x, y = np.asarray(x, float), np.asarray(y, float)
    return tx + c * x - sn * y, ty + sn * x + c * y


def yaw_from_quaternion(qx, qy, qz, qw):
    """Yaw (rad) of a quaternion; roll and pitch are ignored (planar car)."""
    return float(np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
