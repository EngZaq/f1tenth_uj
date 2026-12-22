"""Saved-map helpers for the planner on the car (11 Dec). NumPy, no ROS.

Two uses of the team's saved map (map_clean.yaml / .pgm, the map AMCL localises on):
  1. map filter (on_map_wall): a detected "box" whose centre is within its radius + tol of an occupied map cell is
     a piece of a known wall, not an obstacle. On the real bags 40-56 % of scans had such false boxes (pipe wall
     seen at a glancing angle, wall corners; results/detector-real-bags.md). A real box placed in the lane is far
     from the walls and stays.
  2. lane room (lane_room): for every point of the racing line, the free distance to the first wall cell on its
     left and on its right, along the line's normal. The planner limits its sideways offsets per side with it
     (Moatasem, 11 Dec: the line is up to 0.69 m off the lane centre, so one lane width for both sides is wrong).
"""
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np


@dataclass
class OccGrid:
    occ: np.ndarray       # (rows, cols) bool, row 0 = lowest y (map origin)
    res: float            # m per cell
    ox: float             # m, map origin x (cell (0, 0) corner)
    oy: float             # m, map origin y

    def cells(self, x, y):
        ci = np.floor((np.asarray(x, float) - self.ox) / self.res).astype(int)
        ri = np.floor((np.asarray(y, float) - self.oy) / self.res).astype(int)
        return ri, ci

    def occupied(self, x, y):
        """occupied cell at the points (outside the map = not occupied)"""
        ri, ci = self.cells(x, y)
        ok = (ri >= 0) & (ci >= 0) & (ri < self.occ.shape[0]) & (ci < self.occ.shape[1])
        out = np.zeros(np.shape(ri), bool)
        out[ok] = self.occ[ri[ok], ci[ok]]
        return out


def _read_pgm(fn):
    raw = Path(fn).read_bytes()
    parts, i = [], 0
    while len(parts) < 4:                         # P5 header: magic, width, height, maxval (comments allowed)
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while raw[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        parts.append(raw[i:j])
        i = j
    if parts[0] != b'P5' or int(parts[3]) > 255:
        raise ValueError('%s: only 8-bit binary PGM (P5) maps are supported' % fn)
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(raw[i + 1:i + 1 + w * h], np.uint8).reshape(h, w)


def load_map(yaml_file):
    """map_server YAML (+ its PGM) -> OccGrid. Occupied = occupancy probability > occupied_thresh."""
    meta = {}
    for line in Path(yaml_file).read_text().splitlines():
        if ':' in line and not line.lstrip().startswith('#'):
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    img = _read_pgm(Path(yaml_file).with_name(meta['image']))
    p = img / 255.0 if meta.get('negate', '0') in ('1', 'true', 'True') else (255 - img) / 255.0
    occ = p > float(meta.get('occupied_thresh', 0.65))
    org = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    return OccGrid(occ[::-1].copy(), float(meta['resolution']), org[0], org[1])


def on_map_wall(grid, x, y, r, tol=0.10):
    """-> bool per box: an occupied map cell lies within r + tol of the box centre (x, y).
    Checked on a ring of sample points every half cell out to r + tol (the cell under each point)."""
    x, y, r = (np.atleast_1d(np.asarray(v, float)) for v in (x, y, r))
    out = np.zeros(x.size, bool)
    for k in range(x.size):
        rmax = float(r[k]) + tol
        rr = np.arange(0.0, rmax + 1e-9, grid.res / 2.0)
        n = 24
        a = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
        px = x[k] + np.outer(rr, np.cos(a)).ravel()
        py = y[k] + np.outer(rr, np.sin(a)).ravel()
        out[k] = bool(grid.occupied(px, py).any())
    return out


def lane_room(grid, path, max_r=2.5):
    """-> (left, right) arrays, one value per path point: free distance (m) from the line point to the first
    occupied cell along the left / right normal (max_r if none within max_r)."""
    rs = np.arange(grid.res / 2.0, max_r + 1e-9, grid.res / 2.0)
    nx, ny = -np.sin(path.h), np.cos(path.h)                 # left normal
    out = []
    for sign in (1.0, -1.0):
        px = path.x[:, None] + sign * nx[:, None] * rs[None, :]
        py = path.y[:, None] + sign * ny[:, None] * rs[None, :]
        hit = grid.occupied(px, py)
        first = np.where(hit.any(axis=1), rs[np.argmax(hit, axis=1)], max_r)
        out.append(first)
    return out[0], out[1]


def room_ahead(path, left, right, s0, length):
    """smallest left / right room over the path from s0 to s0 + length (wraps on a closed path)"""
    rel = path.s - s0
    if path.closed:
        rel = rel % path.length
    m = (rel >= 0) & (rel <= length)
    if not m.any():
        m = np.argmin(np.abs(rel)) == np.arange(rel.size)
    return float(left[m].min()), float(right[m].min())


def room_max(path, left, right, s0, length):
    """largest left / right room over the path from s0 to s0 + length (22 Dec, room_check 'path': it only picks which
    offsets are worth trying; local_planner_core.outside_room then checks every candidate point by point)"""
    neg_l, neg_r = room_ahead(path, -np.asarray(left), -np.asarray(right), s0, length)
    return -neg_l, -neg_r
