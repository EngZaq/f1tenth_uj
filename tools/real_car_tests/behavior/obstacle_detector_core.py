"""Obstacle detection from a single 2D LiDAR scan. No ROS in this file.

Pipeline (all NumPy, one scan at a time):

  1. clean     drop beams that are inf/nan, outside [range_min, range_max],
               or farther than max_detect_range
  2. to x/y    beam i has angle  a_i = angle_min + i * angle_increment
               and point (r_i cos a_i, r_i sin a_i) in the LASER frame
  3. segment   split the beam sequence into clusters wherever two
               neighbouring points are farther apart than
                   d0 + k * r_i * angle_increment
               (r * dtheta is the normal spacing between beams at range r,
               so the threshold grows with range)
  4. classify  a cluster is an OBSTACLE when
               - it has at least min_points points,
               - its size (first-to-last point distance) is between
                 min_size and max_size  (walls are long, boxes are short),
               - it stands apart in DEPTH: the nearest valid beam just
                 outside the cluster differs in range by at least
                 occlusion_margin on BOTH sides, and on at least one side it
                 is FARTHER (the box hides what is behind it). The other side
                 may be closer: then something in front hides part of the box.
               Neighbours with no return at all count as open space in the sim
               and as "cannot tell" on the car (no_return_is_open, P6).
               A short piece of wall always has wall continuing next to it at
               a similar range, so it fails this test. A piece of far wall seen
               through a gap has CLOSER things on both sides, so it fails too.
  5. describe  centre and radius of a circle that covers the obstacle.
               Obstacles more than max_abs_bearing_deg off straight ahead are
               dropped: the planner only needs what is in front, and partly
               hidden walls behind the car are the hardest to classify.

The same code runs on the simulator scan and on the real LakiBeam scan;
only the parameters differ.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class DetectorParams:
    max_detect_range: float = 5.0   # m, ignore anything farther
    seg_d0: float = 0.10            # m, constant part of the split threshold
    seg_k: float = 5.0              # x beam spacing, range-dependent part
    min_points: int = 6             # fewer points = noise
    min_size: float = 0.05          # m
    max_size: float = 0.60          # m, longer than this = wall
    occlusion_margin: float = 0.15  # m, depth step needed on each side
    neighbour_search: int = 5       # beams to look past an invalid beam
    max_abs_bearing_deg: float = 100.0  # only report obstacles this far off straight ahead
    no_return_is_open: bool = True  # neighbours that return nothing = open space (sim) or "cannot tell" (car, P6)


@dataclass
class Obstacle:
    x: float        # m, centre in the scan's frame (laser frame)
    y: float
    radius: float   # m, circle that covers the visible points
    n_points: int
    first_beam: int
    last_beam: int


def clean_ranges(ranges, range_min, range_max, max_detect_range):
    """Return (ranges as float array, boolean mask of usable beams)."""
    r = np.asarray(ranges, dtype=float)
    valid = np.isfinite(r) & (r >= range_min) & (r <= range_max) & (r <= max_detect_range)
    return r, valid


def polar_to_xy(ranges, angle_min, angle_increment):
    """Beam ranges -> (N, 2) points in the laser frame. Angle 0 = straight ahead, + = left."""
    angles = angle_min + angle_increment * np.arange(len(ranges))
    return np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))


def segment(points, ranges, valid, angle_increment, d0, k):
    """Split valid beams into clusters. Returns a list of (first_beam, last_beam).

    A new cluster starts at beam i+1 when beam i or i+1 is invalid, or when the
    two points are farther apart than d0 + k * r_i * angle_increment.
    """
    n = len(ranges)
    if n == 0:
        return []
    gap = np.hypot(*np.diff(points, axis=0).T)                 # distance i -> i+1
    threshold = d0 + k * ranges[:-1] * abs(angle_increment)
    connected = valid[:-1] & valid[1:] & (gap <= threshold)   # True = same cluster
    clusters = []
    start = None
    for i in range(n):
        if valid[i] and start is None:
            start = i
        ends_here = valid[i] and (i == n - 1 or not connected[i])
        if ends_here:
            clusters.append((start, i))
            start = None
    return clusters


def _neighbour_range(ranges, valid, beam, step, search, no_return_is_open=True):
    """Range of the first valid beam beside a cluster, walking away by `step`.

    Returns None when the edge of the field of view is reached (unknown: we cannot
    see behind it). When only beams without a return lie nearby it returns +inf
    (open space) if no_return_is_open, else None (cannot tell: the LakiBeam is
    silent on many beams that DO hit a wall, review W6 / decision 009).
    """
    i = beam + step
    for _ in range(search):
        if i < 0 or i >= len(ranges):
            return None
        if valid[i]:
            return ranges[i]
        i += step          # invalid beam (too far / no return): keep looking
    return np.inf if no_return_is_open else None


def classify(points, ranges, valid, clusters, p, sensor_valid=None):
    """Keep only clusters that look like obstacles. Returns a list of Obstacle.

    `valid` marks beams used for clusters (within max_detect_range).
    `sensor_valid` marks every beam with a real return (full sensor range);
    neighbours are judged with it, so a wall that continues just past
    max_detect_range still counts as wall, not as empty space.
    """
    if sensor_valid is None:
        sensor_valid = valid
    obstacles = []
    for first, last in clusters:
        n = last - first + 1
        if n < p.min_points:
            continue
        size = float(np.hypot(*(points[last] - points[first])))
        if size < p.min_size or size > p.max_size:
            continue
        left = _neighbour_range(ranges, sensor_valid, last, +1, p.neighbour_search, p.no_return_is_open)
        right = _neighbour_range(ranges, sensor_valid, first, -1, p.neighbour_search, p.no_return_is_open)
        if left is None or right is None:
            continue                       # edge of the field of view, or (car) only silent beams beside it
        # Depth step on each side, + = neighbour farther, - = neighbour closer.
        step_l = left - ranges[last]
        step_r = right - ranges[first]
        if abs(step_l) < p.occlusion_margin or abs(step_r) < p.occlusion_margin:
            continue                       # surface continues next to it: wall
        if step_l < 0 and step_r < 0:
            continue                       # seen through a gap: far wall, not a box
        # One side may be CLOSER: something in front hides part of the box.
        pts = points[first:last + 1]
        centre = pts.mean(axis=0)
        if abs(np.degrees(np.arctan2(centre[1], centre[0]))) > p.max_abs_bearing_deg:
            continue                       # beside/behind the car: not needed for planning
        radius = max(size / 2.0, 0.05)
        # The LiDAR only sees the front face. Push the centre back along the
        # line of sight by half the radius so the circle covers the hidden part.
        dist = float(np.hypot(*centre))
        if dist > 1e-6:
            centre = centre + centre / dist * radius * 0.5
        obstacles.append(Obstacle(float(centre[0]), float(centre[1]), float(radius),
                                  n, first, last))
    return obstacles


def detect(ranges, angle_min, angle_increment, range_min, range_max, params=None):
    """Full pipeline for one scan. Returns (obstacles, clusters)."""
    p = params or DetectorParams()
    r, valid = clean_ranges(ranges, range_min, range_max, p.max_detect_range)
    _, sensor_valid = clean_ranges(ranges, range_min, range_max, np.inf)
    pts = polar_to_xy(np.where(sensor_valid, r, 0.0), angle_min, angle_increment)
    clusters = segment(pts, r, valid, angle_increment, p.seg_d0, p.seg_k)
    return classify(pts, r, valid, clusters, p, sensor_valid), clusters
