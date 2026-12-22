#!/usr/bin/env python3
"""guard_compare.py (17 Dec, item S): offline comparison of safety-layer candidates on recorded runs. Tools only:
nothing here is used by the car; no ROS graph (bags are read with rosbag2_py from a temporary copy).

Candidates (each evaluated on every /scan while the mux was AUTO_ACTIVE):
  S-a  today: physical_path_guard.swept_path_guard as the mux calls it (arc of the commanded steer, travel 0.80 m or
       the run's speed-dependent travel with its guard_decel_mps2), verdict through the mux's auto_path_gate (the
       runs had auto_low_visibility_test true: only measured-obstacle / no-measured-range verdicts stop).
  S-b  brake-table length on the same arc: travel = v x 0.10 + d_brake(v) + 0.15 (>= 0.20), v = max(commanded,
       measured), d_brake from config/real_car/brake_table.yaml at the run's brake current (v^2 scaling outside the
       measured points), start / standstill: the length at 0.5 m/s (G3).
  S-c  brake-table length on the PP plan (PP runs only): the same body + margin swept along the path from the
       closest point (the race line CSV of the run, pose = AMCL x odometry as pure_pursuit_driver --replay).
  S-d  iTTC (F1TENTH lab 2): per beam |theta| <= 90 deg, r_dot = v cos(theta), TTC = r / max(r_dot, 1e-3), stop if
       min TTC < thr (0.3 / 0.5 / 0.8 s); v = VESC ERPM / gain (/sensors/core).
S1 false stops on clean driving (stop episodes, stops per driving minute, list; real-risk check on the recorded
   poses of the next 1 s), S2 a 0.30 x 0.30 m box ray-cast into the recorded scans 1.5 m ahead of the bumper (straight /
   bend; 0.5 / 1.0 / 2.0 recorded, 2.5 / 3.0 scaled), S3 the 0.50 m gap rule on synthetic corridors, S4 the table.

17 Dec (V5): brake_table.yaml length_is_total true (Moatasem): S-b / S-c length = the table length_m directly (no
   v x 0.10, no 0.15 m; >= 0.20, G3 floor), the old rule with length_is_total false (d_brake_rows). --s2 --s2-speeds
   1.0 1.5 2.0 2.5 compares each candidate's detection gap with v x 0.10 + the 12 Dec stop distance of each sensor
   (wheels / EKF / RF2O, SENSOR_STOP_RUNS; LATE = detection later than that). --lengths prints the length table
   0.5-3.0 m/s at 5 / 15 A vs the fixed mode (session.sh per-speed guard).

  guard_compare.py --runs <run dir>... --evidence ~/Data/real_car_evidence --cache DIR --out DIR
  guard_compare.py --s2 [--s2-speeds 1.0 1.5 2.0 2.5] --runs <one run per recorded speed> --cache DIR --out DIR
  guard_compare.py --lengths [--brake-table YAML]
  guard_compare.py --self-test
"""
import argparse
import csv
import json
import math
import os
import shutil
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / 'src' / 'f1tenth_bringup' / 'scripts'))
import params as vp  # noqa: E402
import physical_path_guard as pg  # noqa: E402

BRAKE_TABLE_YAML = REPO / 'config' / 'real_car' / 'brake_table.yaml'
REACTION_S = 0.10            # G1: brake onset + one mux tick
LENGTH_MARGIN_M = 0.15
LENGTH_MIN_M = 0.20
START_SPEED_MPS = 0.5        # G3: re-arm / start / standstill length
ITTC_THRESHOLDS = (0.3, 0.5, 0.8)
ITTC_EPS = 1e-3
PLAN_LENGTH_M = 3.5          # P3 plan: closest point forward 3.5 m (23 Dec; was 3.0), 0.05 m spacing
PLAN_SPACING_M = 0.05
EPISODE_GAP_S = 0.3          # stop decisions closer than this = one episode
MOVING_MPS = 0.1
GAIN = 8414.0


# ---------------------------------------------------------------- brake table (the G1 rule, tools copy)

def load_brake_table(path=BRAKE_TABLE_YAML):
    """config/real_car/brake_table.yaml -> physical_path_guard.BrakeTable {current_A: [(speed, value), ...] sorted, the
    largest per speed}, .length_is_total (17 Dec: value = the total length; else d_brake, d_brake_rows if present).
    The guard's own loader, so the tool and the mux read the file the same way."""
    return pg.load_brake_table(str(path))


def d_brake(table, current_a, v):
    """-> (d_brake m, extrapolated bool). Below the lowest point: v^2 scaling from it; between points: linear;
    above the highest: v^2 scaling from it (extrapolated True)."""
    rows = table.get(float(current_a))
    if not rows:
        raise KeyError('no brake-table rows for %.1f A' % current_a)
    v = abs(float(v))
    v0, d0 = rows[0]
    if v <= v0:
        return d0 * (v / v0) ** 2, False
    v1, d1 = rows[-1]
    if v > v1:
        return d1 * (v / v1) ** 2, True
    for (va, da), (vb, db) in zip(rows[:-1], rows[1:]):
        if va <= v <= vb:
            return da + (db - da) * (v - va) / (vb - va), False
    return d1, False


def brake_length(table, current_a, v_cmd, v_meas, start_floor=True):
    """G1 + G3: checked length past the bumper (= rear-axle travel) -> (length, v used, extrapolated). 17 Dec:
    length_is_total -> the table value itself (>= 0.20)"""
    v = max(float(v_cmd or 0.0), float(v_meas or 0.0), 0.0)
    if start_floor:
        v = max(v, START_SPEED_MPS)
    d, ext = d_brake(table, current_a, v)
    if getattr(table, 'length_is_total', False):
        return max(LENGTH_MIN_M, d), v, ext
    return max(LENGTH_MIN_M, v * REACTION_S + d + LENGTH_MARGIN_M), v, ext


def fixed_length(v):
    """today's guard (fixed mode) as session.sh runs it at AUTO speed v: 0.80 m below 1.0 m/s (guard_speed_dependent
    false), speed-dependent travel from 1.0 m/s with guard_decel_mps2 1.0, 2.2 from 2.0 m/s (race 2.0 / 2.5 / 3.0)"""
    sd = v >= 1.0 - 1e-6
    if not sd:
        return pg.LOOKAHEAD_TRAVEL_M
    return pg.speed_dependent_travel(v, decel_mps2=2.2 if v >= 2.0 - 1e-6 else 1.0)


def length_table(table, speeds=(0.5, 0.7, 1.0, 1.5, 2.0, 2.5, 3.0), old_path=None):
    """-> rows (v, {5: (L, ext), 15: (L, ext)}, old rule {5: .., 15: ..} or None, fixed) for --lengths"""
    old = None
    if old_path is not None:
        import yaml
        y = yaml.safe_load(open(old_path))
        if y.get('d_brake_rows'):
            with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
                yaml.safe_dump(dict(rows=y['d_brake_rows']), f)
            old = load_brake_table(f.name)
            os.unlink(f.name)
    out = []
    for v in speeds:
        cur = {a: brake_length(table, a, v, v)[::2] for a in (5.0, 15.0) if a in table}
        oc = {a: brake_length(old, a, v, v)[::2] for a in (5.0, 15.0) if a in old} if old else None
        out.append((v, cur, oc, fixed_length(v)))
    return out


def print_lengths(rows, total):
    print('G1 length (m past the bumper) per AUTO speed; * = extrapolated (v^2 above the highest row). brake_table %s'
          % ('length_is_total (17 Dec)' if total else 'v x 0.10 + d_brake + 0.15'))
    print('  v m/s |  5 A    | 15 A    | old rule 5 A / 15 A | fixed mode (today, session.sh) | 15 A - fixed')
    for v, cur, oc, fx in rows:
        f = lambda t, a: ('%.3f%s' % (t[a][0], '*' if t[a][1] else ' ')) if t and a in t else '   -  '
        print('  %4.1f  | %s | %s | %s / %s     | %.3f %s| %+.3f' % (
            v, f(cur, 5.0), f(cur, 15.0), f(oc, 5.0), f(oc, 15.0), fx,
            '(0.80 floor)        ' if v < 1.0 else '(decel %.1f, v 0.1+v^2/2a+0.15)' % (2.2 if v >= 2.0 else 1.0),
            cur[15.0][0] - fx if 15.0 in cur else float('nan')))



# ---------------------------------------------------------------- sweep along arbitrary poses (S-c)

def sweep_poses(scan, poses, margin_m=pg.EXTRA_MARGIN_M, unknown_end_m=pg.UNKNOWN_END_M):
    """The swept_path_guard per-ray matrix for a list of rear-axle poses (x, y, yaw) in the current base_link frame,
    same body box, slab test and hit rule -> dict(blocking_return_count, nearest_obstacle_m, closest (x, y),
    nearest_measured_m). Mirrors physical_path_guard lines (trajectory replaced by the poses)."""
    amin, da = float(scan.angle_min), float(scan.angle_increment)
    rr = np.asarray(scan.ranges, dtype=np.float64)
    aa = amin + np.arange(rr.size) * da
    sector = np.abs(aa) <= np.pi / 2
    angles, ranges = aa[sector], rr[sector]
    P = np.asarray(poses, dtype=np.float64)
    cx, cy, t = P[:, 0][:, None], P[:, 1][:, None], P[:, 2]
    co, si = np.cos(t)[:, None], np.sin(t)[:, None]
    ox = co * (pg.LIDAR_X_M - cx) + si * (pg.LIDAR_Y_M - cy)
    oy = -si * (pg.LIDAR_X_M - cx) + co * (pg.LIDAR_Y_M - cy)
    x0, x1 = pg.REAR_BODY_X_M - margin_m, pg.FRONT_BODY_X_M + margin_m
    y0, y1 = -pg.BODY_HALF_WIDTH_M - margin_m, pg.BODY_HALF_WIDTH_M + margin_m
    dx = co * np.cos(angles)[None, :] + si * np.sin(angles)[None, :]
    dy = -si * np.cos(angles)[None, :] + co * np.sin(angles)[None, :]
    nx, fx = pg._slab_interval(ox, dx, x0, x1)
    ny, fy = pg._slab_interval(oy, dy, y0, y1)
    entry = np.maximum(np.maximum(nx, ny), 0.)
    ray_exit = np.minimum(fx, fy)
    intersect = ray_exit >= entry
    possible = intersect & (ray_exit >= pg.UNKNOWN_START_M) & (entry <= unknown_end_m)
    farthest = np.max(np.where(possible, np.minimum(ray_exit, unknown_end_m), 0.), axis=0)
    relevant = farthest > 0
    valid = np.isfinite(ranges) & (ranges > float(scan.range_min)) & (ranges <= float(scan.range_max))
    colliding = valid & np.any(intersect & (ranges[None, :] >= entry) & (ranges[None, :] <= ray_exit), axis=0)
    hit = np.flatnonzero(colliding)
    observed = ranges[relevant & valid]
    out = dict(blocking_return_count=int(hit.size), nearest_obstacle_m=None, closest=None,
               nearest_measured_m=float(observed.min()) if observed.size else None,
               relevant_ray_count=int(relevant.sum()))
    if hit.size:
        i = hit[np.argmin(ranges[hit])]
        out['nearest_obstacle_m'] = float(ranges[i])
        out['closest'] = (pg.LIDAR_X_M + float(ranges[i]) * math.cos(angles[i]), float(ranges[i]) * math.sin(angles[i]))
    if hit.size:
        out['reason'] = 'MEASURED_OBSTACLE_IN_SWEPT_PATH'
    elif out['nearest_measured_m'] is None:
        out['reason'] = 'NO_MEASURED_FORWARD_RANGES'
    else:
        out['reason'] = 'PASS_OR_UNKNOWN_WAIVED'
    out['stop'] = out['reason'] != 'PASS_OR_UNKNOWN_WAIVED'
    return out


def plan_points(path, k, pose, length=PLAN_LENGTH_M, spacing=PLAN_SPACING_M):
    """the P3 plan: path points from index k (closest) forward `length` m of arc every `spacing` m, in the base_link
    frame of `pose` (x, y, yaw map) -> (px, py). Closed path wraps."""
    s, L = path['s'], path['length']
    su = s[k] + np.arange(0.0, length + 1e-9, spacing)
    ss = np.concatenate([s, [L]])
    xx = np.concatenate([path['x'], [path['x'][0]]])
    yy = np.concatenate([path['y'], [path['y'][0]]])
    su = np.mod(su, L)
    gx, gy = np.interp(su, ss, xx), np.interp(su, ss, yy)
    c, sn = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = gx - pose[0], gy - pose[1]
    return c * dx + sn * dy, -sn * dx + c * dy


def plan_poses(px, py, length, spacing=0.04):
    """plan polyline in base_link (from the closest path point forward) -> rear-axle poses for the sweep: the car's
    own pose (0, 0, 0) first, then the plan resampled every `spacing` m up to `length` m of plan arc, yaw = tangent.
    None when the plan is shorter than the length (the mux then falls back to the arc)."""
    px, py = np.asarray(px, float), np.asarray(py, float)
    if px.size < 2:
        return None
    seg = np.hypot(np.diff(px), np.diff(py))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] + 1e-9 < length:
        return None
    n = max(2, int(math.ceil(length / spacing)) + 1)
    su = np.linspace(0.0, length, n)
    x, y = np.interp(su, s, px), np.interp(su, s, py)
    yaw_seg = np.arctan2(np.diff(py), np.diff(px))
    k = np.clip(np.searchsorted(s, su, side='right') - 1, 0, yaw_seg.size - 1)
    yaw = yaw_seg[k]
    return np.vstack([[0.0, 0.0, 0.0], np.column_stack([x, y, yaw])])


# ---------------------------------------------------------------- iTTC (S-d)

def ittc_min(scan, v):
    """min TTC over |theta| <= 90 deg (lidar frame, F1TENTH lab 2) -> (ttc s, angle deg, range m)"""
    rr = np.asarray(scan.ranges, dtype=np.float64)
    aa = float(scan.angle_min) + np.arange(rr.size) * float(scan.angle_increment)
    k = (np.abs(aa) <= np.pi / 2) & np.isfinite(rr) & (rr > float(scan.range_min)) & (rr <= float(scan.range_max))
    if not k.any() or v <= 0:
        return math.inf, None, None
    rdot = v * np.cos(aa[k])
    ttc = rr[k] / np.maximum(rdot, ITTC_EPS)
    i = int(np.argmin(ttc))
    return float(ttc[i]), math.degrees(float(aa[k][i])), float(rr[k][i])


# ---------------------------------------------------------------- run extraction (bag -> cache npz)

def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def _st(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def extract(run_dir, cache_dir):
    """run folder -> cache/<name>.npz + .json (scans, commands, speeds, odom TF, AMCL, mux status, events). The bag is
    copied to a temporary folder first (Humble writes the decompressed .db3 next to the .zstd)."""
    run_dir = Path(run_dir)
    cache = Path(cache_dir) / (run_dir.name + '.npz')
    meta_f = Path(cache_dir) / (run_dir.name + '.json')
    if cache.exists() and meta_f.exists():
        return cache, meta_f
    Path(cache_dir).mkdir(parents=True, exist_ok=True)
    import analyze
    tmp = Path(tempfile.mkdtemp(prefix='gc_bag_', dir=cache_dir))
    try:
        shutil.copytree(run_dir / 'bag', tmp / 'bag')
        data = analyze.read_bag(str(tmp / 'bag'))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    sc = data.get('/scan') or []
    m0 = sc[0][1]
    scans = np.array([np.asarray(m.ranges, dtype=np.float32) for _, m in sc])
    scan_t = np.array([[t, _st(m.header)] for t, m in sc])
    drv = np.array([[t, _st(m.header), m.drive.speed, m.drive.steering_angle]
                    for t, m in data.get('/exploration/drive') or []]).reshape(-1, 4)
    core = np.array([[t, _st(m.header), m.state.speed] for t, m in data.get('/sensors/core') or []]).reshape(-1, 3)
    odom = []
    for t, m in data.get('/tf') or []:
        for tf in m.transforms:
            if tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_link':
                odom.append((_st(tf.header), tf.transform.translation.x, tf.transform.translation.y,
                             _yaw(tf.transform.rotation)))
    odom = np.array(sorted(odom)).reshape(-1, 4)
    amcl = np.array([[_st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, _yaw(m.pose.pose.orientation),
                      m.pose.covariance[0], m.pose.covariance[7], m.pose.covariance[35]]
                     for t, m in data.get('/amcl_shadow/pose') or []]).reshape(-1, 7)
    status = []
    status_extra = []
    for t, m in data.get('/control/status') or []:
        try:
            j = json.loads(m.data)
        except ValueError:
            continue
        sp = j.get('swept_path') or {}
        status.append((t, 1.0 if j.get('mode') == 'AUTO_ACTIVE' else 0.0, float(sp.get('path_lookahead_m') or 0.0),
                       1.0 if sp.get('reason') == 'MEASURED_OBSTACLE_IN_SWEPT_PATH' else 0.0,
                       float(sp.get('speed_mps') or 0.0)))
        if not status_extra or (status_extra[-1]['mode'], status_extra[-1]['reason']) != (j.get('mode'), j.get('reason')):
            status_extra.append(dict(t=t, mode=j.get('mode'), reason=j.get('reason'),
                                     lowvis=j.get('auto_low_visibility_test')))
    status = np.array(status).reshape(-1, 5)
    info = json.loads((run_dir / 'run_info.json').read_text()) if (run_dir / 'run_info.json').exists() else {}
    events = []
    ev = run_dir / 'supervisor_events.csv'
    if ev.exists():
        for r in csv.DictReader(open(ev)):
            events.append(dict(wall=float(r['wall']), state=r['state'], event=r['event'], detail=r['detail']))
    np.savez_compressed(cache, scans=scans, scan_t=scan_t, drv=drv, core=core, odom=odom, amcl=amcl, status=status)
    meta = dict(run=str(run_dir), name=run_dir.name,
                scan_meta=dict(angle_min=float(m0.angle_min), angle_increment=float(m0.angle_increment),
                               range_min=float(m0.range_min), range_max=float(m0.range_max), n=len(m0.ranges)),
                status_changes=status_extra, events=events,
                driver=info.get('driver'), speed=(info.get('mux_status_at_start') or {}).get('max_speed_mps'),
                path_csv=(info.get('driver_params') or {}).get('path_csv'),
                auto_brake_a=info.get('auto_brake_a'), lowvis=(info.get('mux_status_at_start') or {}).get(
                    'auto_low_visibility_test'), git=info.get('git_commit'), note=info.get('note'))
    meta_f.write_text(json.dumps(meta, indent=1))
    return cache, meta_f


class Run:
    """cached run: arrays + lookups"""

    def __init__(self, cache, meta_f, evidence=None):
        z = np.load(cache)
        for k in z.files:
            setattr(self, k, z[k])
        self.meta = json.loads(Path(meta_f).read_text())
        self.name = self.meta['name']
        self.sm = self.meta['scan_meta']
        self.evidence = Path(evidence) if evidence else None
        self.odom_unw = np.unwrap(self.odom[:, 3]) if len(self.odom) else None

    def scan(self, i, ranges=None):
        return SimpleNamespace(angle_min=self.sm['angle_min'], angle_increment=self.sm['angle_increment'],
                               range_min=self.sm['range_min'], range_max=self.sm['range_max'],
                               ranges=self.scans[i] if ranges is None else ranges)

    def cmd_at(self, t):
        """latest /exploration/drive by bag time <= t -> (speed, steer) or None"""
        k = np.searchsorted(self.drv[:, 0], t, side='right') - 1
        return None if k < 0 else (float(self.drv[k, 2]), float(self.drv[k, 3]))

    def v_meas(self, t):
        """VESC ERPM / gain at bag time t (latest sample, <= 0.3 s old else 0)"""
        k = np.searchsorted(self.core[:, 0], t, side='right') - 1
        if k < 0 or t - self.core[k, 0] > 0.3:
            return 0.0
        return float(self.core[k, 2]) / GAIN

    def active(self, t):
        k = np.searchsorted(self.status[:, 0], t, side='right') - 1
        return k >= 0 and self.status[k, 1] > 0 and t - self.status[k, 0] < 0.2

    def odom_at(self, ts):
        return (float(np.interp(ts, self.odom[:, 0], self.odom[:, 1])),
                float(np.interp(ts, self.odom[:, 0], self.odom[:, 2])),
                float(np.interp(ts, self.odom[:, 0], self.odom_unw)))

    def map_pose(self, ts):
        """AMCL x odometry composition at header time ts (as pure_pursuit_driver --replay) or None"""
        if not len(self.amcl):
            return None
        import pure_pursuit_driver as ppd
        k = np.searchsorted(self.amcl[:, 0], ts) - 1
        if k < 0:
            return None
        C = ppd.correction(tuple(self.amcl[k, 1:4]), self.odom_at(self.amcl[k, 0]))
        return ppd.compose(C, self.odom_at(ts))

    def path(self):
        p = self.meta.get('path_csv')
        if not p or self.evidence is None:
            return None
        local = Path(str(p).replace('/home/ftenth/f1tenth_hw_evidence', str(self.evidence)))
        if not local.exists():
            return None
        import pure_pursuit_driver as ppd
        return ppd.load_path(str(local))


def today_config(run):
    """the mux guard arguments of the run (session.sh per-speed rules, verified against the recorded status)"""
    v = float(run.meta.get('speed') or 0.0)
    sd = v >= 1.0 - 1e-6
    decel = 2.2 if v >= 2.0 - 1e-6 and run.name >= '20261213' else 1.0
    return sd, decel


def today_args(sd, decel, v_cmd):
    if not sd:
        return {}
    tr = pg.speed_dependent_travel(v_cmd, decel_mps2=decel)
    return dict(lookahead_travel_m=tr, unknown_end_m=max(pg.UNKNOWN_END_M, tr + pg.SPEED_TRAVEL_ZONE_EXTRA_M))


def brake_current(run):
    a = run.meta.get('auto_brake_a')
    return float(a) if a else 5.0


def gate_stop(path, lowvis=True):
    """the mux's auto_path_gate: stop unless ready or a waived unknown-ray verdict"""
    if path.get('ready'):
        return False
    if lowvis and path.get('reason') in ('SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE', 'SWEEP_INSUFFICIENT_MEASURED_COVERAGE') \
            and path.get('blocking_return_count') == 0 and path.get('nearest_measured_m') is not None:
        return False
    return True


# ---------------------------------------------------------------- per-scan evaluation

def plan_for(run, path, tracker, ts):
    """the P3 plan at header time ts in base_link -> (px, py) or None"""
    pose = run.map_pose(ts)
    if pose is None or path is None:
        return None
    import pure_pursuit_driver as ppd
    k = tracker.nearest(pose[0], pose[1])
    return plan_points(path, k, pose, PLAN_LENGTH_M, PLAN_SPACING_M)


def evaluate(run, scan_obj, t_bag, ts, table, path=None, tracker=None, cmd=None, vm=None, cfg=None, scaled=None):
    """all candidates on one scan -> dict(name -> (stop, detail))"""
    cmd = cmd if cmd is not None else run.cmd_at(t_bag)
    if cmd is None:
        return None
    v_cmd, steer = max(0.0, cmd[0]), cmd[1]
    vm = run.v_meas(t_bag) if vm is None else vm
    sd, decel = cfg if cfg is not None else today_config(run)
    out = {}
    a = pg.swept_path_guard(scan_obj, v_cmd, steer, **today_args(sd, decel, v_cmd))
    out['S-a'] = (gate_stop(a), dict(reason=a['reason'], travel=a.get('path_lookahead_m'),
                                     closest=_xy(a.get('nearest_obstacle_detail'))))
    L, vL, ext = brake_length(table, brake_current(run) if scaled is None else scaled, v_cmd, vm)
    b = pg.swept_path_guard(scan_obj, v_cmd, steer, lookahead_travel_m=L,
                            unknown_end_m=max(pg.UNKNOWN_END_M, L + pg.SPEED_TRAVEL_ZONE_EXTRA_M))
    out['S-b'] = (gate_stop(b), dict(reason=b['reason'], travel=round(L, 3), extrapolated=ext,
                                     closest=_xy(b.get('nearest_obstacle_detail'))))
    if path is not None and tracker is not None:
        pl = plan_for(run, path, tracker, ts)
        poses = plan_poses(pl[0], pl[1], L) if pl is not None else None
        if poses is None:
            out['S-c'] = (out['S-b'][0], dict(out['S-b'][1], source='arc_fallback'))
        else:
            c = sweep_poses(scan_obj, poses, unknown_end_m=max(pg.UNKNOWN_END_M, L + pg.SPEED_TRAVEL_ZONE_EXTRA_M))
            out['S-c'] = (c['stop'], dict(reason=c['reason'], travel=round(L, 3), source='plan',
                                          closest=None if c['closest'] is None else [round(q, 3) for q in c['closest']]))
    ttc, ang, r = ittc_min(scan_obj, vm)
    for thr in ITTC_THRESHOLDS:
        out['S-d %.1f' % thr] = (ttc < thr, dict(ttc=round(ttc, 3) if math.isfinite(ttc) else None,
                                                 angle_deg=None if ang is None else round(ang, 1),
                                                 range_m=None if r is None else round(r, 3)))
    out['_v'] = (v_cmd, vm, steer)
    return out


def _xy(det):
    if not det:
        return None
    return [round(det['rear_axle_frame_x_m'], 3), round(det['rear_axle_frame_y_m'], 3)]


# ---------------------------------------------------------------- S1: false stops on recorded runs

def risk_check(run, i, closest_xy, t_bag, ts, horizon_s=1.0, real_stop=False, path=None):
    """the obstacle point (rear-axle frame at scan i) vs the car body (uninflated) over the recorded poses of the next
    horizon_s (odom frame). real_stop: the car stopped, so the recorded future is standstill: the path it was on is
    used instead (PP: the race line from the closest point, shifted by the current XTE; reactive: the commanded arc,
    `arc`). -> dict(hit bool, min_clearance_m, basis)"""
    if closest_xy is None:
        return None
    p0 = run.odom_at(ts)
    c, s = math.cos(p0[2]), math.sin(p0[2])
    ox, oy = p0[0] + c * closest_xy[0] - s * closest_xy[1], p0[1] + s * closest_xy[0] + c * closest_xy[1]
    poses = []
    basis = 'recorded poses next %.1f s' % horizon_s
    if not real_stop:
        for tt in np.arange(ts, ts + horizon_s + 1e-9, 0.02):
            poses.append(run.odom_at(tt))
        moved = math.hypot(poses[-1][0] - p0[0], poses[-1][1] - p0[1])
        if moved < 0.05:
            real_stop = True
    if real_stop:
        v = max(run.v_meas(t_bag), (run.cmd_at(t_bag) or (0, 0))[0], 0.3)
        dist = v * horizon_s
        mp = run.map_pose(ts) if path is not None else None
        if mp is not None:
            import pure_pursuit_driver as ppd
            tr = ppd.Tracker(path, {}, wheelbase=pg.WHEELBASE_M)
            k = tr.nearest(mp[0], mp[1])
            px, py = plan_points(path, k, mp, max(dist + 0.2, 1.0), 0.02)
            pp = plan_poses(px, py, dist, 0.02)
            basis = 'race line from the closest point (car stopped)'
        else:
            steer = (run.cmd_at(t_bag) or (0.0, 0.0))[1]
            cx, cy, co, si = pg._trajectory(steer, max(dist, 0.05), 0.02)
            pp = np.column_stack([cx.ravel(), cy.ravel(), np.arctan2(si.ravel(), co.ravel())])
            basis = 'commanded arc (car stopped, no recorded path)'
        poses = [(p0[0] + c * q[0] - s * q[1], p0[1] + s * q[0] + c * q[1], p0[2] + q[2]) for q in pp]
    best = math.inf
    hit = False
    for (x, y, th) in poses:
        cc, ss = math.cos(th), math.sin(th)
        lx, ly = cc * (ox - x) + ss * (oy - y), -ss * (ox - x) + cc * (oy - y)
        dxo = max(pg.REAR_BODY_X_M - lx, 0.0, lx - pg.FRONT_BODY_X_M)
        dyo = max(abs(ly) - pg.BODY_HALF_WIDTH_M, 0.0)
        d = math.hypot(dxo, dyo)
        best = min(best, d)
        if d == 0.0:
            hit = True
    return dict(hit=hit, min_clearance_m=round(best, 3), basis=basis)


def s1_run(run, table, max_scans=None):
    """every scan while AUTO_ACTIVE -> per candidate the stop episodes (first decision of each) and driving time"""
    path = run.path() if run.meta.get('driver') == 'pure_pursuit' else None
    import pure_pursuit_driver as ppd
    tracker = ppd.Tracker(path, {}, wheelbase=pg.WHEELBASE_M) if path is not None else None
    cands = ['S-a', 'S-b'] + (['S-c'] if path is not None else []) + ['S-d %.1f' % t for t in ITTC_THRESHOLDS]
    last = {c: -1e9 for c in cands}
    episodes = {c: [] for c in cands}
    drive_s, prev_t = 0.0, None
    agree, n_eval = 0, 0
    cfg = today_config(run)
    n = len(run.scans) if max_scans is None else min(max_scans, len(run.scans))
    for i in range(n):
        t_bag, ts = run.scan_t[i]
        if not run.active(t_bag):
            prev_t = None
            continue
        r = evaluate(run, run.scan(i), t_bag, ts, table, path, tracker, cfg=cfg)
        if r is None:
            continue
        v_cmd, vm, steer = r['_v']
        moving = vm > MOVING_MPS or v_cmd > MOVING_MPS
        if prev_t is not None and vm > MOVING_MPS:
            drive_s += t_bag - prev_t
        prev_t = t_bag
        n_eval += 1
        for c in cands:
            stop, det = r[c]
            if stop:
                if t_bag - last[c] > EPISODE_GAP_S:
                    episodes[c].append(dict(i=i, t=round(t_bag - run.scan_t[0, 0], 2), t_bag=t_bag, ts=ts,
                                            v_cmd=round(v_cmd, 3), v_meas=round(vm, 3), steer=round(steer, 4),
                                            moving=bool(moving), **det))
                last[c] = t_bag
    # recorded real stops (MUX_STOP events) and the mux's own verdicts
    real = [e for e in run.meta['events'] if e['event'] == 'MUX_STOP']
    for c in cands:
        for e in episodes[c]:
            e['real_stop'] = any(abs(e['t_bag'] - x['wall']) < 0.3 for x in real)
            cl = e.get('closest')
            if c.startswith('S-d'):
                cl = None if e.get('range_m') is None else [
                    pg.LIDAR_X_M + e['range_m'] * math.cos(math.radians(e['angle_deg'])),
                    e['range_m'] * math.sin(math.radians(e['angle_deg']))]
                e['closest'] = None if cl is None else [round(q, 3) for q in cl]
            e['risk'] = risk_check(run, e['i'], cl, e['t_bag'], e['ts'], real_stop=e['real_stop'], path=path)
    # every recorded MUX_STOP: the candidates on the last scan before it (re-arm refusals at standstill included: the
    # mux latches those in the AUTO_READY -> AUTO_ACTIVE tick, so no AUTO_ACTIVE status is published for them)
    real_eval = []
    for x in real:
        i = int(np.searchsorted(run.scan_t[:, 0], x['wall'])) - 1
        if i < 0:
            continue
        t_bag, ts = run.scan_t[i]
        r = evaluate(run, run.scan(i), t_bag, ts, table, path, tracker, cfg=cfg)
        if r is None:
            continue
        cl = r['S-a'][1].get('closest')
        real_eval.append(dict(t=round(x['wall'] - run.scan_t[0, 0], 2), detail=x['detail'],
                              v_cmd=round(r['_v'][0], 3), v_meas=round(r['_v'][1], 3), steer=round(r['_v'][2], 4),
                              standing=r['_v'][1] <= MOVING_MPS,
                              stops={c: bool(r[c][0]) for c in cands}, closest_S_a=cl,
                              travel={c: r[c][1].get('travel') for c in cands if 'travel' in r[c][1]},
                              risk=risk_check(run, i, cl, t_bag, ts, real_stop=True, path=path)))
    return dict(run=run.name, driver=run.meta.get('driver'), speed=run.meta.get('speed'), brake_a=brake_current(run),
                real_stop_eval=real_eval,
                drive_min=round(drive_s / 60.0, 3), scans=n_eval, real_stops=[dict(t=round(x['wall'] - run.scan_t[0, 0], 2),
                                                                                   detail=x['detail']) for x in real],
                episodes={c: [{k: v for k, v in e.items() if k not in ('t_bag', 'ts')} for e in episodes[c]]
                          for c in cands})


# ---------------------------------------------------------------- S2: injected box

def box_ranges(scan_obj, pose_lidar, box_xy, half=0.15):
    """ray-cast an axis-free square box (centre box_xy, sides aligned with the box yaw = 0 in the odom frame... the box
    is given as 4 corners in the odom frame) into a scan taken at the lidar pose (x, y, yaw); returns new ranges
    (min of the recorded range and the box hit: the box occludes what is behind it)"""
    rr = np.array(scan_obj.ranges, dtype=np.float64)
    aa = float(scan_obj.angle_min) + np.arange(rr.size) * float(scan_obj.angle_increment)
    lx, ly, lth = pose_lidar
    corners = np.asarray(box_xy, float)              # 4 x 2, odom frame, in order
    d = np.column_stack([np.cos(aa + lth), np.sin(aa + lth)])
    best = np.full(rr.size, np.inf)
    for k in range(4):
        p, q = corners[k], corners[(k + 1) % 4]
        e = q - p
        w = p - np.array([lx, ly])
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[0] * e[1] - w[1] * e[0]) / den
            u = (w[0] * d[:, 1] - w[1] * d[:, 0]) / den
        ok = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        best = np.where(ok, np.minimum(best, t), best)
    valid = np.isfinite(rr) & (rr > float(scan_obj.range_min))
    out = np.where(np.isfinite(best) & (~valid | (best < rr)), best, rr)
    return out.astype(np.float32)


def s2_case(run, table, t_start_rel, speed, brake_a, label, gap_m=1.5, box=0.30, use_plan=True):
    """the box placed on the recorded future path, its near face gap_m ahead of the bumper at t_start; the car runs the
    recorded trajectory at `speed` (recorded or scaled: one scan per v x 25 ms of arc, nearest recorded scan pose).
    -> per candidate the bumper-to-box distance at the first stop decision vs the required v x 0.1 + d_brake(v)
    (17 Dec: required None with length_is_total; s2() compares with the 12 Dec sensor stop distances instead)."""
    path = run.path() if (use_plan and run.meta.get('driver') == 'pure_pursuit') else None
    import pure_pursuit_driver as ppd
    tracker = ppd.Tracker(path, {}, wheelbase=pg.WHEELBASE_M) if path is not None else None
    t0 = run.scan_t[0, 1] + t_start_rel
    # recorded trajectory (odom) from t0: arc length
    tt = np.arange(t0, min(t0 + max(8.0, (gap_m + 1.5) / max(speed, 0.1) + 2.0), run.odom[-1, 0]), 0.005)
    P = np.array([run.odom_at(x) for x in tt])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))])
    bumper = pg.FRONT_BODY_X_M
    s_box = gap_m + bumper + box / 2.0                 # box centre arc position of the rear axle... along the path
    if s[-1] < s_box + 0.5:
        return None
    j = int(np.searchsorted(s, s_box))
    bx, by, bth = P[j]
    # box centred on the path, sides along / across the path
    c, s_ = math.cos(bth), math.sin(bth)
    h = box / 2.0
    corners = [(bx + c * dx - s_ * dy, by + s_ * dx + c * dy) for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))]
    # the car moves along the recorded path at `speed`: step v x 25 ms of arc per scan
    dt_scan = 0.025
    scan_ts = run.scan_t[:, 1]
    res = {}
    req = None if getattr(table, 'length_is_total', False) else speed * REACTION_S + d_brake(table, brake_a, speed)[0]
    ds = speed * dt_scan
    s_car = 0.0
    first = {}
    while True:
        k = int(np.searchsorted(s, s_car))
        if k >= len(tt):
            break
        tk = tt[k]
        i = int(np.argmin(np.abs(scan_ts - tk)))
        ts = scan_ts[i]
        pose = run.odom_at(ts)                         # pose of that recorded scan
        lidar = (pose[0] + pg.LIDAR_X_M * math.cos(pose[2]), pose[1] + pg.LIDAR_X_M * math.sin(pose[2]), pose[2])
        rr = box_ranges(run.scan(i), lidar, corners)
        # bumper-to-box distance along the path from this pose
        s_here = s[int(np.argmin(np.hypot(P[:, 0] - pose[0], P[:, 1] - pose[1])))]
        gap = s_box - box / 2.0 - (s_here + bumper)
        if gap <= 0:
            break
        t_bag = run.scan_t[i, 0]
        cmd = run.cmd_at(t_bag)
        cmd = (speed, cmd[1] if cmd else 0.0)
        r = evaluate(run, run.scan(i, rr), t_bag, ts, table, path, tracker, cmd=cmd, vm=speed,
                     cfg=(speed >= 1.0 - 1e-6, 2.2 if speed >= 2.0 - 1e-6 else 1.0), scaled=brake_a)
        if r is None:
            s_car += ds
            continue
        for cname, val in r.items():
            if cname == '_v':
                continue
            stop, det = val
            if stop and cname not in first:
                first[cname] = dict(gap_m=round(gap, 3), **{k_: v for k_, v in det.items() if k_ in ('travel', 'ttc', 'source')})
        s_car += ds
    for cname in ['S-a', 'S-b', 'S-c'] + ['S-d %.1f' % t for t in ITTC_THRESHOLDS]:
        if cname == 'S-c' and path is None:
            continue
        f = first.get(cname)
        res[cname] = dict(first_stop=f, required_m=None if req is None else round(req, 3),
                          verdict=None if req is None else ('PASS' if f and f['gap_m'] >= req - 1e-9 else 'FAIL'))
    return dict(run=run.name, label=label, speed=speed, brake_a=brake_a, t_start=t_start_rel, gap_m=gap_m,
                box_centre=[round(bx, 3), round(by, 3)], results=res)


def s2_times(run, lead_m=2.3, min_frac=0.85):
    """-> {'straight': t_rel, 'bend': t_rel}: the first AUTO_ACTIVE scan time at >= min_frac x the run speed whose
    recorded path over the next lead_m turns < 5 deg (straight) / > 40 deg (bend), with no S-a stop in the next 3 s"""
    target = float(run.meta.get('speed') or 0.0)
    out = {}
    t0 = run.scan_t[0, 1]
    for i in range(0, len(run.scan_t), 4):
        t_bag, ts = run.scan_t[i]
        if not run.active(t_bag) or run.v_meas(t_bag) < min_frac * target:
            continue
        tt = np.arange(ts, min(ts + max(6.0, (lead_m + 1.5) / max(target, 0.1) + 1.0), run.odom[-1, 0]), 0.01)
        if tt.size < 10:
            continue
        P = np.array([run.odom_at(x) for x in tt])
        sarc = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))])
        if sarc[-1] < lead_m + 1.0:
            continue
        j = int(np.searchsorted(sarc, lead_m))
        turn = abs(math.degrees(P[j, 2] - P[0, 2]))
        kind = 'straight' if turn < 5.0 else ('bend' if turn > 40.0 else None)
        if kind and kind not in out:
            out[kind] = round(ts - t0, 2)
        if len(out) == 2:
            break
    return out


# 17 Dec (V5): the stop distances (brake command -> rest, teleop_onset.json) per speed the S2 detection gap is compared
# with. 1.0 m/s: no 12 Dec stops at 1.0, the 5 Dec 5 A run (LiDAR / RF2O only). Path under the evidence root, current.
SENSOR_STOP_RUNS = {
    1.0: ('real_car_tests/20261205_132103_teleop_ps4_v1.00_brake5A_erpmmax12620_armed', 5.0),
    1.5: ('brake_table_20261212/20261212_113039_teleop_ps4_v1.50_brake5A_erpmmax13880_armed_5A', 5.0),
    2.0: ('brake_table_20261212/20261212_120345_teleop_ps4_v2.00_brake5A_erpmmax18510_armed_15A', 15.0),
    2.5: ('brake_table_20261212/20261212_121109_teleop_ps4_v2.50_brake5A_erpmmax23140_armed_15A', 15.0),
}
SENSOR_KEYS = (('wheels', 'vesc_brake_m'), ('ekf', 'ekf_rest_m'), ('rf2o', 'rf2o_rest_m'), ('lidar', 'lidar_rest_m'),
               ('ttr', 'time_to_rest_m'))
SENSOR_JUDGED = ('wheels', 'ekf', 'rf2o')     # LiDAR / time-to-rest printed only (12 Dec outliers 4.23 / 2.06 / 1.78 m)


def sensor_stops(evidence, speed):
    """-> dict(run, brake_a, measures {name: [min, max]}) of the SENSOR_STOP_RUNS entry for speed, or None"""
    ent = SENSOR_STOP_RUNS.get(round(float(speed), 2))
    if ent is None:
        return None
    f = Path(evidence) / ent[0] / 'teleop_onset.json'
    if not f.is_file():
        return None
    rows = [r for r in json.loads(f.read_text()) if isinstance(r, dict) and r.get('event') == 'BRAKE_BUTTON']
    meas = {}
    for name, key in SENSOR_KEYS:
        vals = [float(r[key]) for r in rows if isinstance(r.get(key), (int, float))]
        if vals:
            meas[name] = [round(min(vals), 3), round(max(vals), 3)]
    return dict(run=Path(ent[0]).name[:15], brake_a=ent[1], n_stops=len(rows), measures=meas)


def sensor_verdict(gap, speed, ss):
    """-> {sensor: dict(need=[v 0.1 + min, v 0.1 + max], verdict OK | LATE_VS_MAX | LATE)} for the judged sensors"""
    out = {}
    if ss is None:
        return out
    for name in SENSOR_JUDGED:
        if name not in ss['measures']:
            continue
        lo, hi = (speed * REACTION_S + x for x in ss['measures'][name])
        if gap is None:
            v = 'NO_STOP'
        elif gap >= hi - 1e-9:
            v = 'OK'
        elif gap >= lo - 1e-9:
            v = 'LATE_VS_MAX'
        else:
            v = 'LATE'
        out[name] = dict(need=[round(lo, 3), round(hi, 3)], verdict=v,
                         short_by_m=None if gap is None else round(max(0.0, hi - gap), 3))
    return out


def s2(runs_by_speed, table, speeds=(0.5, 1.0, 2.0, 2.5, 3.0), evidence=None, gap_m=1.5):
    """runs_by_speed {recorded speed: (Run, brake A)}; a speed without its own run uses the fastest recorded run below it
    (scaled: 2.5 / 3.0 on the 2.0 run's geometry). 17 Dec: with evidence, each candidate's first-stop gap vs
    v x 0.10 + the SENSOR_STOP_RUNS stop distances (sensor_verdict)."""
    rows = []
    for speed in speeds:
        rec = max([k for k in runs_by_speed if k <= speed + 1e-9] or [min(runs_by_speed)])
        src = runs_by_speed[rec]
        run, a = src
        for kind, t in sorted(s2_times(run).items()):
            r = s2_case(run, table, t, speed, a, '%s (%s %s at %.2f s)' % (kind, run.name[:15],
                                                                           'recorded' if abs(speed - rec) < 1e-9 else 'scaled', t),
                        gap_m=gap_m)
            if r:
                ss = sensor_stops(evidence, speed) if evidence else None
                r['sensor_stops'] = ss
                for k, v in r['results'].items():
                    v['vs_sensors'] = sensor_verdict((v['first_stop'] or {}).get('gap_m'), speed, ss)
                rows.append(r)
                print(json.dumps(dict(speed=speed, kind=kind, res={k: (v['verdict'], (v['first_stop'] or {}).get('gap_m'),
                                                                     (v['first_stop'] or {}).get('travel'), v['required_m'],
                                                                     {s: x['verdict'] for s, x in v['vs_sensors'].items()})
                                                                 for k, v in r['results'].items() if not k.startswith('S-d')})),
                      flush=True)
    return rows


# ---------------------------------------------------------------- S3: the 0.50 m gap rule (synthetic)

def synth_scan(segments, n=1440, angle_min=-math.pi, rmax=25.0):
    """scan from the lidar at the origin (lidar frame) against wall segments [(x0, y0, x1, y1)]"""
    aa = angle_min + 2 * math.pi / n * np.arange(n)
    d = np.column_stack([np.cos(aa), np.sin(aa)])
    best = np.full(n, np.inf)
    for (x0, y0, x1, y1) in segments:
        e = np.array([x1 - x0, y1 - y0])
        w = np.array([x0, y0])
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[0] * e[1] - w[1] * e[0]) / den
            u = (w[0] * d[:, 1] - w[1] * d[:, 0]) / den
        ok = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        best = np.where(ok, np.minimum(best, t), best)
    best[best > rmax] = np.inf
    return SimpleNamespace(angle_min=angle_min, angle_increment=2 * math.pi / n, range_min=0.05, range_max=rmax,
                           ranges=best.astype(np.float32))


def _polyline(pts):
    return [(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]) for k in range(len(pts) - 1)]


def s3_scenes(width):
    """lidar frame (lidar at x 0.215 of the rear axle): -> {name: (scan, steer, plan (px, py) in base_link)}"""
    lx = pg.LIDAR_X_M
    h = width / 2.0
    out = {}
    # straight corridor from 1 m behind the rear axle to 8 m ahead
    segs = [(-1.0 - lx, h, 8.0 - lx, h), (-1.0 - lx, -h, 8.0 - lx, -h)]
    px = np.arange(0.0, 6.0, 0.05)
    out['straight corridor'] = (synth_scan(segs), 0.0, (px, np.zeros_like(px)))
    # left bend R 1.0 m (centreline through the rear axle, centre at (0, 1)): 180 deg, with 1 m straight behind
    R = 1.0
    a = np.linspace(-math.pi / 2, math.pi / 2, 181)

    def arc(r):
        return [(r * math.cos(t) - lx, R + r * math.sin(t)) for t in a]
    inner, outer = arc(R - h), arc(R + h)
    segs = _polyline([(-1.0 - lx, -h)] + outer) + _polyline([(-1.0 - lx, h)] + inner)
    th = np.arange(0.0, math.pi, 0.05 / R)
    steer = math.atan(pg.WHEELBASE_M / R)
    out['bend R 1.0 m'] = (synth_scan(segs), steer, (R * np.sin(th), R - R * np.cos(th)))
    # a 0.30 x 0.30 box on the left and a wall on the right, the gap between them = width, box face 1.5 m ahead of
    # the bumper; the car centred in the gap
    x0 = pg.FRONT_BODY_X_M + 1.5 - lx
    box = [(x0, h), (x0 + 0.3, h), (x0 + 0.3, h + 0.3), (x0, h + 0.3), (x0, h)]
    segs = _polyline(box) + [(-1.0 - lx, -h, 8.0 - lx, -h)]
    out['box + wall gap'] = (synth_scan(segs), 0.0, (px, np.zeros_like(px)))
    return out


def s3(table):
    rows = []
    for width, must_stop in ((0.50, False), (0.30, True)):
        for name, (sc, steer, plan) in s3_scenes(width).items():
            for v in (0.5, 1.0, 2.0):
                cur = 15.0 if v >= 2.0 else 5.0
                res = {}
                a = pg.swept_path_guard(sc, v, steer, **today_args(v >= 1.0, 2.2 if v >= 2.0 else 1.0, v))
                res['S-a'] = gate_stop(a)
                L, _, _ = brake_length(table, cur, v, v)
                b = pg.swept_path_guard(sc, v, steer, lookahead_travel_m=L,
                                        unknown_end_m=max(pg.UNKNOWN_END_M, L + pg.SPEED_TRAVEL_ZONE_EXTRA_M))
                res['S-b'] = gate_stop(b)
                poses = plan_poses(plan[0], plan[1], L)
                res['S-c'] = sweep_poses(sc, poses, unknown_end_m=max(pg.UNKNOWN_END_M, L + 0.4))['stop']
                ttc = ittc_min(sc, v)[0]
                for thr in ITTC_THRESHOLDS:
                    res['S-d %.1f' % thr] = ttc < thr
                rows.append(dict(width=width, scene=name, speed=v, must_stop=must_stop,
                                 stops={k: bool(x) for k, x in res.items()},
                                 ok={k: bool(x) == must_stop for k, x in res.items()},
                                 ittc_min_s=round(ttc, 3) if math.isfinite(ttc) else None))
    return rows


# ---------------------------------------------------------------- self-test

def self_test():
    """brake table rules, sweep_poses == swept_path_guard on an arc, box ray-cast, iTTC, the S3 scenes"""
    import yaml
    with tempfile.TemporaryDirectory() as td:
        f = Path(td) / 'bt.yaml'
        f.write_text(yaml.safe_dump(dict(rows=[dict(current_a=5, speed_mps=1.5, d_brake_m=0.45),
                                               dict(current_a=5, speed_mps=1.5, d_brake_m=0.58),
                                               dict(current_a=15, speed_mps=2.0, d_brake_m=0.55),
                                               dict(current_a=15, speed_mps=2.5, d_brake_m=0.70)])))
        t = load_brake_table(f)
    assert t[5.0] == [(1.5, 0.58)] and t[15.0] == [(2.0, 0.55), (2.5, 0.70)]
    assert d_brake(t, 5, 1.5) == (0.58, False) and abs(d_brake(t, 5, 0.75)[0] - 0.145) < 1e-12
    assert abs(d_brake(t, 15, 2.25)[0] - 0.625) < 1e-12 and d_brake(t, 15, 3.0)[1]
    assert abs(d_brake(t, 15, 3.0)[0] - 0.70 * 1.44) < 1e-12
    L, v, _ = brake_length(t, 15, 0.0, 0.0)
    assert v == 0.5 and abs(L - (0.05 + 0.55 / 16 + 0.15)) < 1e-12
    assert brake_length(t, 5, 0.0, 0.0, start_floor=False)[0] == LENGTH_MIN_M
    assert abs(brake_length(t, 15, 1.8, 2.0)[0] - (0.2 + 0.55 + 0.15)) < 1e-12        # max(commanded, measured)
    # sweep along the arc poses == the guard's own trajectory (blocking count) on random obstacles
    rng = np.random.default_rng(3)
    for _ in range(40):
        rr = np.full(1440, 4.0)
        k = rng.integers(500, 940)
        rr[k:k + 6] = rng.uniform(0.3, 1.6)
        sc = SimpleNamespace(angle_min=-math.pi, angle_increment=2 * math.pi / 1440, range_min=0.05, range_max=25.0,
                             ranges=rr)
        st, tr = rng.uniform(-0.3, 0.3), rng.uniform(0.3, 1.5)
        g = pg.swept_path_guard(sc, 1.0, st, lookahead_travel_m=tr)
        cx, cy, co, si = pg._trajectory(st, tr)
        p = sweep_poses(sc, np.column_stack([cx.ravel(), cy.ravel(), np.arctan2(si.ravel(), co.ravel())]))
        assert p['blocking_return_count'] == g['blocking_return_count'], (p, g['blocking_return_count'])
    # plan poses: a straight plan from (0, 0.1) of 3 m -> car pose first, then 0.04 m steps, short plan -> None
    q = plan_poses(np.arange(0, 3.01, 0.05), np.full(61, 0.1), 1.0)
    assert q[0].tolist() == [0.0, 0.0, 0.0] and abs(q[1][1] - 0.1) < 1e-12 and abs(q[-1][0] - 1.0) < 1e-9
    assert plan_poses(np.arange(0, 1.0, 0.05), np.zeros(20), 1.5) is None
    # box ray-cast: lidar at the origin looking +x, box 1.0..1.3 m ahead: the forward ray reads 1.0
    sc = SimpleNamespace(angle_min=-math.pi, angle_increment=2 * math.pi / 1440, range_min=0.05, range_max=25.0,
                         ranges=np.full(1440, 5.0, np.float32))
    rr = box_ranges(sc, (0.0, 0.0, 0.0), [(1.0, -0.15), (1.3, -0.15), (1.3, 0.15), (1.0, 0.15)])
    assert abs(rr[720] - 1.0) < 1e-6 and rr[0] == 5.0
    # iTTC: wall 1 m ahead at 2 m/s -> 0.5 s
    assert abs(ittc_min(SimpleNamespace(angle_min=-math.pi, angle_increment=2 * math.pi / 1440, range_min=0.05,
                                        range_max=25.0, ranges=np.where(np.arange(1440) == 720, 1.0, np.inf)), 2.0)[0]
               - 0.5) < 1e-9
    # 17 Dec length_is_total: the table value is the length (>= 0.20), v^2 outside, same as the guard module
    with tempfile.TemporaryDirectory() as td:
        f = Path(td) / 'bt.yaml'
        f.write_text(yaml.safe_dump(dict(length_is_total=True, rows=[
            dict(current_a=15, speed_mps=1.0, length_m=0.5), dict(current_a=15, speed_mps=1.5, length_m=0.5),
            dict(current_a=15, speed_mps=2.0, length_m=0.7), dict(current_a=15, speed_mps=2.5, length_m=0.8)],
            d_brake_rows=[dict(current_a=15, speed_mps=2.0, d_brake_m=0.55)])))
        tt = load_brake_table(f)
        assert tt.length_is_total and not t.length_is_total
        for v, want, ext in ((0.0, 0.2, False), (0.5, 0.2, False), (0.75, 0.28125, False), (1.25, 0.5, False),
                             (2.25, 0.75, False), (2.5, 0.8, False), (3.0, 1.152, True)):
            L, _, e = brake_length(tt, 15, v, v)
            assert abs(L - want) < 1e-9 and e == ext, (v, L, e)
            g = pg.brake_table_length(tt, 15, v, v)
            assert abs(g['length_m'] - L) < 1e-12 and g['extrapolated'] == e          # tool == guard module
        lt = length_table(tt, old_path=f)
        assert lt[-1][0] == 3.0 and abs(lt[-1][1][15.0][0] - 1.152) < 1e-9 and lt[-1][1][15.0][1]
        assert abs(lt[4][2][15.0][0] - (0.2 + 0.55 + 0.15)) < 1e-9                    # old rule from d_brake_rows
        assert fixed_length(0.7) == 0.80 and abs(fixed_length(2.0) - (0.2 + 4.0 / 4.4 + 0.15)) < 1e-12
    sv = sensor_verdict(0.70, 2.0, dict(measures=dict(wheels=[0.42, 0.44], ekf=[0.85, 0.92], rf2o=[0.79, 0.96],
                                                       lidar=[0.7, 0.78])))
    assert sv['wheels']['verdict'] == 'OK' and sv['ekf']['verdict'] == 'LATE' and sv['rf2o']['verdict'] == 'LATE'
    assert sensor_verdict(1.10, 2.0, dict(measures=dict(rf2o=[0.79, 0.96])))['rf2o']['verdict'] == 'LATE_VS_MAX'
    assert 'lidar' not in sv and sensor_verdict(None, 2.0, dict(measures=dict(ekf=[0.8, 0.9])))['ekf']['verdict'] == 'NO_STOP'
    rows = s3(t)
    assert all(r['ok']['S-a'] and r['ok']['S-b'] and r['ok']['S-c'] for r in rows), \
        [r for r in rows if not (r['ok']['S-a'] and r['ok']['S-b'] and r['ok']['S-c'])]
    print('PASS: guard_compare: brake table (largest row per speed, v^2 below / above with extrapolated, linear '
          'between, 0.5 m/s start floor, max(commanded, measured); 17 Dec length_is_total = the table value, >= 0.20, '
          'identical to physical_path_guard.brake_table_length, old rule from d_brake_rows; fixed-mode lengths; S2 '
          'sensor verdicts OK / LATE_VS_MAX / LATE / NO_STOP); sweep along poses == swept_path_guard on 40 '
          'random arc scenes; plan poses (car pose first, short plan -> arc fallback); box ray-cast; iTTC; S3: S-a / '
          'S-b / S-c pass the 0.50 m corridors / gap and stop in 0.30 m at 0.5 / 1.0 / 2.0 m/s. No ROS.')


# ---------------------------------------------------------------- main

def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', nargs='+')
    ap.add_argument('--evidence', default=str(Path.home() / 'Data' / 'real_car_evidence'))
    ap.add_argument('--cache')
    ap.add_argument('--out')
    ap.add_argument('--brake-table', default=str(BRAKE_TABLE_YAML))
    ap.add_argument('--s2', action='store_true', help='S2 injection only: --runs = one run per recorded speed')
    ap.add_argument('--s2-speeds', nargs='+', type=float, default=[0.5, 1.0, 2.0, 2.5, 3.0])
    ap.add_argument('--s2-gap', type=float, default=1.5, help='S2 box near face this far ahead of the bumper at the start '
                    '(m; no candidate can detect earlier than this)')
    ap.add_argument('--lengths', action='store_true', help='print the G1 length table (5 / 15 A) vs the fixed mode')
    a = ap.parse_args()
    table = load_brake_table(a.brake_table)
    if a.lengths:
        print_lengths(length_table(table, old_path=a.brake_table), table.length_is_total)
        return 0
    if not (a.runs and a.cache and a.out):
        ap.error('--runs, --cache and --out are required (except with --lengths / --self-test)')
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if a.s2:
        by = {}
        for r in a.runs:
            c, m = extract(r, a.cache)
            run = Run(c, m, a.evidence)
            by[float(run.meta['speed'])] = (run, 15.0 if float(run.meta['speed']) >= 2.0 else 5.0)
        rows = s2(by, table, speeds=a.s2_speeds, evidence=a.evidence, gap_m=a.s2_gap)
        (out / 's2.json').write_text(json.dumps(rows, indent=1, default=float))
        print('-> %s/s2.json' % out)
        return 0
    s1 = []
    for r in a.runs:
        c, m = extract(r, a.cache)
        run = Run(c, m, a.evidence)
        res = s1_run(run, table)
        s1.append(res)
        print(json.dumps(dict(run=res['run'], drive_min=res['drive_min'],
                              stops={k: len(v) for k, v in res['episodes'].items()})), flush=True)
    (out / 's1.json').write_text(json.dumps(s1, indent=1, default=float))
    s3rows = s3(table)
    (out / 's3.json').write_text(json.dumps(s3rows, indent=1))
    print('-> %s/s1.json, s3.json' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
