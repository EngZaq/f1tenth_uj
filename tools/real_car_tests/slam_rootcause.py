#!/usr/bin/env python3
"""Why does slam_toolbox fail on our tracks? OFFLINE root-cause tests (Moatasem, 19 Dec), laptop only, no car.

Every build: build_map.sh <run copy> --ekf-bag <maps_sweep_<run>_base/rebuild/ekf/bag_ekf> (the UNCORRECTED C1 EKF of
the 18 Dec sweep, no gyro scale) --maps-only --monitor --rate R --slam-yaml <variant>, tag rc_<run>_<variant>.
The repo slam_toolbox.yaml is never edited: a variant = the repo yaml with only the listed lines replaced.
--monitor = slam_replay_monitor.py: scans delivered / received, graph nodes (/pose), late nodes (the scan
slam_toolbox should have taken by its time gate + travel rule never reached it), relay delay, /clock, CPU.

Variants (name -> yaml changes, rate); '<variant>_r<N>' = the same build again (repeatability):
  r10     baseline, rate 1.0          r05 / r025   baseline, rate 0.5 / 0.25           (Test 2)
  trav02  minimum_travel_distance / heading 0.2                                       (Test 3 b)
  time0   minimum_time_interval 0.0 (travel 0.1 unchanged): the gate that limits nodes  (Test 3, added)
  range4 / range8   max_laser_range 4 / 8 m (repo 20)                                 (Test 4)
  odomloop          Ahmad's odom_loop_map (worktree, unmodified) on the same uncorrected EKF (drift_calib.build_odom)
Test 3 a (travel 0.1 / 0.1) = the repo yaml = r10; Test 3 c = (a) + rate 0.5 = r05.
Scores: slam_sweep.score (lap gate, end error vs the true end, max jump vs the EKF, Ceres closures, walls) and
drift_calib.labels (clean / doubled / false jump / refused; visual_verdicts.json in --out overrides by eye).

  slam_rootcause.py run    --variants r10 r05 ... [--runs ID ...] [--force] [--odom-repo DIR]
  slam_rootcause.py report [--variants ...] [--runs ...]     (Test 1 table, lines per run per variant, json)
  slam_rootcause.py render [--variants ...] [--runs ...]     (per-run x3 PNG + overview in --out)
  slam_rootcause.py scancheck --runs ID --at 55 56 57        (Test 4 picture: scans on the map, ranges)
  slam_rootcause.py --self-test
"""
import argparse
import json
import math
import os
import re
import shutil
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import drift_calib as dc  # noqa: E402
import slam_replay_monitor as mon  # noqa: E402
import slam_sweep as ss  # noqa: E402

EVID = ss.EVID
OUT = EVID / 'slam_rootcause_20261219'
SCRATCH = Path(os.environ.get('RC_SCRATCH', '/tmp/slam_rootcause'))
V3 = ('20261217_151546', '20261217_145105', '20261217_143540')
HAIRPIN = (50.0, 62.0)
VARIANTS = {
    'r10': ({}, 1.0, 'baseline r1.0'),
    'r05': ({}, 0.5, 'baseline r0.5'),
    'r025': ({}, 0.25, 'baseline r0.25'),
    'trav02': (dict(minimum_travel_distance=0.2, minimum_travel_heading=0.2), 1.0, 'travel0.2'),
    'time0': (dict(minimum_time_interval=0.0), 1.0, 'time gate 0 (travel0.1)'),
    'range4': (dict(max_laser_range=4.0), 1.0, 'max range 4 m'),
    'range8': (dict(max_laser_range=8.0), 1.0, 'max range 8 m'),
}
# 19 Dec, after Test 1-3: the /scan stream itself modified (copy of the EKF bag; TF / EKF untouched; repo yaml, rate 1)
SCAN_MOD = {
    'ang100': dict(scale=1.0),          # control: same bearings, standard convention angle_max = min + (n-1) inc
    'ang102': dict(scale=1.02),         # bearings x 1.02 (a 2 % angular scale of the LiDAR)
    'ang098': dict(scale=0.98),
    'tm50': dict(shift=-0.05),          # scan header stamps 50 ms earlier than recorded (vs the EKF TF)
    'tp50': dict(shift=0.05),
    'yawp15': dict(yaw_beams=6),        # LiDAR yaw +1.5 deg vs base_link (ranges rolled by 6 beams of 0.25 deg; the
    'yawm15': dict(yaw_beams=-6),       # same as a base_link -> laser yaw in tf_static), -1.5 deg
    'yawp25': dict(yaw_beams=10),       # +2.5 deg
}
for _k in SCAN_MOD:
    VARIANTS[_k] = ({}, 1.0, _k + ' ' + ', '.join('%s %g' % kv for kv in SCAN_MOD[_k].items()))
# 19 Dec, after the yaw test: karto's odometry prior made stronger (the sequential matcher multiplies the response by
# max(1 - 0.2 d^2 / distance_variance, min_distance) * max(1 - 0.2 dth^2 / angle_variance, min_angle): with the repo's
# 0.5 / 1.0 / 0.5 / 0.9 the EKF prior barely counts); y15* = the same on the yawp15 scans (LiDAR yaw +1.5 deg)
ODOMW = dict(distance_variance_penalty=0.0025, angle_variance_penalty=0.0003, minimum_distance_penalty=0.3,
             minimum_angle_penalty=0.5)
ODOMW2 = dict(distance_variance_penalty=0.00025, angle_variance_penalty='0.00003',   # str: no 3e-05 in the yaml
              minimum_distance_penalty=0.3, minimum_angle_penalty=0.5)
VARIANTS['odomw'] = (ODOMW, 1.0, 'odom prior x200 (var 0.0025 / 0.0003)')
VARIANTS['odomw2'] = (ODOMW2, 1.0, 'odom prior x2000 (var 0.00025 / 0.00003)')
VARIANTS['y15odw'] = (ODOMW, 1.0, 'yaw +1.5 + odom prior x200')
VARIANTS['y15odw2'] = (ODOMW2, 1.0, 'yaw +1.5 + odom prior x2000')
# then the loop closure: its matcher has no odometry penalty and searches loop_search_space_dimension (8 m) around
# candidates within loop_search_maximum_distance (3 m); LC1 lets it move a pose by <= 0.5 m only
LC1 = dict(loop_search_space_dimension=1.0, loop_search_maximum_distance=1.0)
# (no do_loop_closing variant: hall_loop_map passes -p do_loop_closing:=true for its lc_on build, over the yaml)
VARIANTS['y15lc1'] = (dict(ODOMW, **LC1), 1.0, 'yaw +1.5 + odom x200 + loop search 1 m')
VARIANTS['odlc1'] = (dict(ODOMW, **LC1), 1.0, 'odom x200 + loop search 1 m')
# LC1 accepts no closure at all (a 1 m candidate radius holds < loop_match_minimum_chain_size 10 nodes at 0.25 m per
# node): keep the candidate distance (3 / 2 m) and narrow only the search window to +-0.5 m
VARIANTS['odls1'] = (dict(ODOMW, loop_search_space_dimension=1.0), 1.0, 'odom x200 + loop window 1 m (cand. 3 m)')
VARIANTS['odls1d2'] = (dict(ODOMW, loop_search_space_dimension=1.0, loop_search_maximum_distance=2.0), 1.0,
                       'odom x200 + loop window 1 m, cand. 2 m')
VARIANTS['y15ls1'] = (dict(ODOMW, loop_search_space_dimension=1.0), 1.0, 'yaw +1.5 + odom x200 + loop window 1 m')
# robustness of the candidate fix ODLS = odls1d2: perturbed inputs (scan stamps +50 ms, LiDAR yaw -1.5 deg, the
# kg 1.0125 EKF) and the current yaml's travel / time gates changed
ODLS = dict(ODOMW, loop_search_space_dimension=1.0, loop_search_maximum_distance=2.0)
VARIANTS['ls_tp50'] = (ODLS, 1.0, 'fix on scans +50 ms')
VARIANTS['ls_ym15'] = (ODLS, 1.0, 'fix on LiDAR yaw -1.5')
VARIANTS['ls_kg'] = (ODLS, 1.0, 'fix on the kg 1.0125 EKF')
VARIANTS['ls_time0'] = (dict(ODLS, minimum_time_interval=0.0), 1.0, 'fix + time gate 0')
VARIANTS['lsrate05'] = (ODLS, 0.5, 'fix r0.5')
KG_EKF = ('ls_kg',)
SCAN_OF = {'y15odw': 'yawp15', 'y15odw2': 'yawp15', 'y15lc1': 'yawp15', 'y15ls1': 'yawp15',   # variant -> SCAN_MOD bag
           'ls_tp50': 'tp50', 'ls_ym15': 'yawm15'}
WARN = {'queue full': 'queue is full', 'earlier than TF cache': 'earlier than all the data',
        'no odom pose': 'Failed to compute odom pose', 'extrapolation': 'xtrapolation',
        'TF jump back': 'jump back in time', 'karto exception': 'karto::Exception'}


def base_name(v):
    """'r10_r2' -> 'r10'"""
    return re.sub(r'_r\d+$', '', v)


def spec(v):
    b = base_name(v)
    if b == 'odomloop':
        return None
    if b not in VARIANTS:
        raise SystemExit('unknown variant %r (known: %s, odomloop; _r<N> = repeat)' % (v, ', '.join(VARIANTS)))
    return VARIANTS[b]


def title(v):
    b = base_name(v)
    t = 'Ahmad odomloop (uncorr.)' if b == 'odomloop' else VARIANTS[b][2]
    return t + ('' if b == v else ' #' + v.rsplit('_r', 1)[1])


def out_of(run, v):
    return EVID / ('maps_rc_%s_%s' % (run, v))


def base_bag(run):
    return ss.out_of(run, 'base') / 'rebuild' / 'ekf' / 'bag_ekf'


def ekf_of(run, v):
    """The EKF bag a variant is built on and scored against: base_bag, or for KG_EKF variants the 18 Dec gyro-scaled
    (kg 1.0125) EKF bag of drift_calib (a robustness check: an EKF with a 1.25 % heading-scale error)."""
    return dc.corr_bag(run) if base_name(v) in KG_EKF else base_bag(run)


def scan_bag(run, v):
    """The EKF bag the variant replays: base_bag, or for SCAN_MOD variants a copy with /scan modified (cached)."""
    b = SCAN_OF.get(base_name(v), base_name(v))
    mod = SCAN_MOD.get(b)
    if not mod:
        return ekf_of(run, v)
    dst = SCRATCH / 'bags' / ('%s_%s' % (run, b))
    if (dst / 'metadata.yaml').exists():
        return dst
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import LaserScan
    if dst.exists():
        shutil.rmtree(dst)
    dst.parent.mkdir(parents=True, exist_ok=True)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(base_bag(run)), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(dst), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for t in r.get_all_topics_and_types():
        w.create_topic(t)
    while r.has_next():
        topic, raw, t_ns = r.read_next()
        if topic == '/scan':
            raw = serialize_message(modify_scan(deserialize_message(raw, LaserScan), **mod))
        w.write(topic, raw, t_ns)
    del w
    (dst / 'scan_mod.json').write_text(json.dumps(dict(source=str(base_bag(run)), **mod)))
    return dst


def modify_scan(m, scale=None, shift=None, yaw_beams=None):
    """scale: bearings x scale about 0 (forward), written in the standard convention angle_max = angle_min +
    (n - 1) * angle_increment; shift: header stamp + shift s; yaw_beams k: the reading at bearing b is labelled
    b + k * angle_increment (ranges / intensities rolled by k, angle_min / max unchanged: a LiDAR yaw of k beams)."""
    if yaw_beams:
        m.ranges = list(m.ranges[-yaw_beams:]) + list(m.ranges[:-yaw_beams])
        if len(m.intensities) == len(m.ranges):
            m.intensities = list(m.intensities[-yaw_beams:]) + list(m.intensities[:-yaw_beams])
    if scale is not None:
        n = len(m.ranges)
        inc = m.angle_increment * scale
        m.angle_min = m.angle_min * scale
        m.angle_increment = inc
        m.angle_max = m.angle_min + (n - 1) * inc
    if shift:
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 + shift
        m.header.stamp.sec = int(math.floor(t))
        m.header.stamp.nanosec = int(round((t - math.floor(t)) * 1e9)) % 1000000000
    return m


def write_yaml(v):
    SCRATCH.mkdir(parents=True, exist_ok=True)
    p = SCRATCH / ('%s.yaml' % base_name(v))
    p.write_text(ss.variant_text(ss.REPO_YAML.read_text(), spec(v)[0], base_name(v)))
    return p


def gates(v):
    """(minimum_time_interval, minimum_travel_distance) of the variant's yaml (for the late-node check)."""
    t = ss.variant_text(ss.REPO_YAML.read_text(), spec(v)[0], 'x')
    import hall_loop_map as hlm
    p = SCRATCH / '_gates.yaml'
    SCRATCH.mkdir(parents=True, exist_ok=True)
    p.write_text(t)
    return hlm.yaml_value(p, 'minimum_time_interval', 0.0), hlm.yaml_value(p, 'minimum_travel_distance', 0.5)


# ---------------------------------------------------------------- builds

def build(run, v, force, odom_repo=None):
    out = out_of(run, v)
    if (out / 'sweep_build.json').exists() and not force:
        print('  %s: built already (--force to redo)' % out.name)
        return
    if base_name(v) == 'odomloop':
        if not odom_repo:
            raise SystemExit('odomloop needs --odom-repo (worktree of ahmad/mapping-odom-loop-20261217)')
        dc.SCRATCH = SCRATCH
        dc.build_odom(run, force, odom_repo, out=out, k=1.0, ekf_bag=base_bag(run))
        return
    src = ss.run_copy(run)
    bag_s = ss.bag_seconds(src)
    _, rate, _ = spec(v)
    cmd = ['bash', HERE / 'build_map.sh', src, '--tag', out.name[len('maps_'):], '--no-jetson', '--force',
           '--maps-only', '--monitor', '--ekf-bag', scan_bag(run, v), '--slam-yaml', write_yaml(v), '--rate', repr(rate)]
    timeout = 3 * bag_s / rate + 90          # the rule: a replay over 3x the bag length (rate-adjusted) is killed
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    print('  %s (bag %.0f s, rate %g, timeout %.0f s) ...' % (out.name, bag_s, rate, timeout), flush=True)
    rc, wall = dc.timed(cmd, out / 'build_map.out', timeout)
    txt = (out / 'build_map.out').read_text(errors='replace')
    m = re.search(r'\(2 EKF \+ SLAM: (\d+) s\)', txt)
    meta = dict(status='ok' if rc is not None else 'timeout', rc=rc, wall_s=round(wall, 1),
                replay_s=int(m.group(1)) if m else None, bag_s=bag_s, rate=rate, cmd=[str(c) for c in cmd],
                ekf_bag=str(scan_bag(run, v)))
    (out / 'sweep_build.json').write_text(json.dumps(meta, indent=1))
    r = score(run, v)
    print('    rc %s, %.0f s: %s | %s' % (rc, wall, dc.line_of(r), mon_line(r)), flush=True)


# ---------------------------------------------------------------- scores

def warnings(log):
    txt = Path(log).read_text(errors='replace') if Path(log).exists() else ''
    return {k: txt.count(p) for k, p in WARN.items()}


def score(run, v):
    out = out_of(run, v)
    if base_name(v) == 'odomloop':
        return dc.score_odom(run, out, base_bag(run))
    r = ss.score(run, v, out=out, bag_ekf=ekf_of(run, v))
    work = out / 'rebuild' / 'ekf' / 'work'
    r['warnings'] = warnings(work / 'lc_on_slam.log')
    try:
        hl = json.loads((out / 'rebuild' / 'ekf' / 'hall_loop_map.json').read_text())
        r['scans_bag'] = hl.get('scans_bag')
    except (OSError, ValueError):
        pass
    traj_p0 = out / 'rebuild' / 'ekf' / 'map_lc_on_trajectory.csv'
    ref_p = out_of(run, 'odomloop') / 'rebuild' / 'odom' / 'map_odom_trajectory.csv'
    if traj_p0.exists():
        r['heading_drift'] = heading_drift(ss.read_csv(traj_p0), ss.ekf_odom(ekf_of(run, v)),
                                           ss.read_csv(ref_p) if ref_p.exists() else None)
    csv_p = work / 'lc_on_monitor.csv'
    traj_p = out / 'rebuild' / 'ekf' / 'map_lc_on_trajectory.csv'
    if csv_p.exists() and traj_p.exists():
        t0 = ss.read_csv(traj_p)[0][0]
        ti, tr = gates(v)
        r['monitor'] = mon.summarize(mon.load(csv_p), r.get('scans_bag'), t0=t0,
                                     window=HAIRPIN if run in V3 else None, odom=ss.ekf_odom(ekf_of(run, v)),
                                     min_interval=ti, min_travel=tr)
        r['node_drift'] = node_drift(ss.read_csv(traj_p), ss.ekf_odom(ekf_of(run, v)),
                                     r['monitor'].get('node_times_s') or [])
    return r


def node_drift(traj, odom, node_times, after=0.3):
    """Per graph node, before the first jump > 0.25 m: the slam step (node i -> i+1, sampled `after` s past each node,
    i.e. after map -> odom moved) minus the EKF step, in each one's own body frame. lateral_pct = sum of the sideways
    difference / EKF path (-2.5 = slam moves 2.5 cm right per metre: the LiDAR yaw signature), along_pct the same
    along the path, heading_deg its total, deg_per_node = heading_deg / nodes (only the totals are robust: a fit
    per node vs per degree turned is ill-conditioned on a lap that turns ~3 deg per node one way)."""
    import numpy as np
    tr, od = np.array(traj), np.array(odom)
    t0 = tr[0, 0]
    tj = next((j[0] for j in ss.jumps(traj, odom) if j[3] > 0.25), tr[-1, 0]) - t0
    nt = np.array([t for t in node_times if t < tj - 2 * after])
    if len(nt) < 6:
        return {}

    def pose(a, t):
        return (np.interp(t, a[:, 0] - t0, a[:, 1]), np.interp(t, a[:, 0] - t0, a[:, 2]),
                np.interp(t, a[:, 0] - t0, np.unwrap(a[:, 3])))

    (sx, sy, sth), (ox, oy, oth) = pose(tr, nt + after), pose(od, nt + after)

    def body(x, y, th):
        dx, dy = np.diff(x), np.diff(y)
        return np.cos(th[:-1]) * dx + np.sin(th[:-1]) * dy, -np.sin(th[:-1]) * dx + np.cos(th[:-1]) * dy

    (sa, sl), (oa, ol) = body(sx, sy, sth), body(ox, oy, oth)
    path = float(np.hypot(np.diff(ox), np.diff(oy)).sum())
    dd = np.diff(sth) - np.diff(oth)
    return dict(until_s=round(tj, 1), nodes=int(len(dd)), ekf_path_m=round(path, 2),
                lateral_m=round(float((sl - ol).sum()), 3), lateral_pct=round(100 * float((sl - ol).sum()) / path, 2),
                along_pct=round(100 * float((sa - oa).sum()) / path, 2),
                heading_deg=round(math.degrees(float(dd.sum())), 1),
                deg_per_node=round(math.degrees(float(dd.mean())), 3))


def heading_drift(traj, odom, ref=None, at=(20.0, 50.0)):
    """Front-end drift BEFORE the first loop closure (first jump > 0.25 m): slam heading - EKF odom heading per degree
    the EKF turned (least squares over 1 s windows; -0.02 = slam turns 2 % less) and the total; with ref (a reference
    trajectory, e.g. the odomloop map's) the position / heading error vs it at the given seconds."""
    import numpy as np
    s = np.array(traj)
    od = np.array(odom)
    t0 = s[0, 0]
    js = ss.jumps(traj, odom)
    tj = next((j[0] for j in js if j[3] > 0.25), s[-1, 0])
    oy = np.interp(s[:, 0], od[:, 0], np.unwrap(od[:, 3]))
    d = np.unwrap(s[:, 3]) - oy
    k = s[:, 0] < tj - 0.2
    t, dd, yy = s[k, 0], d[k] - d[0], oy[k]
    rows = []
    for a in np.arange(t[0], t[-1] - 1.0, 1.0):
        i, j = np.searchsorted(t, a), np.searchsorted(t, a + 1.0)
        if j - i >= 3:
            rows.append((yy[j - 1] - yy[i], dd[j - 1] - dd[i]))
    out = dict(until_s=round(tj - t0, 1))
    if len(rows) > 5:
        R = np.array(rows)
        out['per_deg_turned'] = round(float(np.linalg.lstsq(np.c_[R[:, 0], np.ones(len(R))], R[:, 1], rcond=None)[0][0]),
                                      4)
        out['total_deg'] = round(float(np.degrees(dd[-1])), 1)
        out['turned_deg'] = round(float(np.degrees(yy[-1] - yy[0])), 0)
    if ref:
        rt = [p[0] for p in ref]
        st = [p[0] for p in traj]
        for a in at:
            p, q = ss.interp(traj, st, t0 + a), ss.interp(ref, rt, t0 + a)
            if p and q:
                out['vs_ref_%.0fs' % a] = [round(math.hypot(p[0] - q[0], p[1] - q[1]), 2),
                                           round(math.degrees(ss.wrap(p[2] - q[2])), 1)]
    return out


def mon_line(r):
    m = r.get('monitor')
    if not m:
        return 'no monitor'
    s = 'scans %s/%s/>=%s, nodes %d (late %d, %d scans)' % (
        r.get('scans_bag'), m['scans_delivered'], m['scans_received'], m['nodes'], m.get('nodes_late', 0),
        m.get('scans_skipped_at_nodes', 0))
    if m.get('nodes_in_window') is not None:
        s += ', hairpin nodes %d' % m['nodes_in_window']
    if m.get('cpu_pct'):
        s += ', cpu %.0f/%.0f %%' % (m['cpu_pct']['mean'], m['cpu_pct']['max'])
    if m.get('node_latency_ms'):
        s += ', node %.0f/%.0f ms' % (m['node_latency_ms']['median'], m['node_latency_ms']['max'])
    h = r.get('heading_drift') or {}
    if 'per_deg_turned' in h:
        s += ', heading %+.1f%% of turn (%+.1f deg by %.0f s)' % (100 * h['per_deg_turned'], h['total_deg'], h['until_s'])
    if h.get('vs_ref_50s'):
        s += ', vs odomloop @50 s %.2f m/%+.0f deg' % tuple(h['vs_ref_50s'])
    d = r.get('node_drift') or {}
    if d:
        s += ', per node: lateral %+.1f%% of path, %+.3f deg/node' % (d['lateral_pct'], d['deg_per_node'])
    return s


def repeat_spread(rows):
    """[score dicts of the same run / input] -> spread of end error, lap, max jump, closures, node times."""
    out = dict(n=len(rows))
    for k, f in (('end_err_m', lambda r: r.get('end_err_m')), ('lap_m', lambda r: (r.get('lap') or {}).get('d_m')),
                 ('jump_max_m', lambda r: (r.get('jump_max_m') or {}).get('m'))):
        v = [f(r) for r in rows if f(r) is not None]
        out[k] = [round(x, 3) for x in v]
        out[k + '_spread'] = round(max(v) - min(v), 3) if v else None
    out['closures'] = [[(c['t_s'], c['jump_m']) for c in r.get('closures') or []] for r in rows]
    nt = [(r.get('monitor') or {}).get('node_times_s') for r in rows]
    if all(nt) and len(nt) > 1:
        ref = nt[0]
        out['node_times_equal'] = [x == ref for x in nt[1:]]
        div = []
        for x in nt[1:]:
            k = next((i for i, (a, b) in enumerate(zip(ref, x)) if abs(a - b) > 1e-3), None)
            div.append(None if k is None else round(min(ref[k], x[k]), 2))
        out['first_node_difference_s'] = div
    return out


def report(runs, variants, json_out):
    table = {(run, v): score(run, v) for run in runs for v in variants}
    vis = dc.visual(Path(json_out).parent)
    print('## Test 1: scans in -> delivered -> received by slam_toolbox (>=) -> graph nodes; warnings (throttled '
          'log lines); timing')
    print('| run / build | scans bag | delivered | received >= | nodes | late nodes (scans) | hairpin nodes | '
          'warnings | relay ms med/p95/max | clock sim/wall, max gap ms | CPU % mean/max | node ms med/max |')
    print('|---' * 12 + '|')
    for run in runs:
        for v in [x for x in variants if base_name(x) in ('r10', 'r05', 'r025')]:
            r, m = table[(run, v)], table[(run, v)].get('monitor') or {}
            w = ', '.join('%s %d' % (k, n) for k, n in (r.get('warnings') or {}).items() if n) or '-'
            rl, ck, cp, nl = m.get('relay_ms') or {}, m.get('clock') or {}, m.get('cpu_pct') or {}, \
                m.get('node_latency_ms') or {}
            print('| %s %s | %s | %s | %s | %s | %s (%s) | %s | %s | %s/%s/%s | %s, %s | %s/%s | %s/%s |' % (
                run[-6:], v, r.get('scans_bag'), m.get('scans_delivered'), m.get('scans_received'), m.get('nodes'),
                m.get('nodes_late'), m.get('scans_skipped_at_nodes'), m.get('nodes_in_window', '-'), w,
                rl.get('median'), rl.get('p95'), rl.get('max'), ck.get('sim_per_wall'), ck.get('max_wall_gap_ms'),
                cp.get('mean'), cp.get('max'), nl.get('median'), nl.get('max')))
    print('\nOld 18 Dec sweep baseline logs (maps_sweep_<run>_base, no monitor):')
    for run in runs:
        w = warnings(ss.out_of(run, 'base') / 'rebuild' / 'ekf' / 'work' / 'lc_on_slam.log')
        print('  %s: %s' % (run, ', '.join('%s %d' % (k, n) for k, n in w.items() if n) or '-'))
    reps = {}
    for run in runs:
        rv = [v for v in variants if base_name(v) == 'r10']
        if len(rv) > 1:
            rows = [table[(run, v)] for v in rv]
            old = [ss.score(run, c) for c in ('base', 'base_r2') if (ss.out_of(run, c) / 'sweep_build.json').exists()]
            reps[run] = dict(new=repeat_spread(rows), old_sweep=repeat_spread(old) if old else None)
            print('\nRepeatability %s, %d new builds (same bag_ekf, same yaml): %s' % (run, len(rows),
                                                                                    json.dumps(reps[run]['new'])))
            if old:
                print('  old sweep base / base_r2: %s' % json.dumps(reps[run]['old_sweep']))
    print('\n## Lines per run per variant')
    for run in runs:
        print(run)
        for v in variants:
            r = table[(run, v)]
            eye = vis.get('%s %s' % (run, v))
            ln = dc.line_of(r) if run in V3 else re.sub(r'; hairpin false closure \w+', '', dc.line_of(r))
            print('  %-26s %s%s | %s' % (title(v), ('[eye: %s] ' % eye) if eye else '', ln, mon_line(r)))
    Path(json_out).write_text(json.dumps(dict(runs=runs, variants=variants, results=list(table.values()),
                                              repeat=reps, labels={'%s %s' % k: dc.labels(x) for k, x in table.items()}),
                                         indent=1, default=str))
    return table


# ---------------------------------------------------------------- Test 4: scans on the map

def scancheck(run, at, out_dir, variant='odomloop'):
    """Scans at the given seconds (after the trajectory start) drawn on the variant's map at the SLAM pose; per scan:
    points within 0.15 m of an occupied cell of the island / outer walls, and points beyond 3 m (seen through)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    import analyze as A
    o = out_of(run, variant)
    m = dc.load_map(o)
    traj = dc.traj_of(run, variant, out_of)
    data = A.read_bag(base_bag(run))
    lx = 0.215
    for _, msg in data.get('/tf_static') or []:
        for tr in msg.transforms:
            if tr.child_frame_id.lstrip('/') == 'laser':
                lx = float(tr.transform.translation.x)
    scans = [(mm.header.stamp.sec + mm.header.stamp.nanosec * 1e-9, mm) for _, mm in data['/scan']]
    t0 = traj[0][0]
    ts = [p[0] for p in traj]
    img, res, (ox, oy) = m
    h, w = img.shape
    occ = np.argwhere(img < 128)
    from scipy.spatial import cKDTree
    occ_xy = np.c_[ox + (occ[:, 1] + 0.5) * res, oy + (h - occ[:, 0] - 0.5) * res]
    tree = cKDTree(occ_xy)
    fig, axes = plt.subplots(1, len(at), figsize=(9 * len(at), 9), dpi=100, squeeze=False)
    stats = []
    for ax, a in zip(axes[0], at):
        st, msg = min(scans, key=lambda s: abs(s[0] - (t0 + a)))
        pose = ss.interp(traj, ts, st)
        r = np.asarray(msg.ranges, float)
        ang = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        px, py = r[ok] * np.cos(ang[ok]) + lx, r[ok] * np.sin(ang[ok])
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        X, Y = pose[0] + c * px - s_ * py, pose[1] + s_ * px + c * py
        d, _ = tree.query(np.c_[X, Y])
        far = r[ok] > 3.0
        on_wall = d < 0.15
        stats.append(dict(t_s=round(st - t0, 2), points=int(ok.sum()), beyond_3m=int(far.sum()),
                          beyond_3m_share=round(float(far.mean()), 3), on_map_walls=int(on_wall.sum()),
                          off_map=int((~on_wall).sum()), max_range_m=round(float(r[ok].max()), 2),
                          returns_share=round(float(ok.mean()), 3)))
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
                  extent=(ox, ox + w * res, oy, oy + h * res))
        ax.scatter(X[~far], Y[~far], s=6, c='#1e88e5', label='<= 3 m')
        ax.scatter(X[far], Y[far], s=10, c='#d50000', label='> 3 m (%d)' % far.sum())
        ax.plot(pose[0], pose[1], 'o', ms=12, mfc='none', mec='#00c853', mew=3)
        ax.arrow(pose[0], pose[1], 0.4 * c, 0.4 * s_, width=0.03, color='#00c853')
        ax.set_xlim(pose[0] - 6, pose[0] + 6)
        ax.set_ylim(pose[1] - 6, pose[1] + 6)
        ax.set_aspect('equal')
        ax.set_title('%s  t = %.1f s (%s map)\n%d returns, %d beyond 3 m, %d off the map walls' % (
            run, st - t0, variant, ok.sum(), far.sum(), (~on_wall).sum()), fontsize=20, weight='bold')
        ax.legend(fontsize=14, loc='upper right')
    out_dir.mkdir(parents=True, exist_ok=True)
    p = out_dir / ('scancheck_%s_%s.png' % (run, variant))
    fig.tight_layout()
    fig.savefig(p)
    plt.close(fig)
    print('-> %s' % p)
    print(json.dumps(stats, indent=1))
    return stats


# ---------------------------------------------------------------- self-test

def self_test():
    assert base_name('r10_r3') == 'r10' and base_name('time0') == 'time0' and spec('r05')[1] == 0.5
    assert title('r10_r2') == 'baseline r1.0 #2' and title('odomloop').startswith('Ahmad')
    t = ss.variant_text(ss.REPO_YAML.read_text(), spec('time0')[0], 'time0')
    assert re.search(r'(?m)^\s*minimum_time_interval: 0.0   # slam_sweep time0$', t)
    assert len(t.splitlines()) == len(ss.REPO_YAML.read_text().splitlines())
    for v in VARIANTS:
        ss.variant_text(ss.REPO_YAML.read_text(), spec(v)[0], v)       # every key present exactly once
    assert gates('r10') == (0.5, 0.1) and gates('time0') == (0.0, 0.1) and gates('trav02') == (0.5, 0.2)
    rows = [dict(end_err_m=0.5, lap=dict(d_m=0.1), jump_max_m=dict(m=0.8), closures=[dict(t_s=56.0, jump_m=0.8)],
                 monitor=dict(node_times_s=[1.0, 1.5, 2.0])),
            dict(end_err_m=0.7, lap=dict(d_m=0.2), jump_max_m=dict(m=0.3), closures=[],
                 monitor=dict(node_times_s=[1.0, 1.5, 2.03]))]
    s = repeat_spread(rows)
    assert s['end_err_m_spread'] == 0.2 and s['node_times_equal'] == [False] and s['first_node_difference_s'] == [2.0]
    try:
        spec('nope')
        raise AssertionError('unknown variant accepted')
    except SystemExit:
        pass
    od = [(10.0 + 0.05 * i, 0.025 * i, 0.0, 0.0) for i in range(400)]                # 0.5 m/s straight, 20 Hz
    sl = [(t, x, -0.03 * x, 0.0) for t, x, y, th in od]                              # slam drifts 3 cm right per m
    nd = node_drift(sl, od, [0.5 * k for k in range(1, 38)])
    assert abs(nd['lateral_pct'] + 3.0) < 0.05 and abs(nd['along_pct']) < 0.05 and nd['heading_deg'] == 0.0, nd
    from sensor_msgs.msg import LaserScan
    m = LaserScan()
    m.angle_min, m.angle_max, m.angle_increment = -math.pi, math.pi, 2 * math.pi / 1440
    m.ranges = [1.0] * 1440
    m.header.stamp.sec, m.header.stamp.nanosec = 100, 990000000
    k = modify_scan(m, scale=1.02, shift=0.05)
    assert abs(k.angle_increment - 1.02 * 2 * math.pi / 1440) < 1e-12 and abs(k.angle_min + 1.02 * math.pi) < 1e-12
    assert abs(k.angle_max - (k.angle_min + 1439 * k.angle_increment)) < 1e-12
    assert k.header.stamp.sec == 101 and abs(k.header.stamp.nanosec - 40000000) <= 1
    m.ranges = [float(i) for i in range(1440)]
    k = modify_scan(m, yaw_beams=6)
    assert k.ranges[6] == 0.0 and k.ranges[0] == 1434.0 and len(k.ranges) == 1440
    print('PASS: slam_rootcause: scan modifier (bearing scale in the standard convention, stamp shift across a second, yaw roll); '
          'node drift (3 % sideways), variants (yaml lines only, every key once), repeat names, gates for the late-node '
          'check, repeat spread incl. the first differing node.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', choices=['run', 'report', 'render', 'scancheck'])
    ap.add_argument('--runs', nargs='+', default=ss.RUNS)
    ap.add_argument('--variants', nargs='+', default=['r10'])
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--odom-repo', default=os.environ.get('ODOM_REPO'))
    ap.add_argument('--out', default=str(OUT))
    ap.add_argument('--at', nargs='+', type=float, default=[55.0, 56.0, 57.0])
    ap.add_argument('--map', default='odomloop', help='scancheck: the variant whose map / poses are used')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if a.cmd is None:
        ap.error('run, report, render, scancheck or --self-test')
    for v in a.variants:
        if base_name(v) != 'odomloop':
            spec(v)
    out = Path(a.out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    if a.cmd == 'scancheck':
        for run in a.runs:
            scancheck(run, a.at, out, a.map)
        return 0
    if a.cmd == 'run':
        t0 = time.monotonic()
        for v in a.variants:
            print('== %s' % v, flush=True)
            for run in a.runs:
                build(run, v, a.force, a.odom_repo)
        print('total %.0f s' % (time.monotonic() - t0))
        return 0
    table = report(a.runs, a.variants, out / ('report_%s.json' % '_'.join(a.variants)))
    if a.cmd == 'render':
        dc.render(a.runs, table, out, cols=a.variants, out_fn=out_of, titles={v: title(v) for v in a.variants},
                  prefix='slam_rootcause', run_note='uncorrected EKF, maps only',
                  overview_title='slam_toolbox root cause (offline, uncorrected EKF): ' + ' | '.join(
                      title(v) for v in a.variants))
    return 0


if __name__ == '__main__':
    sys.exit(main())
