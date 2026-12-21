#!/usr/bin/env python3
"""slam_toolbox parameter sweep, OFFLINE (Moatasem, 18 Dec): which smallest change of config/slam_toolbox.yaml fixes the
17 Dec hairpin snap / false loop closures without breaking the maps that already worked.

For every run x config: build_map.sh <run copy> --tag sweep_<run>_<config> --no-jetson --slam-yaml <variant yaml>
(ROS_DOMAIN_ID 89, use_sim_time, /tf_bag relay, --rate 1.0: all unchanged, see hall_loop_map.py). The repo yaml is
never edited: each variant = the repo yaml with only the listed lines replaced, written to /tmp/slam_sweep/<config>.yaml.
The first config of a run ('base') runs the full C1 EKF replay; every other config reuses that EKF bag (build_map.sh
--ekf-bag), so only slam_toolbox changes between configs. Runs are copied to --runs-dir first (read_bag on a .zstd bag
writes a .db3 into the bag folder: never replay inside real_car_evidence).

Config names: parts joined by '_' (see PARTS): base, A02 / A01 / A005 (distance = angle variance penalty 0.2 / 0.1 /
0.05), B1..B4 (Stage B groups), r2, r3 (repeat marker: same yaml, run-to-run noise). E.g. B4_A01 = A01 + B1 + B2 + B3.

Score per run x config (score subcommand; also after every build):
  lap-end error   vs Ahmad's measured true end (TRUE_END) for the three 17 Dec track v3 runs: SLAM still pose after
                  the run (hall_loop_map closure 'end'; start = the map origin) - true end, metres and degrees
  lap gate        build_map.sh's rule: find_lap on the SLAM trajectory, lap closure distance <= 0.30 m
  max jump        largest SLAM correction between consecutive trajectory samples: the map pose minus the pose the EKF
                  odometry predicts from the previous sample (m and deg); flag > 0.25 m or > 10 deg
  loop closures   Ceres solves in the slam log (slam_toolbox only optimises the graph after an accepted loop closure);
                  each matched (wall clock) to the largest jump within 1.5 s; 'false' = that jump > 0.30 m
  map checks      map_checks.py verdict and mean wall thickness (< 0.12 m)
  runtime         build_map.sh wall time and its step 2 (replay) time
PASS (config) = every run: lap-end error <= 0.30 m and <= 10 deg (true end where known, else the lap gate closure),
no jump > 0.25 m / 10 deg, lap gate PASS, walls < 0.12 m, and the previously good runs (GOOD) not worse than base by
more than 0.05 m (lap gate closure).

  slam_sweep.py run   --configs base r2 A02 A01 A005 [--runs ID ...] [--force]
  slam_sweep.py score --configs base A01 ... [--runs ID ...] [--json OUT]
  slam_sweep.py yaml  --configs B4_A005            (only writes /tmp/slam_sweep/<config>.yaml and prints the diff)
  slam_sweep.py --self-test
A build that runs longer than its timeout (2 x bag length per replay + 150 s for the checks / line) is killed (the
whole process tree, the slam / ekf / bag play nodes too) and scored FAIL(timeout) if the replay had not finished; killed
later (race_path.py --method centerline can run for minutes on a distorted map) its map is scored, with a note.
"""
import argparse
import csv
import datetime as dt
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
REPO_YAML = REPO / 'src' / 'f1tenth_bringup' / 'config' / 'slam_toolbox.yaml'
EVID = Path(os.environ.get('LOCAL_EVID', Path.home() / 'Data' / 'real_car_evidence'))
YAML_DIR = Path('/tmp/slam_sweep')
RUNS_DIR = Path(os.environ.get('SLAM_SWEEP_RUNS', '/tmp/slam_sweep/runs'))
RUNS = ['20261217_151546', '20261217_145105', '20261217_143540', '20261216_175936', '20261216_174508',
        '20261217_162434']
TRUE_END = {'20261217_151546': (1.61, -0.12, -15.5), '20261217_145105': (2.10, -0.42, -34.9),
            '20261217_143540': (1.89, 0.01, -3.3)}      # Ahmad's measured lap ends (x m, y m, yaw deg), start = origin
GOOD = ('20261216_175936', '20261216_174508', '20261217_162434')
END_M, END_DEG = 0.30, 10.0
JUMP_M, JUMP_DEG = 0.25, 10.0
FALSE_CLOSURE_M = 0.30
WALL_M = 0.12
GOOD_SLACK_M = 0.05
PEN = ('distance_variance_penalty', 'angle_variance_penalty')
PARTS = {
    'base': {},
    'A02': dict.fromkeys(PEN, 0.2), 'A01': dict.fromkeys(PEN, 0.1), 'A005': dict.fromkeys(PEN, 0.05),
    'B1': dict(minimum_distance_penalty=0.3, minimum_angle_penalty=0.5),
    'B2': dict(correlation_search_space_dimension=0.3, coarse_search_angle_offset=0.175),
    'B3': dict(loop_search_maximum_distance=1.5, loop_search_space_dimension=3.0,
               loop_match_minimum_response_coarse=0.5, loop_match_minimum_response_fine=0.6,
               loop_match_minimum_chain_size=15),
}
PARTS['B4'] = {**PARTS['B1'], **PARTS['B2'], **PARTS['B3']}


# ---------------------------------------------------------------- configs

def overrides(config):
    """config name -> {param: value}; 'r<N>' parts are repeat markers (no change)."""
    out = {}
    for p in config.split('_'):
        if re.fullmatch(r'r\d+', p):
            continue
        if p not in PARTS:
            raise SystemExit('unknown config part %r in %r (known: %s, r2, r3...)' % (p, config, ', '.join(PARTS)))
        out.update(PARTS[p])
    return out


def variant_text(base_text, ov, config):
    """Replace `key: value` lines (exactly one each) of the base yaml; the rest byte-identical."""
    text = base_text
    for k, v in ov.items():
        pat = re.compile(r'^(\s*)%s:[^\n]*$' % re.escape(k), re.M)
        hits = pat.findall(text)
        if len(hits) != 1:
            raise SystemExit('%s: %d lines for %s in the base yaml' % (config, len(hits), k))
        text = pat.sub(lambda m: '%s%s: %s   # slam_sweep %s' % (m.group(1), k, v, config), text)
    return text


def base_values(base_text, keys):
    out = {}
    for k in keys:
        m = re.search(r'^\s*%s:\s*([^\s#]+)' % re.escape(k), base_text, re.M)
        out[k] = m.group(1) if m else None
    return out


def write_variant(config, base_yaml=REPO_YAML):
    YAML_DIR.mkdir(parents=True, exist_ok=True)
    p = YAML_DIR / ('%s.yaml' % config)
    p.write_text(variant_text(Path(base_yaml).read_text(), overrides(config), config))
    return p


# ---------------------------------------------------------------- geometry

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """SE2 a (+) b"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def interp(track, ts, t):
    """track [(t, x, y, yaw)] sorted, ts = its times -> pose at t (linear, yaw shortest way) or None outside."""
    import bisect
    i = bisect.bisect_left(ts, t)
    if i == 0:
        return track[0][1:] if abs(ts[0] - t) < 1e-6 else None
    if i >= len(ts):
        return None
    a, b = track[i - 1], track[i]
    f = (t - a[0]) / (b[0] - a[0]) if b[0] > a[0] else 0.0
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap(a[3] + f * wrap(b[3] - a[3])))


def jumps(traj, odom):
    """SLAM map poses [(t, x, y, yaw)] and EKF odom poses -> [(t, x, y, jump m, jump deg)] per consecutive pair: the
    map pose minus the previous map pose moved by the odometry between the two stamps."""
    ts = [p[0] for p in odom]
    out = []
    for a, b in zip(traj, traj[1:]):
        oa, ob = interp(odom, ts, a[0]), interp(odom, ts, b[0])
        if oa is None or ob is None:
            continue
        pred = compose(a[1:], compose(inverse(oa), ob))
        e = compose(inverse(pred), b[1:])
        out.append((b[0], b[1], b[2], math.hypot(e[0], e[1]), math.degrees(abs(e[2]))))
    return out


def read_csv(path, cols=('t', 'x', 'y', 'yaw')):
    with open(path) as fp:
        return [tuple(float(r[c]) for c in cols) for r in csv.DictReader(fp)]


# ---------------------------------------------------------------- evidence of one build

def ekf_odom(bag_ekf):
    """odom -> base_link of the EKF bag (cached as ekf_odom.csv next to it)."""
    cache = Path(bag_ekf).parent / 'ekf_odom.csv'
    if cache.exists():
        return read_csv(cache)
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag_ekf), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf']))
    out = []
    while r.has_next():
        _, raw, _ = r.read_next()
        for tr in deserialize_message(raw, TFMessage).transforms:
            if tr.header.frame_id.lstrip('/') == 'odom' and tr.child_frame_id.lstrip('/') == 'base_link':
                q = tr.transform.rotation
                out.append((tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9, tr.transform.translation.x,
                            tr.transform.translation.y,
                            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    out.sort()
    with open(cache, 'w', newline='') as fp:
        w = csv.writer(fp)
        w.writerow(['t', 'x', 'y', 'yaw'])
        w.writerows(out)
    return out


GLOG = re.compile(r'^W(\d\d)(\d\d) (\d\d):(\d\d):(\d\d\.\d+) .*num_threads')


def ceres_solves(slam_log):
    """Wall times (epoch s, local time zone as glog writes it) of the Ceres solves = accepted loop closures."""
    year = dt.datetime.fromtimestamp(Path(slam_log).stat().st_mtime).year
    out = []
    for ln in Path(slam_log).read_text(errors='replace').splitlines():
        m = GLOG.match(ln)
        if m:
            mo, d, h, mi, s = m.groups()
            sec = float(s)
            out.append(dt.datetime(year, int(mo), int(d), int(h), int(mi), int(sec),
                                   int(round((sec % 1) * 1e6)) % 1000000).timestamp())
    return out


def wall_to_sim(corr, tw):
    """map -> odom samples [(t_sim, x, y, yaw, t_wall)] -> sim time at wall time tw (nearest sample offset)."""
    if not corr:
        return None
    k = min(range(len(corr)), key=lambda i: abs(corr[i][4] - tw))
    return corr[k][0] + (tw - corr[k][4])


def lap_gate(traj):
    """build_map.sh lap_closure_check: find_lap from the start mark -> (distance m, heading deg) or None."""
    import numpy as np
    sys.path.insert(0, str(HERE))
    import race_path as rp
    tr = np.array([(p[0], p[1], p[2], p[3], 0, 0, 0, 0) for p in traj], dtype=float)
    lap = rp.find_lap(tr, tr[0, 0])
    if lap is None:
        return None
    i0, i1 = lap
    return (math.hypot(tr[i1, 1] - tr[i0, 1], tr[i1, 2] - tr[i0, 2]),
            math.degrees(wrap(tr[i1, 3] - tr[i0, 3])), tr[i1, 0] - tr[0, 0])


def tag_of(run, config):
    return 'sweep_%s_%s' % (run, config)


def out_of(run, config):
    return EVID / ('maps_' + tag_of(run, config))


def score(run, config, out=None, bag_ekf=None):
    """out / bag_ekf: default the sweep folders (maps_sweep_<run>_<config>, the EKF bag of its 'base' build)."""
    out = Path(out) if out else out_of(run, config)
    res = dict(run=run, config=config, tag=out.name[len('maps_'):], out=str(out))
    meta = out / 'sweep_build.json'
    if meta.exists():
        res.update(json.loads(meta.read_text()))
    if res.get('status') == 'timeout':
        if res.get('replay_s') is None:         # killed during the replay (step 2): no map to score
            return res
        res['note'] = 'killed after the replay (step 3-4: map checks / racing line), map scored'
        res['status'] = None
    ekf = out / 'rebuild' / 'ekf'
    try:
        hl = json.loads((ekf / 'hall_loop_map.json').read_text())
        traj = read_csv(ekf / 'map_lc_on_trajectory.csv')
    except (OSError, ValueError) as e:
        res['status'] = 'no map (%s)' % e.__class__.__name__
        return res
    res['slam_yaml'] = hl.get('slam_yaml')
    if 'Traceback' in (out / 'rebuild.log').read_text(errors='replace'):
        res['status'] = 'error (Traceback in rebuild.log)'
        return res
    mo = hl.get('motion') or {}
    if mo.get('end') and traj[-1][0] < mo['end'] - 0.1 * mo.get('duration_s', 0):
        res['status'] = 'error (trajectory ends %.0f s before the motion end)' % (mo['end'] - traj[-1][0])
        return res
    c = (hl.get('lc_on') or {}).get('closure')
    if c:
        res['end'] = c['end']
        if run in TRUE_END:
            tx, ty, th = TRUE_END[run]
            res['end_err_m'] = math.hypot(c['end'][0] - tx, c['end'][1] - ty)
            res['end_err_deg'] = math.degrees(wrap(c['end'][2] - math.radians(th)))
    g = lap_gate(traj)
    res['lap'] = None if g is None else dict(d_m=g[0], h_deg=g[1], t_s=g[2])
    res['lap_gate'] = g is not None and g[0] <= 0.30
    bag_ekf = Path(bag_ekf) if bag_ekf else out_of(run, 'base') / 'rebuild' / 'ekf' / 'bag_ekf'
    odom = ekf_odom(bag_ekf) if (bag_ekf / 'metadata.yaml').exists() else []
    js = jumps(traj, odom)
    t0 = traj[0][0]
    if js:
        jm = max(js, key=lambda j: j[3])
        ja = max(js, key=lambda j: j[4])
        res['jump_max_m'] = dict(m=jm[3], deg=jm[4], t_s=jm[0] - t0, x=jm[1], y=jm[2])
        res['jump_max_deg'] = dict(m=ja[3], deg=ja[4], t_s=ja[0] - t0, x=ja[1], y=ja[2])
        res['jumps_flagged'] = [dict(t_s=round(j[0] - t0, 1), x=round(j[1], 2), y=round(j[2], 2), m=round(j[3], 3),
                                     deg=round(j[4], 1)) for j in js if j[3] > JUMP_M or j[4] > JUMP_DEG]
    corr_p = ekf / 'map_lc_on_correction.csv'
    corr = read_csv(corr_p, ('t', 'x', 'y', 'yaw', 't_wall')) if corr_p.exists() else []
    log = ekf / 'work' / 'lc_on_slam.log'
    closures = []
    if log.exists():
        for tw in ceres_solves(log):
            ts = wall_to_sim(corr, tw)
            near = [j for j in js if ts is not None and ts - 0.3 <= j[0] <= ts + 1.5]
            big = max(near, key=lambda j: j[3]) if near else None
            closures.append(dict(t_s=None if ts is None else round(ts - t0, 1),
                                 jump_m=None if big is None else round(big[3], 3),
                                 jump_deg=None if big is None else round(big[4], 1),
                                 x=None if big is None else round(big[1], 2), y=None if big is None else round(big[2], 2),
                                 false=bool(big and big[3] > FALSE_CLOSURE_M)))
        txt = log.read_text(errors='replace')
        res['scan_drops'] = txt.count('queue is full') + txt.count('earlier than all the data')
    res['closures'] = closures
    try:
        ch = json.loads((out / 'checks.json').read_text())
        res['checks'] = ch['verdict']
        res['wall_m'] = ch['walls']['mean_thickness_m']
    except (OSError, ValueError, KeyError):
        res['checks'] = None
    res['status'] = res.get('status') or 'ok'
    return res


def verdict(r, base=None):
    """-> list of failure reasons (empty = PASS) for one run x config score."""
    if r.get('status') == 'timeout':
        return ['FAIL(timeout)']
    if r.get('status') != 'ok':
        return [r.get('status') or 'no result']
    why = []
    if 'end_err_m' in r:
        if r['end_err_m'] > END_M or abs(r['end_err_deg']) > END_DEG:
            why.append('end %.2f m / %+.1f deg' % (r['end_err_m'], r['end_err_deg']))
    elif r.get('lap') and (r['lap']['d_m'] > END_M or abs(r['lap']['h_deg']) > END_DEG):
        why.append('lap %.2f m / %+.1f deg' % (r['lap']['d_m'], r['lap']['h_deg']))
    if not r.get('lap_gate'):
        why.append('lap gate' + ('' if r.get('lap') else ' (no lap)'))
    j = r.get('jump_max_m')
    ja = r.get('jump_max_deg')
    if j and j['m'] > JUMP_M:
        why.append('jump %.2f m at %.0f s (%.1f, %.1f)' % (j['m'], j['t_s'], j['x'], j['y']))
    if ja and ja['deg'] > JUMP_DEG:
        why.append('jump %.0f deg at %.0f s (%.1f, %.1f)' % (ja['deg'], ja['t_s'], ja['x'], ja['y']))
    if r.get('wall_m') is None or r['wall_m'] >= WALL_M:
        why.append('walls %s m' % r.get('wall_m'))
    if r['run'] in GOOD and base and base.get('lap') and r.get('lap') \
            and r['lap']['d_m'] > base['lap']['d_m'] + GOOD_SLACK_M:
        why.append('worse than base by %.2f m' % (r['lap']['d_m'] - base['lap']['d_m']))
    return why


# ---------------------------------------------------------------- building

def bag_seconds(run_dir):
    m = re.search(r'duration:\s*\n\s*nanoseconds:\s*(\d+)', (run_dir / 'bag' / 'metadata.yaml').read_text())
    return int(m.group(1)) * 1e-9


def run_copy(run):
    hits = sorted((EVID / 'real_car_tests').glob(run + '_*'))
    if len(hits) != 1:
        raise SystemExit('%s: %d evidence folders' % (run, len(hits)))
    dst = RUNS_DIR / hits[0].name
    if not (dst / 'bag' / 'metadata.yaml').exists():
        RUNS_DIR.mkdir(parents=True, exist_ok=True)
        shutil.copytree(hits[0], dst, dirs_exist_ok=True)
    return dst


def descendants(pid):
    out = subprocess.run(['ps', '-eo', 'pid=,ppid='], capture_output=True, text=True).stdout.split()
    kids = {}
    for p, pp in zip(out[::2], out[1::2]):
        kids.setdefault(int(pp), []).append(int(p))
    res, todo = [], [pid]
    while todo:
        for k in kids.get(todo.pop(), []):
            res.append(k)
            todo.append(k)
    return res


def kill_tree(proc):
    pids = descendants(proc.pid) + [proc.pid]
    for sig in (signal.SIGINT, signal.SIGKILL):
        for p in pids:
            try:
                os.kill(p, sig)
            except ProcessLookupError:
                pass
        time.sleep(5.0)


def build(run, config, force):
    out = out_of(run, config)
    if (out / 'sweep_build.json').exists() and not force:
        print('  %s: built already (--force to redo)' % out.name)
        return
    src = run_copy(run)
    y = write_variant(config)
    bag_s = bag_seconds(src)
    cmd = ['bash', str(HERE / 'build_map.sh'), str(src), '--tag', tag_of(run, config), '--no-jetson', '--force',
           '--slam-yaml', str(y)]
    replays = 2
    if config != 'base':
        bag_ekf = out_of(run, 'base') / 'rebuild' / 'ekf' / 'bag_ekf'
        if not (bag_ekf / 'metadata.yaml').exists():
            build(run, 'base', force)
        cmd += ['--ekf-bag', str(bag_ekf)]
        replays = 1
    timeout = replays * 2 * bag_s + 150
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    print('  %s (bag %.0f s, timeout %.0f s) ...' % (out.name, bag_s, timeout), flush=True)
    env = dict(os.environ, ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1', PATH='/usr/bin:' + os.environ.get('PATH', ''),
               SESSION_MAP_SOURCE='slam')       # 22 Dec: build_map.sh default is odom; the sweep is slam_toolbox
    env.pop('CYCLONEDDS_URI', None)
    t0 = time.monotonic()
    with open(out / 'build_map.out', 'w') as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=str(REPO))
        try:
            rc = proc.wait(timeout=timeout)
            status = 'ok'
        except subprocess.TimeoutExpired:
            kill_tree(proc)
            rc, status = None, 'timeout'
    wall = time.monotonic() - t0
    txt = (out / 'build_map.out').read_text(errors='replace')
    m = re.search(r'\(2 EKF \+ SLAM: (\d+) s\)', txt)
    meta = dict(status=status, rc=rc, wall_s=round(wall, 1), replay_s=int(m.group(1)) if m else None, bag_s=bag_s,
                slam_yaml_file=str(y), cmd=cmd)
    (out / 'sweep_build.json').write_text(json.dumps(meta, indent=1))
    r = score(run, config)
    print('    rc %s, %.0f s: %s' % (rc, wall, '; '.join(verdict(r)) or 'PASS'), flush=True)


# ---------------------------------------------------------------- report

def fmt_cell(r):
    if r.get('status') == 'timeout':
        return 'FAIL(timeout)'
    if r.get('status') != 'ok':
        return r.get('status') or '-'
    if 'end_err_m' in r:
        e = '%.2f m/%+.0f°' % (r['end_err_m'], r['end_err_deg'])
    else:
        e = 'lap %s' % ('none' if not r.get('lap') else '%.2f m/%+.0f°' % (r['lap']['d_m'], r['lap']['h_deg']))
    j = r.get('jump_max_m') or {}
    ja = r.get('jump_max_deg') or {}
    nf = sum(c['false'] for c in r.get('closures') or [])
    return '%s; jump %.2f m/%.0f°; LC %d%s; w %.3f' % (
        e, j.get('m', float('nan')), ja.get('deg', float('nan')), len(r.get('closures') or []),
        (' (%d false)' % nf) if nf else '', r.get('wall_m') or float('nan'))


def report(configs, runs, json_out=None):
    table = {}
    for cfg in configs:
        for run in runs:
            table[(run, cfg)] = score(run, cfg)
    print('| config | ' + ' | '.join(runs) + ' | PASS |')
    print('|---|' + '---|' * (len(runs) + 1))
    summary = {}
    for cfg in configs:
        cells, fails = [], []
        for run in runs:
            r = table[(run, cfg)]
            why = verdict(r, table.get((run, 'base')) if cfg != 'base' else None)
            cells.append(fmt_cell(r) + (' **FAIL**' if why else ' ok'))
            fails += ['%s: %s' % (run[-6:], w) for w in why]
        summary[cfg] = fails
        print('| %s | %s | %s |' % (cfg, ' | '.join(cells), 'PASS' if not fails else 'FAIL'))
    print()
    for cfg in configs:
        print('%s: %s' % (cfg, 'PASS' if not summary[cfg] else '; '.join(summary[cfg])))
    if json_out:
        Path(json_out).write_text(json.dumps(dict(
            configs=configs, runs=runs, results=[table[k] for k in table], fails=summary,
            overrides={c: overrides(c) for c in configs}), indent=1, default=str))
    return summary


# ---------------------------------------------------------------- self-test

def self_test():
    base = 'a:\n  b:\n    distance_variance_penalty: 0.5      \n    angle_variance_penalty: 1.0\n' \
           '    minimum_distance_penalty: 0.5\n'
    t = variant_text(base, overrides('A01'), 'A01')
    assert 'distance_variance_penalty: 0.1   # slam_sweep A01\n' in t and 'angle_variance_penalty: 0.1' in t, t
    assert 'minimum_distance_penalty: 0.5\n' in t and t.count('\n') == base.count('\n')
    assert overrides('B4_A005') == {**dict.fromkeys(PEN, 0.05), **PARTS['B1'], **PARTS['B2'], **PARTS['B3']}
    assert overrides('base_r2') == {} and overrides('A01_r3') == overrides('A01')
    try:
        variant_text('x: 1\n', overrides('A01'), 'A01')
        raise AssertionError('missing key accepted')
    except SystemExit:
        pass
    # repo yaml: every swept key present exactly once
    variant_text(REPO_YAML.read_text(), overrides('B4_A005'), 'B4_A005')
    # jumps: odom and map agree -> 0; a 0.3 m snap sideways at sample 5 -> one 0.3 m jump there
    odom = [(i * 0.05, 0.02 * i, 0.0, 0.0) for i in range(41)]
    corr = (1.0, 2.0, 0.5)
    traj = [(p[0],) + compose(corr, p[1:]) for p in odom]
    assert max(j[3] for j in jumps(traj, odom)) < 1e-9
    traj2 = [(p[0],) + compose(corr if i < 5 else (1.0, 2.3, 0.5), p[1:]) for i, p in enumerate(odom)]
    js = jumps(traj2, odom)
    big = [j for j in js if j[3] > 0.1]
    assert len(big) == 1 and abs(big[0][3] - 0.3) < 1e-9 and abs(big[0][0] - 0.25) < 1e-9, big
    # a 15 deg rotation snap -> 15 deg
    traj3 = [(p[0],) + compose(corr if i < 5 else (1.0, 2.0, 0.5 + math.radians(15)), p[1:]) for i, p in enumerate(odom)]
    assert abs(max(j[4] for j in jumps(traj3, odom)) - 15.0) < 1e-6
    # glog line -> wall time; wall -> sim
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        lg = Path(td) / 'l.log'
        lg.write_text('x\nW1217 15:21:10.308076 384858 preprocessor.cc:62] Specified options.num_threads: 50 exc\n')
        (w,) = ceres_solves(lg)
        y = dt.datetime.fromtimestamp(lg.stat().st_mtime).year
        assert abs(w - dt.datetime(y, 12, 17, 15, 21, 10, 308076).timestamp()) < 1e-6
    assert abs(wall_to_sim([(100.0, 0, 0, 0, 5000.0), (100.05, 0, 0, 0, 5000.05)], 5000.06) - 100.06) < 1e-9
    # verdicts
    ok = dict(run='20261217_151546', status='ok', end_err_m=0.1, end_err_deg=3.0, lap=dict(d_m=0.1, h_deg=2, t_s=60),
              lap_gate=True, jump_max_m=dict(m=0.1, deg=2, t_s=1, x=0, y=0), jump_max_deg=dict(m=0.1, deg=2, t_s=1, x=0,
                                                                                                  y=0), wall_m=0.09)
    assert verdict(ok) == []
    assert verdict(dict(ok, end_err_deg=12.0)) == ['end 0.10 m / +12.0 deg']
    assert verdict(dict(ok, jump_max_m=dict(m=0.4, deg=2, t_s=30, x=1, y=2)))[0].startswith('jump 0.40 m at 30 s')
    g = dict(ok, run='20261216_175936', lap=dict(d_m=0.17, h_deg=2, t_s=90))
    del g['end_err_m'], g['end_err_deg']
    assert verdict(g, dict(lap=dict(d_m=0.10))) == ['worse than base by 0.07 m']
    assert verdict(g, dict(lap=dict(d_m=0.13))) == []
    assert verdict(dict(status='timeout')) == ['FAIL(timeout)']
    print('PASS: slam_sweep: variant yaml (only the listed lines, every key once, repo yaml has all), config parts, '
          'SLAM jump vs EKF odom (0 / 0.30 m / 15 deg), glog Ceres solve time, wall -> sim, verdict rules.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', choices=['run', 'score', 'yaml'])
    ap.add_argument('--configs', nargs='+', default=['base'])
    ap.add_argument('--runs', nargs='+', default=RUNS)
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--json', help='score: write the full results here')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if a.cmd is None:
        ap.error('run, score, yaml or --self-test')
    for c in a.configs:
        overrides(c)
    if a.cmd == 'yaml':
        base = REPO_YAML.read_text()
        for c in a.configs:
            p = write_variant(c)
            print('%s -> %s' % (c, p))
            bv = base_values(base, overrides(c))
            for k, v in overrides(c).items():
                print('  %s: %s -> %s' % (k, bv[k], v))
        return 0
    if a.cmd == 'run':
        t_all = time.monotonic()
        for c in a.configs:
            print('== config %s: %s' % (c, overrides(c) or 'repo yaml'), flush=True)
            for run in a.runs:
                build(run, c, a.force)
        print('sweep time %.0f s' % (time.monotonic() - t_all))
    summary = report(a.configs, a.runs, a.json)
    return 0 if all(not v for v in summary.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
