#!/usr/bin/env python3
"""Gyro scale test, OFFLINE (Moatasem, 18 Dec): do the 17 Dec drift / hairpin false closures go away when the EKF
yaw rate is scaled by kg = 1.0125? Laptop only, no car; vehicle_params.yaml and the car EKF config are not touched.

Per run (6 runs, slam_sweep.RUNS), every build with build_map.sh --maps-only (no racing line, nothing copied):
  L04   build_map.sh <run copy> --gyro-scale K --slam-yaml <repo yaml, loop_search_maximum_distance 0.4>
        = a new C1 EKF replay with /ekf_shadow/in/imu angular_velocity.z x K (ekf_map_rebuild.py --gyro-scale)
        -> the corrected EKF bag <maps_drift_<run>_kg_L04>/rebuild/ekf/bag_ekf, then slam_toolbox on it
  L05   build_map.sh --ekf-bag <that bag> --slam-yaml <repo yaml, loop_search_maximum_distance 0.5>
  odom  Ahmad's odom_loop_map.py (branch ahmad/mapping-odom-loop-20261217, run from a git worktree, unmodified) on a
        scratch run folder whose bag holds /scan, /tf_static, /sensors/core, /imu/data_raw (angular_velocity x K on
        all 3 axes, so the motion prior of its refinement passes = bias-corrected yaw rate x K exactly) and /ekf/odom
        = the corrected EKF (odom -> base_link of the L04 bag); then the worktree's map_checks.py (step 3 of its
        build_map.sh SESSION_MAP_SOURCE=odom) and the lap gate here. No race_path.
Compared with the 18 Dec sweep maps of the same runs: base (repo yaml, uncorrected EKF) and B3_A02.

Score per map: lap gate (build_map.sh rule: find_lap from the start mark, closure <= 0.30 m), end error vs Ahmad's
measured true end (17 Dec v3 runs), max jump (map pose vs the EKF odometry of its own EKF bag), accepted loop closures
(slam_toolbox: Ceres solves; 'false' = the matched jump > 0.30 m; HAIRPIN = a false closure at 50-62 s, the ~56 s
hairpin snap of the sweep; odom: its one scan-verified closure, accepted or REFUSED), walls (map_checks).
Verdict: refused (no map, or the lap gate fails) / false jump (a jump > 0.25 m or 10 deg) / doubled (end error
> 0.30 m vs the true end) / clean; several apply -> joined with '+'.

  drift_calib.py run    [--runs ID ...] [--configs L04 L05 odom] [--force] [--odom-repo WORKTREE]
  drift_calib.py score  [--runs ID ...]            (table + one line per run per map, json in --out)
  drift_calib.py render [--runs ID ...]            (per-run PNG + overview PNG in --out)
  drift_calib.py --self-test
"""
import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import slam_sweep as ss  # noqa: E402

K = 1.0125
EVID = ss.EVID
OUT = EVID / 'drift_calib_20261218'
ODOM_REPO = os.environ.get('ODOM_REPO')     # worktree of ahmad/mapping-odom-loop-20261217 (needed for 'odom')
SCRATCH = Path(os.environ.get('DRIFT_SCRATCH', '/tmp/drift_calib'))
LOOP_M = {'L04': 0.4, 'L05': 0.5}
NEW = ('L04', 'L05', 'odom')
OLD = ('base', 'B3_A02')
COLS = ('base', 'B3_A02', 'L04', 'L05', 'odom')
TITLE = {'base': 'old base', 'B3_A02': 'B3_A02', 'L04': 'corr+slam0.4', 'L05': 'corr+slam0.5', 'odom': 'corr+odomloop'}
HAIRPIN_S = (50.0, 62.0)


def out_of(run, cfg):
    return ss.out_of(run, cfg) if cfg in OLD else EVID / ('maps_drift_%s_kg_%s' % (run, cfg))


def corr_bag(run):
    return out_of(run, 'L04') / 'rebuild' / 'ekf' / 'bag_ekf'


def write_yaml(cfg):
    SCRATCH.mkdir(parents=True, exist_ok=True)
    p = SCRATCH / ('%s.yaml' % cfg)
    p.write_text(ss.variant_text(ss.REPO_YAML.read_text(), {'loop_search_maximum_distance': LOOP_M[cfg]}, cfg))
    return p


def iso_env():
    env = dict(os.environ, ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1', PATH='/usr/bin:' + os.environ.get('PATH', ''))
    env.pop('CYCLONEDDS_URI', None)
    return env


def timed(cmd, log_path, timeout, cwd=REPO):
    """-> (rc or None on timeout, wall s); the whole process tree is killed on timeout."""
    t0 = time.monotonic()
    with open(log_path, 'w') as log:
        proc = subprocess.Popen([str(c) for c in cmd], stdout=log, stderr=subprocess.STDOUT, env=iso_env(),
                                cwd=str(cwd))
        try:
            rc = proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            ss.kill_tree(proc)
            rc = None
    return rc, time.monotonic() - t0


# ---------------------------------------------------------------- builds

def build_slam(run, cfg, force):
    out = out_of(run, cfg)
    if (out / 'sweep_build.json').exists() and not force:
        print('  %s: built already (--force to redo)' % out.name)
        return
    src = ss.run_copy(run)
    bag_s = ss.bag_seconds(src)
    cmd = ['bash', HERE / 'build_map.sh', src, '--tag', out.name[len('maps_'):], '--no-jetson', '--force',
           '--maps-only', '--slam-yaml', write_yaml(cfg)]
    if cfg == 'L04':
        cmd += ['--gyro-scale', repr(K)]
        replays = 2
    else:
        if not (corr_bag(run) / 'metadata.yaml').exists():
            build_slam(run, 'L04', force)
        cmd += ['--ekf-bag', corr_bag(run)]
        replays = 1
    timeout = replays * 2 * bag_s + 150
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    print('  %s (bag %.0f s, timeout %.0f s) ...' % (out.name, bag_s, timeout), flush=True)
    rc, wall = timed(cmd, out / 'build_map.out', timeout)
    txt = (out / 'build_map.out').read_text(errors='replace')
    m = re.search(r'\(2 EKF \+ SLAM: (\d+) s\)', txt)
    meta = dict(status='ok' if rc is not None else 'timeout', rc=rc, wall_s=round(wall, 1),
                replay_s=int(m.group(1)) if m else None, bag_s=bag_s, cmd=[str(c) for c in cmd],
                gyro_scale=K, ekf_bag=str(corr_bag(run)))
    (out / 'sweep_build.json').write_text(json.dumps(meta, indent=1))
    r = score_map(run, cfg)
    print('    rc %s, %.0f s: %s' % (rc, wall, line_of(r)), flush=True)


def odom_run_folder(run, k=None, ekf_bag=None):
    """scratch run folder for odom_loop_map.py: run bag topics it reads, gyro x k (default K), /ekf/odom = the EKF of
    ekf_bag (default: the corrected L04 bag)."""
    k = K if k is None else k
    ekf_bag = Path(ekf_bag) if ekf_bag else corr_bag(run)
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message
    import analyze as A
    dst = SCRATCH / ('odomrun_%s%s' % (run, '' if k == K else '_k%g' % k))
    bag = dst / 'bag'
    if (bag / 'metadata.yaml').exists():
        return dst
    if dst.exists():
        shutil.rmtree(dst)
    dst.mkdir(parents=True)
    odom = ss.ekf_odom(ekf_bag)
    data = A.read_bag(ss.run_copy(run) / 'bag')
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {'/scan': 'sensor_msgs/msg/LaserScan', '/tf_static': 'tf2_msgs/msg/TFMessage',
             '/sensors/core': 'vesc_msgs/msg/VescStateStamped', '/imu/data_raw': 'sensor_msgs/msg/Imu',
             '/ekf/odom': 'nav_msgs/msg/Odometry'}
    for name, typ in types.items():
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr'))
    msgs = []
    for name in ('/scan', '/tf_static', '/sensors/core'):
        msgs += [(t, name, m) for t, m in data.get(name) or []]
    for t, m in data['/imu/data_raw']:
        g = m.angular_velocity
        g.x, g.y, g.z = g.x * k, g.y * k, g.z * k
        msgs.append((t, '/imu/data_raw', m))
    for t, x, y, yaw in odom:
        o = Odometry()
        o.header.stamp.sec = int(t)
        o.header.stamp.nanosec = int(round((t - int(t)) * 1e9)) % 1000000000
        o.header.frame_id, o.child_frame_id = 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msgs.append((t, '/ekf/odom', o))
    msgs.sort(key=lambda r: r[0])
    for t, name, m in msgs:
        w.write(name, serialize_message(m), int(round(t * 1e9)))
    del w
    (dst / 'odom_run.json').write_text(json.dumps(dict(source=str(ss.run_copy(run)), gyro_scale=k,
                                                       ekf_bag=str(ekf_bag), ekf_samples=len(odom)), indent=1))
    return dst


def build_odom(run, force, odom_repo, out=None, k=None, ekf_bag=None):
    """Ahmad's odom_loop_map on the EKF of ekf_bag (default: the corrected L04 bag, gyro x K) -> out (default
    maps_drift_<run>_kg_odom)."""
    k = K if k is None else k
    out = Path(out) if out else out_of(run, 'odom')
    if (out / 'sweep_build.json').exists() and not force:
        print('  %s: built already (--force to redo)' % out.name)
        return
    if ekf_bag is None and not (corr_bag(run) / 'metadata.yaml').exists():
        build_slam(run, 'L04', force)
    ekf_bag = Path(ekf_bag) if ekf_bag else corr_bag(run)
    tools = Path(odom_repo) / 'tools' / 'real_car_tests'
    if not (tools / 'odom_loop_map.py').exists():
        raise SystemExit('no odom_loop_map.py in %s (git worktree add --detach <dir> '
                         'origin/ahmad/mapping-odom-loop-20261217)' % odom_repo)
    if out.exists():
        shutil.rmtree(out)
    (out / 'final' / 'clean').mkdir(parents=True)
    print('  %s ...' % out.name, flush=True)
    t0 = time.monotonic()
    folder = odom_run_folder(run, k, ekf_bag)
    rc, wall = timed(['python3', tools / 'odom_loop_map.py', folder, '--out', out / 'rebuild' / 'odom'],
                     out / 'rebuild.log', 900, cwd=odom_repo)
    stem = out / 'rebuild' / 'odom' / 'map_odom'
    checks = None
    if rc == 0 and stem.with_suffix('.yaml').exists():
        clean = out / 'final' / 'clean'
        shutil.copy(stem.with_suffix('.pgm'), clean / 'map_clean.pgm')
        (clean / 'map_clean.yaml').write_text(re.sub(r'(?m)^image: .*$', 'image: map_clean.pgm',
                                                     stem.with_suffix('.yaml').read_text()))
        with open(out / 'checks.json', 'w') as fo, open(out / 'checks.err', 'w') as fe:
            checks = subprocess.run(['python3', str(tools / 'map_checks.py'), str(clean / 'map_clean.yaml'),
                                     '--despeck', '8', '--stamp', '--traj', str(stem) + '_trajectory.csv',
                                     '--out', str(out / 'checks')], stdout=fo, stderr=fe, env=iso_env(),
                                    cwd=str(odom_repo)).returncode
    meta = dict(status='ok' if rc is not None else 'timeout', rc=rc, checks_rc=checks,
                wall_s=round(time.monotonic() - t0, 1), odom_loop_map_s=round(wall, 1), gyro_scale=k,
                ekf_bag=str(ekf_bag), odom_repo=str(odom_repo),
                odom_repo_head=subprocess.run(['git', '-C', str(odom_repo), 'rev-parse', '--short', 'HEAD'],
                                              capture_output=True, text=True).stdout.strip())
    (out / 'sweep_build.json').write_text(json.dumps(meta, indent=1))
    r = score_odom(run, out, ekf_bag)
    print('    rc %s, %.0f s: %s' % (rc, meta['wall_s'], line_of(r)), flush=True)


# ---------------------------------------------------------------- scores

def score_odom(run, out=None, ekf_bag=None):
    out = Path(out) if out else out_of(run, 'odom')
    res = dict(run=run, config='odom', out=str(out))
    meta = out / 'sweep_build.json'
    if meta.exists():
        res.update(json.loads(meta.read_text()))
    od = out / 'rebuild' / 'odom'
    try:
        info = json.loads((od / 'odom_loop_map.json').read_text())
        traj = ss.read_csv(od / 'map_odom_trajectory.csv')
    except (OSError, ValueError):
        log = (out / 'rebuild.log').read_text(errors='replace') if (out / 'rebuild.log').exists() else ''
        refused = [ln for ln in log.splitlines() if 'REFUSED' in ln]
        res['status'] = 'refused' if refused else 'no map'
        res['note'] = (refused or log.strip().splitlines()[-1:] or [''])[0][:160]
        return res
    res['odom_info'] = {k: info.get(k) for k in ('correction', 'rms_m', 'inliers', 'odom_lap_error_m', 'passes',
                                                 'true_end', 'yaw_spread_deg', 'translation_spread_m') if k in info}
    end = traj[-1][1:]
    res['end'] = list(end)
    if run in ss.TRUE_END:
        tx, ty, th = ss.TRUE_END[run]
        res['end_err_m'] = math.hypot(end[0] - tx, end[1] - ty)
        res['end_err_deg'] = math.degrees(ss.wrap(end[2] - math.radians(th)))
    g = ss.lap_gate(traj)
    res['lap'] = None if g is None else dict(d_m=g[0], h_deg=g[1], t_s=g[2])
    res['lap_gate'] = g is not None and g[0] <= 0.30
    js = ss.jumps(traj, ss.ekf_odom(Path(ekf_bag) if ekf_bag else corr_bag(run)))
    t0 = traj[0][0]
    if js:
        jm = max(js, key=lambda j: j[3])
        ja = max(js, key=lambda j: j[4])
        res['jump_max_m'] = dict(m=jm[3], deg=jm[4], t_s=jm[0] - t0, x=jm[1], y=jm[2])
        res['jump_max_deg'] = dict(m=ja[3], deg=ja[4], t_s=ja[0] - t0, x=ja[1], y=ja[2])
    res['closures'] = [dict(t_s=None, jump_m=None, false=False, odom=True)]   # its one closure, accepted (map built)
    try:
        ch = json.loads((out / 'checks.json').read_text())
        res['checks'] = ch['verdict']
        res['wall_m'] = ch['walls']['mean_thickness_m']
        res['doubled_fraction'] = ch['walls']['doubled_fraction']
    except (OSError, ValueError, KeyError):
        res['checks'] = None
    res['status'] = 'ok' if res.get('status') in (None, 'ok') else res['status']
    return res


def score_map(run, cfg):
    if cfg == 'odom':
        return score_odom(run)
    bag = corr_bag(run) if cfg in NEW else None
    r = ss.score(run, cfg, out=out_of(run, cfg), bag_ekf=bag)
    try:
        r['doubled_fraction'] = json.loads((out_of(run, cfg) / 'checks.json').read_text())['walls']['doubled_fraction']
    except (OSError, ValueError, KeyError):
        pass
    return r


def labels(r):
    if r.get('status') != 'ok':
        return ['refused' if r.get('status') in ('refused', 'no map') or 'no map' in str(r.get('status'))
                else 'FAIL(%s)' % r.get('status')]
    out = []
    j, ja = r.get('jump_max_m') or {}, r.get('jump_max_deg') or {}
    if j.get('m', 0) > ss.JUMP_M or ja.get('deg', 0) > ss.JUMP_DEG or any(c['false'] for c in r.get('closures') or []):
        out.append('false jump')
    if r.get('end_err_m') is not None and r['end_err_m'] > ss.END_M:
        out.append('doubled')
    if not r.get('lap_gate'):
        out.append('refused')
    return out or ['clean']


def hairpin(r):
    return [c for c in r.get('closures') or [] if c['false'] and c.get('t_s') is not None
            and HAIRPIN_S[0] <= c['t_s'] <= HAIRPIN_S[1]]


def line_of(r):
    lab = '+'.join(labels(r))
    if r.get('status') != 'ok':
        return '%s (%s)' % (lab, r.get('note') or r.get('status'))
    parts = []
    if r.get('end_err_m') is not None:
        parts.append('end %.2f m/%+.0f°' % (r['end_err_m'], r['end_err_deg']))
    lp = r.get('lap')
    parts.append('lap gate %s' % ('PASS' if r.get('lap_gate') else 'FAIL') +
                 (' (%.2f m/%+.0f°)' % (lp['d_m'], lp['h_deg']) if lp else ' (no lap)'))
    j, ja = r.get('jump_max_m') or {}, r.get('jump_max_deg') or {}
    if j:
        parts.append('max jump %.2f m @%.0f s, %.0f°' % (j['m'], j['t_s'], ja.get('deg', float('nan'))))
    cl = r.get('closures') or []
    if cl and cl[0].get('odom'):
        oi = r.get('odom_info') or {}
        parts.append('LC 1 scan-verified (accepted%s)' % (', rms %.3f m' % oi['rms_m'] if oi.get('rms_m') else ''))
    else:
        nf = sum(c['false'] for c in cl)
        parts.append('LC %d%s' % (len(cl), (' (%d false: %s)' % (nf, ', '.join(
            '%.0f s %.2f m' % (c['t_s'], c['jump_m']) for c in cl if c['false']))) if nf else ''))
        parts.append('hairpin false closure %s' % ('YES' if hairpin(r) else 'no'))
    if r.get('wall_m') is not None:
        parts.append('walls %.3f m' % r['wall_m'])
    return '%s: %s' % (lab, '; '.join(parts))


def report(runs, json_out=None):
    table = {(run, c): score_map(run, c) for run in runs for c in COLS}
    vis = visual(Path(json_out).parent) if json_out else {}
    for run in runs:
        print('%s' % run)
        for c in COLS:
            eye = vis.get('%s %s' % (run, c))
            print('  %-14s %s%s' % (TITLE[c], ('[eye: %s] ' % eye) if eye else '', line_of(table[(run, c)])))
    ekf = {}
    for run in runs:
        for cfg, bag_dir in (('uncorrected', ss.out_of(run, 'base')), ('kg', out_of(run, 'L04'))):
            p = bag_dir / 'rebuild' / 'map_compare.json'
            if p.exists():
                c = (json.loads(p.read_text()).get('ekf') or {}).get('closure_ekf_odom')
                ekf.setdefault(run, {})[cfg] = c
    print('\nC1 EKF odometry only, closure at the start mark (uncorrected -> kg %.4f):' % K)
    for run, d in ekf.items():
        print('  %s: %s -> %s' % (run, *(('%.2f m / %+.1f deg' % (d[k]['distance_m'], d[k]['heading_deg']))
                                        if d.get(k) else 'n/a' for k in ('uncorrected', 'kg'))))
    if json_out:
        Path(json_out).write_text(json.dumps(dict(gyro_scale=K, runs=runs, results=list(table.values()),
                                                  labels={'%s %s' % k: labels(v) for k, v in table.items()},
                                                  ekf_closure=ekf), indent=1, default=str))
    return table


# ---------------------------------------------------------------- pictures

def load_map(cfg_out):
    """final/clean/map_clean.{yaml,pgm} -> (raw trinary image 0 / 205 / 254, row 0 = top, res, (ox, oy)) or None.
    The raw values are drawn: map_checks.load_map_full counts 205 (unknown) as free (0.196 < free_thresh 0.25)."""
    import numpy as np
    import yaml
    y = cfg_out / 'final' / 'clean' / 'map_clean.yaml'
    if not y.exists():
        return None
    d = yaml.safe_load(y.read_text())
    raw = (y.parent / d['image']).read_bytes()
    tok, pos = [], 0
    while len(tok) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            while raw[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        s0 = pos
        while not raw[pos:pos + 1].isspace():
            pos += 1
        tok.append(raw[s0:pos])
    w, h = int(tok[1]), int(tok[2])
    img = np.frombuffer(raw[pos + 1:pos + 1 + w * h], np.uint8).reshape(h, w)
    return img, float(d['resolution']), (float(d['origin'][0]), float(d['origin'][1]))


def visual(out_dir):
    """visual_verdicts.json {"<run> <cfg>": "clean" | "doubled" | ...} (my reading of the x3 pictures) or {}."""
    p = Path(out_dir) / 'visual_verdicts.json'
    return json.loads(p.read_text()) if p.exists() else {}


def traj_of(run, cfg, out_fn=None):
    o = (out_fn or out_of)(run, cfg)
    for p in (o / 'rebuild' / 'ekf' / 'map_lc_on_trajectory.csv', o / 'rebuild' / 'odom' / 'map_odom_trajectory.csv'):
        if p.exists():
            return ss.read_csv(p)
    return None


def render(runs, table, out_dir, scale=3, cols=COLS, out_fn=None, titles=None, prefix='drift_calib',
           run_note=None, overview_title=None):
    """Per-run PNG (x scale, nearest) + overview. cols / out_fn(run, col) / titles: default the drift_calib maps;
    run_note: text after the run id in each per-run title; overview_title: the overview's title."""
    out_fn = out_fn or out_of
    titles = titles or TITLE
    COLS = cols
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    out_dir.mkdir(parents=True, exist_ok=True)
    vis = visual(out_dir)
    pngs = {}
    COL = {'clean': '#1a7f37', 'doubled': '#b35900', 'false jump': '#c62828', 'refused': '#6a1b9a'}

    def panels(run):
        maps = {c: load_map(out_fn(run, c)) for c in COLS}
        boxes = []
        for m in maps.values():
            if m is None:
                continue
            img, res, (ox, oy) = m
            rows, cols = np.nonzero(img < 128)
            h = img.shape[0]
            boxes.append((ox + cols.min() * res, ox + (cols.max() + 1) * res,
                          oy + (h - 1 - rows.max()) * res, oy + (h - rows.min()) * res))
        b = np.array(boxes)
        return maps, (b[:, 0].min() - 0.4, b[:, 1].max() + 0.4, b[:, 2].min() - 0.4, b[:, 3].max() + 0.4)

    def draw(ax, run, c, m, win, fs):
        ax.set_facecolor((205 / 255,) * 3)
        r = table[(run, c)]
        lab = labels(r)
        eye = vis.get('%s %s' % (run, c))
        if m is not None:
            img, res, (ox, oy) = m
            h, w = img.shape
            ax.imshow(img, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
                      extent=(ox, ox + w * res, oy, oy + h * res))
            tr = traj_of(run, c, out_fn)
            if tr:
                a = np.array(tr)
                ax.plot(a[:, 1], a[:, 2], '-', color='#1e88e5', lw=1.0, alpha=0.8)
                ax.plot(a[0, 1], a[0, 2], 'o', ms=10, mfc='none', mec='#00c853', mew=2.5)
                ax.plot(a[-1, 1], a[-1, 2], 's', ms=9, mfc='none', mec='#d50000', mew=2.5)
            for cl in r.get('closures') or []:
                if cl.get('false') and cl.get('x') is not None:
                    ax.plot(cl['x'], cl['y'], 'x', ms=18, mew=4, color='#d50000')
            if run in ss.TRUE_END:
                tx, ty, th = ss.TRUE_END[run]
                ax.plot(tx, ty, '*', ms=14, color='#ff9800', mec='k')
        else:
            ax.text(0.5, 0.5, 'NO MAP', transform=ax.transAxes, ha='center', va='center', fontsize=fs * 1.5,
                    color='#6a1b9a', weight='bold')
        ax.set_xlim(win[0], win[1])
        ax.set_ylim(win[2], win[3])
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        sub = []
        if r.get('end_err_m') is not None:
            sub.append('end %.2f m' % r['end_err_m'])
        if r.get('status') == 'ok':
            lp = r.get('lap')
            sub.append('lap %s' % ('%.2f m' % lp['d_m'] if lp else 'none'))
            j = r.get('jump_max_m') or {}
            sub.append('jump %.2f m' % j.get('m', float('nan')))
            cl = r.get('closures') or []
            if not (cl and cl[0].get('odom')):
                sub.append('LC %d/%d false' % (len(cl), sum(x['false'] for x in cl)))
        head = (eye or ' + '.join(lab)).upper()
        if eye and eye != ' + '.join(lab):
            head += '  (auto: %s)' % ' + '.join(lab)
        ax.set_title('%s\n%s' % (titles[c], head), fontsize=fs, color=COL.get((eye or lab[0]).split(' + ')[0], 'k'),
                     weight='bold', linespacing=1.2)
        ax.text(0.5, -0.01, '\n'.join([' | '.join(sub[:2]), ' | '.join(sub[2:])]), transform=ax.transAxes,
                ha='center', va='top', fontsize=fs * 0.7)

    for run in runs:
        maps, win = panels(run)
        wpx = (win[1] - win[0]) / 0.05 * scale
        hpx = (win[3] - win[2]) / 0.05 * scale
        fs = 30
        top = 3.4 * fs * 1.39
        bot = 2.4 * fs * 0.7 * 1.39
        dpi = 100
        colw = max(wpx, 620) + 24
        fig = plt.figure(figsize=(colw * len(COLS) / dpi, (hpx + top + bot + 20) / dpi), dpi=dpi)
        W, H = fig.get_size_inches() * dpi
        for i, c in enumerate(COLS):
            ax = fig.add_axes([(12 + i * colw + (colw - 24 - wpx) / 2) / W, (bot + 10) / H, wpx / W, hpx / H])
            draw(ax, run, c, maps[c], win, fs)
        fig.suptitle('%s   %s   (start o green, end square red, true end * orange, false closure X red;'
                     ' verdict = my reading of this picture, auto label in brackets when different)'
                     % (run, run_note if run_note is not None else 'kg %.4f' % K), fontsize=fs * 0.75, y=1 - 8 / H,
                     va='top')
        p = out_dir / ('%s_%s.png' % (prefix, run))
        fig.savefig(p, dpi=dpi)
        plt.close(fig)
        pngs[run] = p
        print('-> %s' % p)
    # overview: rows = runs, columns = maps
    fs = 16
    pw = {run: panels(run) for run in runs}
    ratio = [min(1.0, (w[3] - w[2]) / (w[1] - w[0])) for _, w in pw.values()]
    fig, axes = plt.subplots(len(runs), len(COLS), figsize=(5.4 * len(COLS), sum(5.4 * r + 1.6 for r in ratio)),
                             dpi=100, squeeze=False, gridspec_kw=dict(height_ratios=[r + 0.3 for r in ratio]))
    for i, run in enumerate(runs):
        maps, win = pw[run]
        for k, c in enumerate(COLS):
            draw(axes[i][k], run, c, maps[c], win, fs)
        axes[i][0].set_ylabel(run, fontsize=fs + 2, weight='bold')
    fig.suptitle(overview_title or ('Gyro scale kg %.4f, offline: old base | B3_A02 | corrected EKF + slam '
                                    'loop_search_max 0.4 | 0.5 | odom loop (Ahmad)' % K), fontsize=fs + 5, weight='bold')
    fig.tight_layout(rect=(0, 0, 1, 0.985))
    p = out_dir / ('%s_overview.png' % prefix)
    fig.savefig(p, dpi=100)
    plt.close(fig)
    print('-> %s' % p)
    return pngs, p


# ---------------------------------------------------------------- self-test

def self_test():
    t = ss.variant_text(ss.REPO_YAML.read_text(), {'loop_search_maximum_distance': 0.4}, 'L04')
    assert re.search(r'(?m)^\s*loop_search_maximum_distance: 0.4   # slam_sweep L04$', t)
    assert len(t.splitlines()) == len(ss.REPO_YAML.read_text().splitlines())
    ok = dict(status='ok', run='20261216_175936', lap=dict(d_m=0.1, h_deg=2, t_s=90), lap_gate=True,
              jump_max_m=dict(m=0.05, deg=2, t_s=10, x=0, y=0), jump_max_deg=dict(m=0.05, deg=2, t_s=10, x=0, y=0),
              closures=[], wall_m=0.07)
    assert labels(ok) == ['clean']
    assert labels(dict(ok, end_err_m=0.5, end_err_deg=3)) == ['doubled']
    fj = dict(ok, closures=[dict(t_s=56.0, jump_m=0.8, false=True, x=-2, y=5)])
    assert labels(fj) == ['false jump'] and len(hairpin(fj)) == 1
    assert not hairpin(dict(ok, closures=[dict(t_s=70.0, jump_m=0.8, false=True)]))
    assert labels(dict(ok, lap_gate=False, lap=None)) == ['refused']
    assert labels(dict(status='refused')) == ['refused'] and labels(dict(status='no map (OSError)')) == ['refused']
    assert labels(dict(status='timeout')) == ['FAIL(timeout)']
    assert 'hairpin false closure YES' in line_of(fj) and 'lap gate PASS' in line_of(ok)
    print('PASS: drift_calib: variant yaml (only loop_search_maximum_distance), labels clean / doubled / false jump '
          '/ refused, hairpin window %g-%g s, report line.' % HAIRPIN_S)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', choices=['run', 'score', 'render'])
    ap.add_argument('--runs', nargs='+', default=ss.RUNS)
    ap.add_argument('--configs', nargs='+', default=list(NEW), choices=list(NEW))
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--odom-repo', default=ODOM_REPO,
                    help='worktree of ahmad/mapping-odom-loop-20261217 (default $ODOM_REPO); needed for odom')
    ap.add_argument('--out', default=str(OUT))
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if a.cmd is None:
        ap.error('run, score, render or --self-test')
    out = Path(a.out).expanduser()
    if a.cmd == 'run' and 'odom' in a.configs and not a.odom_repo:
        ap.error('odom needs --odom-repo (git worktree add --detach DIR origin/ahmad/mapping-odom-loop-20261217)')
    if a.cmd == 'run':
        t0 = time.monotonic()
        for run in a.runs:
            print('== %s' % run, flush=True)
            for c in a.configs:
                if c == 'odom':
                    build_odom(run, a.force, a.odom_repo)
                else:
                    build_slam(run, c, a.force)
        print('total %.0f s' % (time.monotonic() - t0))
    out.mkdir(parents=True, exist_ok=True)
    table = report(a.runs, out / 'drift_calib.json')
    if a.cmd in ('run', 'render'):
        render(a.runs, table, out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
