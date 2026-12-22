#!/usr/bin/env python3
"""pp_cpp_compare.py (17 Dec, item P2): the C++ Pure Pursuit core (f1tenth_pure_pursuit_cpp pp_core, via its
pp_core_check program) against the Python Tracker of pure_pursuit_driver.py on the same tick inputs.

Inputs per run = exactly what pure_pursuit_driver.py --replay feeds its Tracker: every 0.05 s over the run's
AUTO_ACTIVE time, the AMCL pose (/amcl_shadow/pose of the run bag) composed with the odometry TF (odom -> base_link,
interpolated), the VESC speed (/odom_vesc_observe), pose age 0.02 s, AMCL std and age; the mux mode = the recorded
/control/status mode at that time (fresh). The C++ side composes the pose itself (correction(amcl, odom at the AMCL
stamp) * odom now). Parameter sets: the run's own driver_params (run_info.json), then the opt-in paths
(steer_delay_s 0.25 + lookahead_curv_k 1.5 + lookahead_min_from_xte) and speed_profile toggled. Compared: publish,
reason, idx, active (equal), speed / steer / xte / heading error / Ld / Ld_base / kappa_ahead / target / v_target /
AMCL age (max |diff|) and the P3 plan (61 points). PASS = every discrete field equal and every number within 1e-6.

  pp_cpp_compare.py [--runs 20261216_182616 20261216_183038] [--evidence DIR] [--work DIR] [--bin PATH]
  pp_cpp_compare.py --write-vectors DIR        synthetic path + 600 ticks + the Python outputs (gtest)
Bags are copied to --work first (read_bag writes a .db3 next to the .zstd).
"""
import argparse
import csv
import glob
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import params as vp  # noqa: E402
import pure_pursuit_driver as ppd  # noqa: E402

INPUT_COLS = ['t', 'am_x', 'am_y', 'am_yaw', 'oa_x', 'oa_y', 'oa_yaw', 'o_x', 'o_y', 'o_yaw', 'v', 'pose_age',
              'std_xy', 'std_yaw', 'amcl_age', 'mode', 'fresh']
OUT_COLS = ['t', 'publish', 'reason', 'speed', 'steer', 'xte', 'heading_err', 'Ld', 'Ld_base', 'kappa_ahead', 'tx',
            'ty', 'v_target', 'idx', 'active', 'amcl_age_eff', 'px', 'py']
NUM = ['speed', 'steer', 'xte', 'heading_err', 'Ld', 'Ld_base', 'kappa_ahead', 'tx', 'ty', 'v_target', 'amcl_age_eff']
TOL = 1e-6
STRING_KEYS = ('path_csv', 'map_frame', 'odom_frame', 'base_frame', 'amcl_pose_topic', 'speed_topic')


def r17(v):
    return '' if v is None else repr(float(v))


def ticks_from_run(folder):
    """run folder (bag/ copied) -> input rows (dicts) as --replay builds them"""
    import analyze
    data = analyze.read_bag(str(Path(folder) / 'bag'))
    ob = []
    for t, m in data.get('/tf', []):
        for tf in m.transforms:
            if tf.header.frame_id == 'odom' and tf.child_frame_id == 'base_link':
                q = tf.transform.rotation
                ob.append((tf.header.stamp.sec + 1e-9 * tf.header.stamp.nanosec, tf.transform.translation.x,
                           tf.transform.translation.y,
                           math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
    ob = np.array(sorted(ob))
    am = []
    for t, m in data.get('/amcl_shadow/pose', []):
        q = m.pose.pose.orientation
        c = m.pose.covariance
        am.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position.x, m.pose.pose.position.y,
                   math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)), c[0], c[7], c[35]))
    am = np.array(am)
    vel = np.array([(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.twist.twist.linear.x)
                    for t, m in data.get('/odom_vesc_observe', [])])
    st = []
    for t, m in data.get('/control/status', []):
        try:
            st.append((t, json.loads(m.data).get('mode')))
        except ValueError:
            pass
    act = np.array([t for t, md in st if md == 'AUTO_ACTIVE'])
    t0, t1 = act.min(), act.max()
    st_t = np.array([t for t, _ in st])
    unw = np.unwrap(ob[:, 3])

    def odom_at(t):
        return (float(np.interp(t, ob[:, 0], ob[:, 1])), float(np.interp(t, ob[:, 0], ob[:, 2])),
                ppd.wrap(float(np.interp(t, ob[:, 0], unw))))

    rows = []
    for t in np.arange(t0 - 1.0, t1 + 1.0, 0.05):          # 1 s either side: the inactive / ramp paths too
        k = np.searchsorted(am[:, 0], t) - 1
        j = np.searchsorted(st_t, t) - 1
        mode = st[j][1] if j >= 0 and st[j][1] else 'NONE'
        if k < 0:
            rows.append(dict(t=float(t), v=float(np.interp(t, vel[:, 0], vel[:, 1])), pose_age=None, std_xy=None,
                             std_yaw=None, amcl_age=None, mode=mode, fresh=1, am=None))
            continue
        rows.append(dict(t=float(t), am=tuple(float(q) for q in am[k, 1:4]), oa=odom_at(am[k, 0]), o=odom_at(t),
                         v=float(np.interp(t, vel[:, 0], vel[:, 1])) if len(vel) else 0.0, pose_age=0.02,
                         std_xy=math.sqrt(max(am[k, 4], am[k, 5])), std_yaw=math.degrees(math.sqrt(am[k, 6])),
                         amcl_age=float(t - am[k, 0]), mode=mode, fresh=1))
    return rows


def write_inputs(rows, fn):
    with open(fn, 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(INPUT_COLS)
        for r in rows:
            a = r.get('am')
            pose_cols = ([r17(q) for q in a] + [r17(q) for q in r['oa']] + [r17(q) for q in r['o']]) if a else [''] * 9
            w.writerow([r17(r['t'])] + pose_cols + [r17(r['v']), r17(r['pose_age']), r17(r['std_xy']),
                                                    r17(r['std_yaw']), r17(r['amcl_age']), r['mode'], r['fresh']])


def write_params(params, fn):
    with open(fn, 'w') as f:
        for k, v in params.items():
            if k in STRING_KEYS:
                continue
            f.write('%s=%s\n' % (k, ('true' if v else 'false') if isinstance(v, bool) else repr(float(v))))


def python_outputs(path_csv, params, wheelbase, rows):
    tr = ppd.Tracker(ppd.load_path(path_csv), params, wheelbase=wheelbase)
    out = []
    for r in rows:
        pose = ppd.compose(ppd.correction(r['am'], r['oa']), r['o']) if r.get('am') else None
        s = tr.step(pose, r['v'], r['t'], pose_age=r['pose_age'], std_xy=r['std_xy'], std_yaw_deg=r['std_yaw'],
                    amcl_age=r['amcl_age'], mux_mode=r['mode'], mux_fresh=bool(r['fresh']))
        o = dict(t=r['t'], publish=int(s['publish']), reason=s['reason'] or '', speed=s['speed'], steer=s['steer'])
        if 'xte' in s:
            o.update(xte=s['xte'], heading_err=s['heading_err'], Ld=s['Ld'], Ld_base=s['Ld_base'],
                     kappa_ahead=s['kappa_ahead'], tx=s['target'][0], ty=s['target'][1], v_target=s['v_target'],
                     idx=s['idx'], active=int(s['active']), amcl_age_eff=s['amcl_age_eff'])
            px, py = ppd.plan_points(tr.path, s['idx'], pose)
            o.update(px=[float(q) for q in px], py=[float(q) for q in py])
        out.append(o)
    return out


def write_outputs(outs, fn):
    with open(fn, 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(OUT_COLS)
        for o in outs:
            row = [r17(o['t']), o['publish'], o['reason'], r17(o['speed']), r17(o['steer'])]
            if 'xte' in o:
                row += [r17(o[k]) for k in ('xte', 'heading_err', 'Ld', 'Ld_base', 'kappa_ahead', 'tx', 'ty',
                                            'v_target')]
                row += [o['idx'], o['active'], r17(o['amcl_age_eff']), ';'.join(r17(q) for q in o['px']),
                        ';'.join(r17(q) for q in o['py'])]
            else:
                row += [''] * 13
            w.writerow(row)


def read_cpp(fn):
    out = []
    with open(fn) as f:
        for r in csv.DictReader(f):
            o = dict(t=float(r['t']), publish=int(r['publish']), reason=r['reason'], speed=float(r['speed']),
                     steer=float(r['steer']))
            if r['xte'] != '':
                for k in NUM[2:]:
                    o[k] = float(r[k]) if r[k] != '' else None
                o.update(idx=int(r['idx']), active=int(r['active']), px=[float(q) for q in r['px'].split(';')],
                         py=[float(q) for q in r['py'].split(';')])
            out.append(o)
    return out


def compare(py, cc):
    """-> dict(ticks, discrete_mismatches, max_abs per field, plan_max_abs, first mismatch)"""
    res = dict(ticks=len(py), discrete_mismatches=0, max_abs={k: 0.0 for k in NUM}, plan_max_abs=0.0, first=None,
               published=sum(o['publish'] for o in py), reasons={})
    if len(py) != len(cc):
        res['first'] = 'row count %d vs %d' % (len(py), len(cc))
        res['discrete_mismatches'] = abs(len(py) - len(cc))
        return res
    for a, b in zip(py, cc):
        if a['reason']:
            res['reasons'][a['reason']] = res['reasons'].get(a['reason'], 0) + 1
        disc = [a['publish'] == b['publish'], a['reason'] == b['reason'], ('xte' in a) == ('xte' in b)]
        if 'xte' in a and 'xte' in b:
            disc += [a['idx'] == b['idx'], a['active'] == b['active'], len(a['px']) == len(b['px'])]
        if not all(disc):
            res['discrete_mismatches'] += 1
            res['first'] = res['first'] or dict(t=a['t'], py={k: a.get(k) for k in ('publish', 'reason', 'idx')},
                                                cpp={k: b.get(k) for k in ('publish', 'reason', 'idx')})
            continue
        for k in NUM:
            if a.get(k) is None and b.get(k) is None:
                continue
            if (a.get(k) is None) != (b.get(k) is None):
                res['discrete_mismatches'] += 1
                continue
            res['max_abs'][k] = max(res['max_abs'][k], abs(a[k] - b[k]))
        if 'px' in a:
            res['plan_max_abs'] = max(res['plan_max_abs'], float(np.max(np.abs(np.array(a['px']) - b['px']))),
                                      float(np.max(np.abs(np.array(a['py']) - b['py']))))
    res['max_abs_all'] = max(list(res['max_abs'].values()) + [res['plan_max_abs']])
    res['pass'] = res['discrete_mismatches'] == 0 and res['max_abs_all'] <= TOL
    return res


def find_bin(arg):
    for c in ([arg] if arg else []) + [str(REPO / 'install/f1tenth_pure_pursuit_cpp/lib/f1tenth_pure_pursuit_cpp/pp_core_check')]:
        if c and Path(c).exists():
            return c
    raise SystemExit('pp_core_check not found: colcon build --packages-select f1tenth_pure_pursuit_cpp')


def param_sets(base):
    b = {k: v for k, v in base.items() if k in ppd.DEFAULTS}
    v2 = dict(b, steer_delay_s=0.25, lookahead_curv_k=1.5, lookahead_min_from_xte=True)
    v3 = dict(b, speed_profile=not b.get('speed_profile', False), v_max_mps=max(float(b.get('speed_mps', 0.3)),
                                                                                  float(b.get('v_max_mps', 1.0))))
    return [('run', b), ('opt_in', v2), ('profile_toggled', v3)]


def write_vectors(out):
    """synthetic oval + noisy ticks (dropouts, mode changes, stale AMCL, a relocalisation jump) -> path.csv,
    params_<n>.txt, inputs_<n>.csv, expected_<n>.csv for test/test_pp_core.cpp"""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    ov = ppd.oval_path(3.0, 1.2)
    with open(out / 'path.csv', 'w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['x', 'y', 'yaw', 's', 'curvature'])
        for i in range(ov['n']):
            w.writerow([r17(ov['x'][i]), r17(ov['y'][i]), r17(ov['yaw'][i]), r17(ov['s'][i]), r17(ov['kappa'][i])])
    path = ppd.load_path(out / 'path.csv')
    rng = np.random.default_rng(20261217)
    rows = []
    t, s, amt = 100.0, 0.3, None
    for i in range(600):
        t += 0.05
        v = 0.0 if i < 20 or 460 <= i < 490 else min(1.6, 0.05 * (i - 20) * 0.5)
        s += v * 0.05
        k = int(np.argmin(np.abs(path['s'] - (s % path['length']))))
        x = path['x'][k] + 0.15 * math.sin(0.01 * i) - math.sin(path['yaw'][k]) * 0.1 * math.cos(0.03 * i)
        y = path['y'][k] + math.cos(path['yaw'][k]) * 0.1 * math.cos(0.03 * i)
        th = path['yaw'][k] + 0.1 * math.sin(0.05 * i)
        if 270 <= i < 275:
            x += 1.5                                                    # relocalisation jump
        if amt is None or rng.random() < 0.4 or (400 <= i < 430):      # 400-430: AMCL silent (stale while moving)
            if not 400 <= i < 430:
                amt = t
        o = (float(rng.normal(0, 3)), float(rng.normal(0, 3)), float(rng.uniform(-math.pi, math.pi)))
        am = (float(x), float(y), float(th))
        oa = o                                                          # odom at the AMCL stamp: same frame shift
        mode = 'AUTO_ACTIVE' if 30 <= i < 570 and not 200 <= i < 215 else ('STOP' if i < 30 else 'AUTO_ARMED')
        rows.append(dict(t=t, am=am if not (140 <= i < 147) else None, oa=oa, o=o,
                         v=v + float(rng.normal(0, 0.02)) if i % 50 else None,
                         pose_age=None if 140 <= i < 147 else (0.02 if i % 97 else 0.35),
                         std_xy=0.05 if i % 131 else 0.5, std_yaw=2.0, amcl_age=t - amt if not 140 <= i < 147 else None,
                         mode=mode, fresh=0 if 330 <= i < 335 else 1))
    wb = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    sets = [dict(), dict(speed_profile=True, v_max_mps=1.5, lookahead_gain_s=0.8, lookahead_max_m=2.2),
            dict(steer_delay_s=0.25, lookahead_curv_k=1.5, lookahead_min_from_xte=True, speed_mps=1.0),
            dict(amcl_age_from_motion_start=False, max_xte_m=0.2, max_heading_err_deg=5.5)]
    write_inputs(rows, out / 'inputs.csv')
    for n, prm in enumerate(sets):
        full = dict(ppd.DEFAULTS, **prm)
        write_params(full, out / ('params_%d.txt' % n))
        outs = python_outputs(out / 'path.csv', full, wb, rows)
        for i, o in enumerate(outs):                                    # the plan on every 20th tick (file size)
            if i % 20 and 'px' in o:
                o['px'], o['py'] = [], []
        write_outputs(outs, out / ('expected_%d.csv' % n))
    (out / 'wheelbase.txt').write_text(repr(wb) + '\n')
    print('wrote %s: path.csv (%d points), %d parameter sets x %d ticks' % (out, ov['n'], len(sets), len(rows)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', nargs='+', default=['20261216_182616', '20261216_183038'])
    ap.add_argument('--evidence', default=str(Path.home() / 'Data/real_car_evidence'))
    ap.add_argument('--work', default=None)
    ap.add_argument('--bin', default=None)
    ap.add_argument('--write-vectors', default=None)
    a = ap.parse_args()
    if a.write_vectors:
        write_vectors(a.write_vectors)
        return 0
    if not a.work:
        raise SystemExit('--work DIR is required (bags are copied there)')
    exe = find_bin(a.bin)
    wb = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    work = Path(a.work)
    allpass, summary = True, {}
    for rid in a.runs:
        src = Path(glob.glob(str(Path(a.evidence) / 'real_car_tests' / (rid + '_*armed')))[0])
        dst = work / src.name
        if not (dst / 'bag' / 'metadata.yaml').exists():
            dst.mkdir(parents=True, exist_ok=True)
            shutil.copytree(src / 'bag', dst / 'bag', dirs_exist_ok=True)
        info = json.loads((src / 'run_info.json').read_text())
        dp = info['driver_params']
        path_csv = dp['path_csv'].replace('/home/ftenth/f1tenth_hw_evidence', a.evidence)
        rows = ticks_from_run(dst)
        write_inputs(rows, dst / 'pp_inputs.csv')
        for name, prm in param_sets(dp):
            full = dict(ppd.DEFAULTS, **prm)
            write_params(full, dst / ('pp_params_%s.txt' % name))
            py = python_outputs(path_csv, full, wb, rows)
            subprocess.run([exe, path_csv, str(dst / ('pp_params_%s.txt' % name)), repr(wb), str(dst / 'pp_inputs.csv'),
                            str(dst / ('pp_cpp_%s.csv' % name))], check=True)
            res = compare(py, read_cpp(dst / ('pp_cpp_%s.csv' % name)))
            allpass &= res['pass']
            summary['%s/%s' % (rid, name)] = res
            print('%s %-16s ticks %d (published %d, stops %s): discrete mismatches %d, max |diff| %.3g (plan %.3g) -> %s'
                  % (rid, name, res['ticks'], res['published'], res['reasons'] or '-', res['discrete_mismatches'],
                     res['max_abs_all'], res['plan_max_abs'], 'PASS' if res['pass'] else 'FAIL %s' % res['first']))
    (work / 'pp_cpp_compare.json').write_text(json.dumps(summary, indent=1, default=str))
    print('%s: C++ pp_core == Python Tracker on %s (every discrete field equal, numbers within %g)'
          % ('PASS' if allpass else 'FAIL', ', '.join(a.runs), TOL))
    return 0 if allpass else 1


if __name__ == '__main__':
    sys.exit(main())
