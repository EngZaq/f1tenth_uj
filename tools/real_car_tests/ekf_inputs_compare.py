#!/usr/bin/env python3
"""14 Dec (A8): proof that the C++ EKF input node (src/localization/f1tenth_ekf_inputs) gives the same output as
ekf_shadow_inputs.py. Offline and deterministic; nothing is published, no ROS graph.

  ekf_inputs_compare.py <run folder | bag folder | .db3 | .db3.zstd> [...] [--cli PATH] [--out DIR]
      Reads the run bag's inputs (/sensors/core, /imu/data_raw, /odom_rf2o, /t1b_stop_converter/status) in receive
      order (bag timestamp), adds the node's 5 s status timer, and runs the SAME event list through
        - the Python functions of ekf_shadow_inputs.py (vesc_msg / imu_msg / rf2o_msg, StillCalib, brake_active:
          the callbacks of its Inputs node, line by line), and
        - the C++ core (ekf_inputs_cli of the package: events CSV in, outputs CSV out).
      Compares every output: same count and order, stamp identical, values within 1e-9, covariances identical.
      Both calibrate from the first 200 still IMU samples of the bag (retry on motion, as live).
      A .zstd bag is unpacked to a temp folder (removed); the run folder is never written.
  ekf_inputs_compare.py --live <reference bag> <output bag> [--brake-window S]
      Live replay check: the reference bag holds the recorded Python outputs (/recorded/ekf_shadow/in/* or
      /ekf_shadow/in/*), the output bag the C++ node's /ekf_shadow/in/*; matched by (topic, stamp). Differences of
      vesc_dw within --brake-window s of a brake-phase change are reported separately (callback order).
  ekf_inputs_compare.py --fit-calib <bag> --calib-out FILE --launch-id ID
      Recovers the recorded Python node's IMU calibration from its recorded /imu/data_raw -> /ekf_shadow/in/imu pairs
      (least squares: yaw = up . gyro - up . bias, accel = forward . a x G0 / |g|) and writes it as the C++ node's
      calibration file, so a live replay can compare the IMU output too (the Python node calibrated before the bag).
  ekf_inputs_compare.py --self-test
"""
import argparse
import contextlib
import json
import os
import shutil
import sqlite3
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import ekf_shadow_inputs as ei  # noqa: E402

INPUTS = ('/sensors/core', '/imu/data_raw', '/odom_rf2o', '/t1b_stop_converter/status')
OUTS = ('vesc', 'vesc_dw', 'imu', 'rf2o')
STATUS_TIMER_NS = 5_000_000_000      # ekf_shadow_inputs.py: self.create_timer(5.0, self.check_status)
VALUE_TOL = 1e-9


# ---------------------------------------------------------------- bag reading
def find_bag(arg):
    p = Path(arg).expanduser()
    if p.is_file():
        return p
    for d in (p, p / 'bag'):
        if d.is_dir():
            for pat in ('*.db3', '*.db3.zstd'):
                f = sorted(d.glob(pat))
                if f:
                    return f[0]
    raise SystemExit('no bag (*.db3 or *.db3.zstd) in %s or %s/bag' % (p, p))


@contextlib.contextmanager
def opened(arg):
    """-> path of a readable .db3 (a .zstd is unpacked into a temp folder, removed afterwards)"""
    src = find_bag(arg)
    if src.suffix != '.zstd':
        yield src
        return
    tmp = Path(tempfile.mkdtemp(prefix='ekf_inputs_compare_'))
    try:
        out = tmp / src.name[:-len('.zstd')]
        subprocess.run(['zstd', '-q', '-d', str(src), '-o', str(out)], check=True)
        yield out
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def read_ns(db, names):
    """-> [(t_ns, topic, msg)] for the topics in names, in bag order (timestamp, then insertion id)"""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    con = sqlite3.connect('file:%s?mode=ro' % db, uri=True)
    try:
        rows = con.execute('SELECT id, name, type FROM topics').fetchall()
        want = {i: (n, get_message(t)) for i, n, t in rows if n in names}
        out = []
        if want:
            q = ('SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN (%s) ORDER BY timestamp, id'
                 % ','.join(str(i) for i in want))
            for tid, ts, data in con.execute(q):
                n, cls = want[tid]
                out.append((int(ts), n, deserialize_message(bytes(data), cls)))
    finally:
        con.close()
    return out


# ---------------------------------------------------------------- events
def events_from(msgs):
    """bag messages -> events in receive order, with the 5 s status timer of the node (first tick 5 s after the
    first message; a tick at T runs before a message received after T)"""
    ev = []
    if not msgs:
        return ev
    t0 = msgs[0][0]
    tick = t0 + STATUS_TIMER_NS
    for t, topic, m in msgs:
        while tick <= t:
            ev.append(('check_status', tick, None))
            tick += STATUS_TIMER_NS
        kind = {'/sensors/core': 'core', '/imu/data_raw': 'imu', '/odom_rf2o': 'rf2o',
                '/t1b_stop_converter/status': 'status'}[topic]
        ev.append((kind, t, m))
    return ev


def events_csv(ev):
    r = repr
    lines = []
    for kind, t, m in ev:
        if kind == 'core':
            lines.append('core,%d,%d,%d,%s' % (t, m.header.stamp.sec, m.header.stamp.nanosec, r(m.state.speed)))
        elif kind == 'imu':
            g, a = m.angular_velocity, m.linear_acceleration
            lines.append('imu,%d,%d,%d,%s' % (t, m.header.stamp.sec, m.header.stamp.nanosec,
                                              ','.join(r(float(x)) for x in (g.x, g.y, g.z, a.x, a.y, a.z))))
        elif kind == 'rf2o':
            lines.append('rf2o,%d,%d,%d,%s,%s' % (t, m.header.stamp.sec, m.header.stamp.nanosec,
                                                  r(m.twist.twist.linear.x), r(m.twist.twist.angular.z)))
        elif kind == 'status':
            lines.append('status,%d,%s' % (t, m.data.encode('utf-8').hex()))
        else:
            lines.append('check_status,%d' % t)
    return '\n'.join(lines) + '\n'


# ---------------------------------------------------------------- the Python side (ekf_shadow_inputs.py Inputs)
def odom_row(topic, o):
    return [topic, o.header.stamp.sec, o.header.stamp.nanosec, o.twist.twist.linear.x, o.twist.twist.angular.z] + \
        list(o.pose.covariance) + list(o.twist.covariance)


def imu_row(o):
    return ['imu', o.header.stamp.sec, o.header.stamp.nanosec, o.angular_velocity.z, o.linear_acceleration.x] + \
        list(o.orientation_covariance) + list(o.angular_velocity_covariance) + list(o.linear_acceleration_covariance)


def python_outputs(ev, gain):
    """The callbacks of ekf_shadow_inputs.py main() / class Inputs on the event list (degeneracy off, rf2o_stamp
    source, the defaults). -> (rows, calibration dict, log lines)"""
    st = dict(calib=ei.StillCalib(), cal=None, braking=False, status_at=None)
    rows, logs = [], []
    for kind, t, m in ev:
        if kind == 'status':                                       # on_status
            st['braking'], st['status_at'] = ei.brake_active(m.data), t
        elif kind == 'check_status':                               # check_status
            if st['status_at'] is None or (t - st['status_at']) > 1e9:
                st['braking'] = False
        elif kind == 'core':                                       # on_core
            for key, dw in (('vesc', False), ('vesc_dw', True)):
                rows.append(odom_row(key, ei.vesc_msg(m.header.stamp, m.state.speed, st['braking'], gain, dw)))
        elif kind == 'imu':                                        # on_imu
            g, a = m.angular_velocity, m.linear_acceleration
            if st['cal'] is None:
                st['calib'].add((g.x, g.y, g.z), (a.x, a.y, a.z))
                if len(st['calib'].g) >= ei.StillCalib.SAMPLES:
                    r = st['calib'].result()
                    if r and not r['moving']:
                        st['cal'] = r
                        logs.append('calibration OK at %d' % t)
                    else:
                        logs.append('calibration MOTION at %d' % t)
                        st['calib'] = ei.StillCalib()
                continue
            rows.append(imu_row(ei.imu_msg(m.header.stamp, (g.x, g.y, g.z), (a.x, a.y, a.z), st['cal'])))
        elif kind == 'rf2o':                                       # on_rf2o (degeneracy off, source stamp)
            rows.append(odom_row('rf2o', ei.rf2o_msg(m, False, None)))
    return rows, st['cal'], logs


# ---------------------------------------------------------------- the C++ side
def find_cli(explicit=None):
    if explicit:
        return explicit
    try:
        from ament_index_python.packages import get_package_prefix
        p = Path(get_package_prefix('f1tenth_ekf_inputs')) / 'lib' / 'f1tenth_ekf_inputs' / 'ekf_inputs_cli'
        if p.exists():
            return str(p)
    except Exception:  # noqa: BLE001
        pass
    raise SystemExit('ekf_inputs_cli not found: colcon build --packages-select f1tenth_ekf_inputs, source install/'
                     'setup.bash (or --cli PATH)')


def cpp_outputs(csv_text, gain, cli):
    p = subprocess.run([cli, '--gain', repr(float(gain))], input=csv_text, capture_output=True, text=True, check=True)
    rows = []
    for line in p.stdout.splitlines():
        f = line.split(',')
        rows.append([f[0], int(f[1]), int(f[2])] + [float(x) for x in f[3:]])
    cal = None
    for line in p.stderr.splitlines():
        if line.startswith('calib '):
            cal = json.loads(line[len('calib '):])
    return rows, cal, p.stderr


# ---------------------------------------------------------------- comparison
def compare(py_rows, cpp_rows):
    """-> dict(per topic counts, mismatches list (first 10), max value difference)"""
    out = dict(n_python=len(py_rows), n_cpp=len(cpp_rows), per_topic={}, mismatches=[], n_mismatch=0, max_abs_diff=0.0)
    for k in OUTS:
        out['per_topic'][k] = [sum(1 for r in py_rows if r[0] == k), sum(1 for r in cpp_rows if r[0] == k)]
    if len(py_rows) != len(cpp_rows):
        out['n_mismatch'] += abs(len(py_rows) - len(cpp_rows))
        out['mismatches'].append('row count python %d vs cpp %d' % (len(py_rows), len(cpp_rows)))
    for i, (a, b) in enumerate(zip(py_rows, cpp_rows)):
        why = None
        if a[0] != b[0] or a[1] != b[1] or a[2] != b[2]:
            why = 'topic / stamp %s %d.%09d vs %s %d.%09d' % (a[0], a[1], a[2], b[0], b[1], b[2])
        elif len(a) != len(b):
            why = 'field count'
        else:
            nval = 2                                    # the two values; the rest = covariances (identical)
            for j in range(3, len(a)):
                d = abs(float(a[j]) - float(b[j]))
                if j < 3 + nval:
                    out['max_abs_diff'] = max(out['max_abs_diff'], d)
                    if not d <= VALUE_TOL:
                        why = '%s value %d: %r vs %r' % (a[0], j - 3, a[j], b[j])
                        break
                elif float(a[j]) != float(b[j]):
                    why = '%s covariance %d: %r vs %r' % (a[0], j - 3 - nval, a[j], b[j])
                    break
        if why:
            out['n_mismatch'] += 1
            if len(out['mismatches']) < 10:
                out['mismatches'].append('row %d: %s' % (i, why))
    return out


def run_offline(bag, cli, gain):
    with opened(bag) as db:
        msgs = read_ns(db, INPUTS)
    ev = events_from(msgs)
    py_rows, py_cal, py_logs = python_outputs(ev, gain)
    cpp_rows, cpp_cal, _ = cpp_outputs(events_csv(ev), gain, cli)
    res = compare(py_rows, cpp_rows)
    res['events'] = len(ev)
    res['inputs'] = {k: sum(1 for _, t, _m in msgs if t == k) for k in INPUTS}
    res['calibration'] = dict(python=None if py_cal is None else dict(
        bias=py_cal['bias'], up=py_cal['up'], g_norm=py_cal['g_norm'], tilt_deg=py_cal['tilt_deg']),
        cpp=cpp_cal, python_log=py_logs)
    if py_cal and cpp_cal:
        res['calibration']['max_diff'] = max(
            max(abs(a - b) for a, b in zip(py_cal['bias'], cpp_cal['bias'])),
            max(abs(a - b) for a, b in zip(py_cal['up'], cpp_cal['up'])),
            max(abs(a - b) for a, b in zip(py_cal['forward'], cpp_cal['forward'])),
            abs(py_cal['g_norm'] - cpp_cal['g_norm']))
    return res


# ---------------------------------------------------------------- live replay comparison
def _out_topic(name):
    for k in OUTS:
        if name.endswith('/ekf_shadow/in/' + k):
            return k
    return None


def load_outputs(bag, prefer_prefix=None):
    names = set()
    for k in OUTS:
        names |= {'/ekf_shadow/in/' + k, '/recorded/ekf_shadow/in/' + k}
    with opened(bag) as db:
        msgs = read_ns(db, names)
    have = {}
    for _t, n, m in msgs:
        if prefer_prefix is not None and not n.startswith(prefer_prefix):
            continue
        k = _out_topic(n)
        row = imu_row(m) if k == 'imu' else odom_row(k, m)
        have.setdefault(k, {}).setdefault((row[1], row[2]), []).append(row)
    return have


def brake_changes(bag):
    with opened(bag) as db:
        msgs = read_ns(db, {'/t1b_stop_converter/status'})
    out, prev = [], None
    for t, _n, m in msgs:
        b = ei.brake_active(m.data)
        if prev is not None and b != prev:
            out.append(t * 1e-9)
        prev = b
    return out


def compare_live(ref_bag, out_bag, brake_window=0.3):
    ref = load_outputs(ref_bag, '/recorded/') or load_outputs(ref_bag)
    if not any(ref.values()):
        ref = load_outputs(ref_bag)
    new = load_outputs(out_bag, '/ekf_shadow/')
    changes = brake_changes(ref_bag)
    res = {}
    for k in OUTS:
        r, n = ref.get(k, {}), new.get(k, {})
        common = sorted(set(r) & set(n))
        same = diff = boundary = 0
        maxd = 0.0
        examples = []
        for st in common:
            a, b = r[st][0], n[st][0]
            ok = True
            for j in range(3, len(a)):
                d = abs(float(a[j]) - float(b[j]))
                if j < 5:
                    maxd = max(maxd, d)
                    ok = ok and d <= VALUE_TOL
                else:
                    ok = ok and float(a[j]) == float(b[j])
            if ok:
                same += 1
                continue
            t = st[0] + st[1] * 1e-9
            if k == 'vesc_dw' and any(abs(t - c) <= brake_window for c in changes):
                boundary += 1
            else:
                diff += 1
                if len(examples) < 5:
                    examples.append(dict(stamp=t, python=a[3:5] + [a[5 + 36]], cpp=b[3:5] + [b[5 + 36]]))
        res[k] = dict(reference=sum(len(v) for v in r.values()), cpp=sum(len(v) for v in n.values()),
                      matched_stamps=len(common), identical=same, brake_boundary=boundary, other_diff=diff,
                      max_abs_value_diff=maxd, only_reference=len(set(r) - set(n)), only_cpp=len(set(n) - set(r)),
                      examples=examples)
    return res


# ---------------------------------------------------------------- calibration recovery (live replay)
def fit_calib(bag):
    import numpy as np
    with opened(bag) as db:
        msgs = read_ns(db, {'/imu/data_raw', '/ekf_shadow/in/imu', '/recorded/ekf_shadow/in/imu'})
    raw = {}
    out = {}
    for _t, n, m in msgs:
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        if n == '/imu/data_raw':
            raw[key] = m
        else:
            out[key] = m
    keys = sorted(set(raw) & set(out))
    if len(keys) < 100:
        raise SystemExit('only %d raw / output IMU pairs: cannot fit the calibration' % len(keys))
    G = np.array([[raw[k].angular_velocity.x, raw[k].angular_velocity.y, raw[k].angular_velocity.z, -1.0]
                  for k in keys])
    w = np.array([out[k].angular_velocity.z for k in keys])
    A = np.array([[raw[k].linear_acceleration.x, raw[k].linear_acceleration.y, raw[k].linear_acceleration.z]
                  for k in keys])
    ax = np.array([out[k].linear_acceleration.x for k in keys])
    sol_w = np.linalg.lstsq(G, w, rcond=None)[0]
    sol_a = np.linalg.lstsq(A, ax, rcond=None)[0]
    up = sol_w[:3]
    c = sol_w[3]                                # = up . bias
    kf = sol_a                                  # = forward * G0 / |g|
    kn = float(np.linalg.norm(kf))
    cal = dict(bias=[float(c * u) for u in up], up=[float(u) for u in up], forward=[float(x / kn) for x in kf],
               g_norm=float(ei.G0 / kn), gyro_std=0.0, tilt_deg=0.0)
    cal['gravity'] = [u * cal['g_norm'] for u in cal['up']]
    res_w = float(np.max(np.abs(G @ sol_w - w)))
    res_a = float(np.max(np.abs(A @ sol_a - ax)))
    return cal, dict(pairs=len(keys), max_resid_yaw=res_w, max_resid_ax=res_a, up_norm=float(np.linalg.norm(up)))


def write_calib(cal, path, launch_id):
    import time
    d = dict(launch_id=launch_id, unix_time=time.time(), **cal)
    Path(path).write_text(json.dumps(d) + '\n')


# ---------------------------------------------------------------- self-test
def self_test(cli=None):
    """Synthetic events through both sides: identical outputs; a status change flips vesc_dw; motion -> retry."""
    import math
    from builtin_interfaces.msg import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from vesc_msgs.msg import VescStateStamped
    ev = []
    t = 1_000_000_000
    for i in range(700):
        t += 10_000_000
        st = Time(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000)
        m = Imu()
        m.header.stamp = st
        mv = 0.05 * (-1) ** i if i < 200 else 0.0                       # first 200: moving -> retry
        drive = 0.3 * math.sin(i / 40.0) if i >= 400 else 0.0
        m.angular_velocity.x, m.angular_velocity.y = 0.001 + 0.1 * drive, -0.002
        m.angular_velocity.z = 0.003 + mv + drive + 1e-4 * (i % 2)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = 1.54 - drive, -0.50, -10.05
        ev.append(('imu', t, m))
        if i % 2 == 0:
            c = VescStateStamped()
            c.header.stamp = st
            c.state.speed = [0.0, 1500.0, 4200.0, -1999.0, 2000.0][i % 5]
            ev.append(('core', t + 1, c))
        if i % 3 == 0:
            o = Odometry()
            o.header.stamp = st
            o.twist.twist.linear.x, o.twist.twist.angular.z = 0.7 + 1e-3 * i, drive
            ev.append(('rf2o', t + 2, o))
        if i in (300, 350):
            ev.append(('status', t + 3, String(data='{"phase":"STOP_BRAKE"}' if i == 300 else '{"phase":"DRIVE"}')))
        if i == 500:
            ev.append(('status', t + 3, String(data='{"phase":"STOP_BRAKE"}')))
        if i == 650:
            ev.append(('check_status', t + 4, None))                    # status 1.5 s old -> braking off
    py_rows, py_cal, logs = python_outputs(ev, 8414.0)
    assert py_cal is not None and logs[0].startswith('calibration MOTION') and logs[1].startswith('calibration OK')
    dw = [r for r in py_rows if r[0] == 'vesc_dw']
    assert any(r[5 + 36] == ei.R_VESC_VX * ei.DEWEIGHT for r in dw) and any(r[5 + 36] == ei.R_VESC_VX for r in dw)
    cli = find_cli(cli)
    cpp_rows, cpp_cal, err = cpp_outputs(events_csv(ev), 8414.0, cli)
    res = compare(py_rows, cpp_rows)
    assert res['n_mismatch'] == 0, res
    assert res['per_topic']['imu'][0] == 700 - 400 and res['per_topic']['vesc'][0] == 350, res['per_topic']
    assert 'MOTION' in err and cpp_cal is not None
    # a deliberate difference is found
    bad = [list(r) for r in cpp_rows]
    bad[5][3] += 1e-6
    bad[7][5 + 36] *= 2
    assert compare(py_rows, bad)['n_mismatch'] == 2
    assert compare(py_rows, cpp_rows[:-1])['n_mismatch'] >= 1
    print('PASS: ekf_inputs_compare: %d synthetic events (motion retry, brake phase on / off, 1.5 s old status ->'
          % len(ev))
    print('      timer off, all ERPM de-weight cases) through ekf_shadow_inputs.py and the C++ core: %d outputs,'
          % len(py_rows))
    print('      0 mismatches (max value diff %.1e); an injected 1e-6 value / covariance change is caught.'
          % res['max_abs_diff'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='*')
    ap.add_argument('--cli', default=None)
    ap.add_argument('--gain', type=float, default=None, help='default: ekf_shadow_inputs.gain_from_params()')
    ap.add_argument('--out', default=None, help='write compare.json here')
    ap.add_argument('--live', nargs=2, metavar=('REF_BAG', 'OUT_BAG'))
    ap.add_argument('--brake-window', type=float, default=0.3)
    ap.add_argument('--fit-calib', default=None)
    ap.add_argument('--calib-out', default=None)
    ap.add_argument('--launch-id', default='')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test(a.cli)
        return 0
    if a.fit_calib:
        cal, info = fit_calib(a.fit_calib)
        print(json.dumps(dict(calibration=cal, fit=info), indent=1))
        if a.calib_out:
            write_calib(cal, a.calib_out, a.launch_id)
            print('written %s (launch_id %r)' % (a.calib_out, a.launch_id))
        return 0
    if a.live:
        res = compare_live(a.live[0], a.live[1], a.brake_window)
        print(json.dumps(res, indent=1))
        if a.out:
            Path(a.out).mkdir(parents=True, exist_ok=True)
            (Path(a.out) / 'live_compare.json').write_text(json.dumps(res, indent=1))
        bad = sum(v['other_diff'] for v in res.values())
        return 0 if bad == 0 else 1
    gain = a.gain if a.gain is not None else ei.gain_from_params()
    cli = find_cli(a.cli)
    allres = {}
    rc = 0
    for b in a.bags:
        res = run_offline(b, cli, gain)
        allres[str(b)] = res
        print('%s: events %d, outputs python %d / cpp %d, per topic %s, mismatches %d, max value diff %.2e'
              % (Path(b).name, res['events'], res['n_python'], res['n_cpp'], res['per_topic'], res['n_mismatch'],
                 res['max_abs_diff']))
        print('   calibration max diff python vs cpp: %s; python log %s'
              % (res['calibration'].get('max_diff'), res['calibration']['python_log']))
        for m in res['mismatches']:
            print('   ' + m)
        rc |= res['n_mismatch'] != 0
    if a.out:
        Path(a.out).mkdir(parents=True, exist_ok=True)
        (Path(a.out) / 'compare.json').write_text(json.dumps(allres, indent=1, default=str))
    return rc


if __name__ == '__main__':
    sys.exit(main())
