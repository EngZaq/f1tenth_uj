#!/usr/bin/env python3
"""MPC car tests (16 Dec): what a run of pure_pursuit_driver with controller mpc / mpc_shadow / pp says, and whether
the next step (MPC_CAR_TESTS.md) may go ahead. Read-only: no ROS node, nothing published, the run folder unchanged.

  mpc_analyze.py <run folder> [--compare <PP run folder>] [--json out.json]
  mpc_analyze.py --latest [--compare-latest-pp]      newest auto_pp run in ~/f1tenth_hw_evidence/real_car_tests
  mpc_analyze.py --bench                             MPC time per tick on THIS computer (run it on the Jetson)
  mpc_analyze.py --self-test                         no ROS, no bag

From the bag (sqlite3 read like steer_delay.py; zstd bags unpacked as a temp copy):
  1. run: controller, AUTO_ACTIVE time while moving, speed, cross-track error (XTE) RMS / max from
     /pure_pursuit/status (moving > 0.3 m/s, AUTO_ACTIVE), stop reasons seen.
     22 Dec: the XTE RMS / max of the verdict leave out the standing start like the judge (pure_pursuit_driver
     xte_split): from the first moving tick with v >= 0.9 x the run's largest commanded speed, or 4 s after the first
     moving tick if that comes first. The whole-run numbers stay in the report ("whole run incl. start"). 21 Dec:
     the taped start was 0.43 m / 40 deg off the line, so the whole-run max was the start on every MPC run.
  2. steering chain (steer_delay.py --stages): drive -> servo lag, servo -> yaw dead time Td + lag tau; the MPC
     settings that follow: mpc_delay_s = drive->servo + Td + 0.05 s (pose age / loop), mpc_tau_s = tau.
  3. steering offset: the MPC's own estimate (status mpc_offset_rad, last half of the run, its spread) and the one
     the yaw rate gives directly (steady samples, offset of the wheel angle implied by the gyro vs the command).
  4. mpc_shadow: steer_mpc vs steer_pp (RMS, max, correlation) while AUTO_ACTIVE and moving.
  5. verdict for the next step and the exact SESSION_PP_ARGS line to use.
"""
import argparse
import json
import math
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import os
for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):   # as pure_pursuit_driver.py (20 Dec)
    os.environ.setdefault(_v, '1')
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import steer_delay as sd  # noqa: E402

STATUS = '/pure_pursuit/status'
MOVING = 0.3
START_FRAC = 0.9                 # 22 Dec: XTE of the verdict from v >= 0.9 x target (judge, xte_split) ...
START_MOTION_S = 4.0             # ... or 4 s after the first moving tick, whichever comes first
DELAY_RANGE = (0.10, 0.40)       # mpc_delay_s validate allows [0, 0.5]; outside this the fit is suspect
GATE = dict(shadow_valid_frac=0.95, offset_abs_max=0.06, offset_spread_max=0.025, xte_max_m=0.30, min_moving_s=20.0,
            xte_rms_tol_m=0.01, xte_rms_tol_frac=0.15)
# 20 Dec (MPC-2, first real MPC lap): offset_spread_max 0.015 -> 0.025 rad (with the MPC steering, 1.0 m/s, one lap:
# 0.0195; the estimate moves in every bend transient, |median| 0.010 rad); 'not worse than PP' now allows the
# localisation noise: RMS within max(0.01 m, 15 %) of the PP run (MPC-2 0.042 vs PP-1 0.039 m, AMCL xy std 0.03 m)


# ---------------------------------------------------------------- bag

def _read(db, names):
    """{topic: [(t, msg)]}: rclpy (car / laptop with ROS) or, without ROS, the rosbags package"""
    try:
        return sd.read_topics(db, names)
    except ImportError:
        pass
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    ts = get_typestore(Stores.ROS2_HUMBLE)
    ts.register(get_types_from_msg('float32 steering_angle\nfloat32 steering_angle_velocity\nfloat32 speed\n'
                                   'float32 acceleration\nfloat32 jerk', 'ackermann_msgs/msg/AckermannDrive'))
    ts.register(get_types_from_msg('std_msgs/Header header\nackermann_msgs/AckermannDrive drive',
                                   'ackermann_msgs/msg/AckermannDriveStamped'))
    out = {}
    with Reader(Path(db).parent) as r:
        conns = [c for c in r.connections if c.topic in names]
        for c, t, raw in r.messages(connections=conns):
            out.setdefault(c.topic, []).append((t * 1e-9, ts.deserialize_cdr(raw, c.msgtype)))
    return out


def load(run):
    """run folder -> {topic: [(t, msg)]} for steer_delay's topics + the PP status"""
    src = sd.find_bag(run)
    names = set(sd.TOPICS.values()) | {STATUS}
    if src.suffix == '.zstd':
        tmp = Path(tempfile.mkdtemp(prefix='mpc_analyze_'))
        try:
            db = tmp / src.name[:-len('.zstd')]
            try:
                subprocess.run(['zstd', '-q', '-d', str(src), '-o', str(db)], check=True)
            except FileNotFoundError:
                import zstandard
                with open(src, 'rb') as i, open(db, 'wb') as o:
                    zstandard.ZstdDecompressor().copy_stream(i, o)
            meta = src.parent / 'metadata.yaml'
            if meta.exists():
                shutil.copy(meta, tmp / 'metadata.yaml')
            return _read(db, names)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    return _read(src, names)


def status_rows(data):
    """/pure_pursuit/status JSON -> list of (t, dict)"""
    out = []
    for t, m in data.get(STATUS, []):
        try:
            out.append((t, json.loads(m.data)))
        except (ValueError, AttributeError):
            pass
    return out


# ---------------------------------------------------------------- analysis (pure: arrays in, dicts out)

def run_summary(rows):
    """status rows -> controller, moving AUTO time, speed, XTE, stop reasons, offset estimate, shadow agreement"""
    if not rows:
        return dict(error='no %s in the bag (not a pure_pursuit_driver run?)' % STATUS)
    t = np.array([r[0] for r in rows])
    st = [r[1] for r in rows]
    ctrl = next((s['controller'] for s in reversed(st) if s.get('controller')), 'pp')
    act = np.array([bool(s.get('active')) and s.get('mux_mode') == 'AUTO_ACTIVE' for s in st])
    v = np.array([float(s.get('v_meas') or 0.0) for s in st])
    mov = act & (v > MOVING)
    dt = np.diff(t, append=t[-1])
    xte = np.array([abs(float(s['xte'])) if s.get('xte') is not None else np.nan for s in st])
    # 22 Dec: the standing start out of the verdict numbers (judge rule, or 4 s of motion if that comes first)
    cmd = np.array([float(s['speed']) if s.get('speed') is not None else np.nan for s in st])
    target = float(np.nanmax(cmd[mov])) if mov.any() and np.isfinite(cmd[mov]).any() else None
    from_t, rule = None, None
    if mov.any():
        t_mov0 = float(t[mov][0])
        fast = mov & (v >= START_FRAC * target) if target and target > 0 else np.zeros_like(mov)
        t_fast = float(t[fast][0]) if fast.any() else None
        if t_fast is not None and t_fast <= t_mov0 + START_MOTION_S:
            from_t, rule = t_fast, 'v >= %.1f x %.2f m/s' % (START_FRAC, target)
        else:
            from_t, rule = t_mov0 + START_MOTION_S, '%.0f s after the first motion' % START_MOTION_S
    at = mov & (t >= from_t) if from_t is not None else np.zeros_like(mov)
    reasons = {}
    for s in st:
        if s.get('reason'):
            reasons[s['reason']] = reasons.get(s['reason'], 0) + 1
    out = dict(controller=ctrl, status_ticks=len(st), moving_auto_s=round(float(dt[mov].sum()), 1),
               v_mean=round(float(v[mov].mean()), 2) if mov.any() else None,
               v_max=round(float(v[mov].max()), 2) if mov.any() else None,
               xte_rms=round(float(np.sqrt(np.nanmean(xte[at] ** 2))), 3) if at.any() else None,
               xte_max=round(float(np.nanmax(xte[at])), 3) if at.any() else None,
               xte_from_s=None if from_t is None else round(from_t - float(t[0]), 2), xte_from_rule=rule,
               target_mps=None if target is None else round(target, 3),
               xte_rms_all=round(float(np.sqrt(np.nanmean(xte[mov] ** 2))), 3) if mov.any() else None,
               xte_max_all=round(float(np.nanmax(xte[mov])), 3) if mov.any() else None, stop_ticks=reasons)
    if ctrl in ('mpc', 'mpc_shadow'):
        off = np.array([float(s['mpc_offset_rad']) if s.get('mpc_offset_rad') is not None else np.nan for s in st])
        late = mov & (np.cumsum(mov) > mov.sum() / 2)
        if late.any():
            out['offset_rad'] = round(float(np.nanmedian(off[late])), 4)
            out['offset_spread_rad'] = round(float(np.nanpercentile(off[late], 90) - np.nanpercentile(off[late], 10)),
                                             4)
        yr = np.array([s.get('yaw_rate') is not None for s in st])
        out['yaw_rate_frac'] = round(float(yr[mov].mean()), 3) if mov.any() else None
        sm = np.array([float(s['steer_mpc']) if s.get('steer_mpc') is not None else np.nan for s in st])
        sp = np.array([float(s['steer_pp']) if s.get('steer_pp') is not None else np.nan for s in st])
        ok = mov & np.isfinite(sm) & np.isfinite(sp)
        out['mpc_valid_frac'] = round(float(ok.sum() / max(1, mov.sum())), 3)
        if ok.sum() > 20:
            d = sm[ok] - sp[ok]
            out['mpc_vs_pp'] = dict(rms_rad=round(float(np.sqrt(np.mean(d ** 2))), 4),
                                    max_rad=round(float(np.abs(d).max()), 4),
                                    corr=round(float(np.corrcoef(sm[ok], sp[ok])[0, 1]), 3),
                                    mean_rad=round(float(d.mean()), 4))
    return out


def yaw_offset(t_drive, steer, t_yaw, wz, t_v, v, wheelbase, td=0.10, tau=0.11):
    """the steering offset the gyro sees: wheel angle atan(L wz / v) minus the command (dead time td, lag tau), on
    steady samples (command change < 0.15 rad/s) with v > 0.5 -> (median rad, n) or (None, n)"""
    if len(t_drive) < 50 or len(t_yaw) < 50:
        return None, 0
    grid = np.arange(max(t_drive[0], t_yaw[0], t_v[0]) + 1.0, min(t_drive[-1], t_yaw[-1], t_v[-1]), 0.01)
    if grid.size < 200:
        return None, 0
    idx = np.clip(np.searchsorted(t_drive, grid - td) - 1, 0, len(t_drive) - 1)
    c = sd.lowpass(steer[idx], tau)
    vv = np.interp(grid, t_v, v)
    w = np.interp(grid, t_yaw, wz)
    m = (vv > 0.5) & (np.abs(np.gradient(c, 0.01)) < 0.15) & (np.abs(c) < 0.15)
    if m.sum() < 100:
        return None, int(m.sum())
    k = np.arctan(wheelbase * w[m] / vv[m]) - c[m]
    return round(float(np.median(k)), 4), int(m.sum())


def recommend(st):
    """steer_delay stages -> (mpc_delay_s, mpc_tau_s, why) or (None, None, why)"""
    ds, f = st.get('drive->servo'), st.get('fit')
    if not f:
        return None, None, 'no servo -> yaw fit (moving segments >= 1 s at > 1 m/s needed)'
    lag = ds['delay_s'] if ds else 0.04
    d = round(lag + f['td_s'] + 0.05, 2)
    why = 'drive->servo %.3f + Td %.2f + 0.05 pose/loop = %.2f s; tau %.2f s (fit rms %.4f 1/m, n %d)' % (
        lag, f['td_s'], d, f['tau_s'], f['rms'], f['n'])
    if not DELAY_RANGE[0] <= d <= DELAY_RANGE[1]:
        return None, None, why + ': OUTSIDE %.2f-%.2f s, check the bag before using it' % DELAY_RANGE
    return d, max(0.02, f['tau_s']), why


def verdict(summ, rec_delay, compare=None):
    """-> (GO bool, list of reasons, next step text)"""
    ctrl, why = summ.get('controller'), []
    if summ.get('error'):
        return False, [summ['error']], None
    if (summ.get('moving_auto_s') or 0) < GATE['min_moving_s']:
        why.append('only %.0f s moving in AUTO (need >= %.0f s: 3 laps)' % (summ.get('moving_auto_s') or 0,
                                                                            GATE['min_moving_s']))
    if ctrl == 'pp':
        why.append('controller pp: a baseline run (use it with --compare); the MPC steps need mpc_shadow first')
        return False, why, None
    if (summ.get('yaw_rate_frac') or 0) < 0.95:
        why.append('yaw rate in only %.0f %% of the moving ticks (/ekf_shadow/in/imu missing or stale)' %
                   (100 * (summ.get('yaw_rate_frac') or 0)))
    if summ.get('offset_rad') is None or abs(summ['offset_rad']) > GATE['offset_abs_max']:
        why.append('steering offset estimate %s rad (allowed |offset| <= %.2f)' % (summ.get('offset_rad'),
                                                                                  GATE['offset_abs_max']))
    elif summ.get('offset_spread_rad', 1) > GATE['offset_spread_max']:
        why.append('offset estimate not steady: 10-90 %% spread %.3f rad (allowed %.3f)' % (
            summ['offset_spread_rad'], GATE['offset_spread_max']))
    if rec_delay is None:
        why.append('no usable steering delay from this bag (see the steering line)')
    if ctrl == 'mpc_shadow':
        if summ.get('mpc_valid_frac', 0) < GATE['shadow_valid_frac']:
            why.append('MPC steering computed in only %.0f %% of the moving ticks' % (100 * summ.get('mpc_valid_frac',
                                                                                                    0)))
    else:
        if summ.get('stop_ticks', {}).get('XTE_TOO_LARGE') or summ.get('stop_ticks', {}).get(
                'HEADING_ERROR_TOO_LARGE'):
            why.append('stopped on XTE / heading: %s' % summ['stop_ticks'])
        if (summ.get('xte_max') or 9) > GATE['xte_max_m']:
            why.append('XTE max %.3f m > %.2f m' % (summ.get('xte_max') or 9, GATE['xte_max_m']))
        if compare and compare.get('xte_rms') is not None and summ.get('xte_rms') is not None \
                and summ['xte_rms'] > compare['xte_rms'] + max(GATE['xte_rms_tol_m'],
                                                               GATE['xte_rms_tol_frac'] * compare['xte_rms']):
            why.append('XTE RMS %.3f m worse than the PP run %.3f m (+ max(%.2f m, %.0f %%) noise allowance)' % (
                summ['xte_rms'], compare['xte_rms'], GATE['xte_rms_tol_m'], 100 * GATE['xte_rms_tol_frac']))
    return not why, why, None


def next_args(summ, rec_delay, rec_tau, go):
    if not go:
        return 'repeat this step (fix the reasons above first)'
    ctrl = summ['controller']
    v = summ.get('v_max') or 0.0
    # 20 Dec: the NEXT line keeps the driver's MPC defaults (0.10 / 0.12 / r_du 30, chosen on the 20 Dec bags in the
    # simulation that reproduces the car runs). The fit printed above is information only: it is command -> yaw (it
    # includes the yaw build-up the MPC's model already has) and on 20 Dec it ranged 0.10-0.26 s between runs.
    args = ""
    if ctrl == 'mpc_shadow':
        return ("SESSION_PP_ARGS='-p controller:=mpc%s' tools/real_car_tests/session.sh race 1.0 <map_dir>   (MPC-2)" % args)
    nxt = {1.0: '1.5 <map_dir> --profile   (MPC-3; PP-3 at 1.5 the same day)',
           1.5: '2.0 <map_dir> --profile   (MPC-4; PP-4 at 2.0 --profile the same day)'}
    step = next((s for k, s in sorted(nxt.items()) if v <= k + 0.1), None)
    if step is None:
        return ('done: 2.0 m/s passed. 2.5 / 3.0 are allowed by the stack since 17 Dec (V1-V5, 15 A brake gate): '
                'a team decision, one step at a time, each after its PP baseline')
    return "SESSION_PP_ARGS='-p controller:=mpc%s' tools/real_car_tests/session.sh race %s" % (args, step)


# ---------------------------------------------------------------- report

def analyse_run(run, wheelbase, tables):
    data = load(run)
    rows = status_rows(data)
    summ = run_summary(rows)
    s = sd.series(data)
    st = sd.stages(s, tables, wheelbase) if 'servo' in s and 'v' in s else {}
    d, tau, why = recommend(st) if st else (None, None, 'bag has no servo command / speed')
    off = (None, 0)
    if 'drive_steer' in s and 'v' in s and ('shadow_gz' in s or 'gyro_z' in s):
        g = s['shadow_gz'] if 'shadow_gz' in s else s['gyro_z']
        off = yaw_offset(*s['drive_steer'], *g, *s['v'], wheelbase, td=(st.get('fit') or {}).get('td_s', 0.10),
                         tau=max(0.01, (st.get('fit') or {}).get('tau_s', 0.11)))
    return dict(run=str(run), summary=summ, stages=st, mpc_delay_s=d, mpc_tau_s=tau, delay_why=why,
                gyro_offset_rad=off[0], gyro_offset_n=off[1])


def print_report(r, cmp=None):
    s = r['summary']
    print('run %s' % r['run'])
    if s.get('error'):
        print('  ' + s['error'])
    else:
        print('  controller %s: %.1f s moving in AUTO, v mean %s / max %s m/s, XTE RMS %s / max %s m (verdict: from '
              '%s s, %s), stop ticks %s'
              % (s['controller'], s['moving_auto_s'], s['v_mean'], s['v_max'], s['xte_rms'], s['xte_max'],
                 s.get('xte_from_s'), s.get('xte_from_rule'), s['stop_ticks'] or 'none'))
        print('  whole run incl. start: XTE RMS %s / max %s m' % (s.get('xte_rms_all'), s.get('xte_max_all')))
        if 'offset_rad' in s:
            print('  MPC offset estimate %+.4f rad (%+.1f deg), 10-90 %% spread %.4f rad; yaw rate in %.0f %% of '
                  'moving ticks' % (s['offset_rad'], math.degrees(s['offset_rad']), s.get('offset_spread_rad', 0),
                                    100 * (s.get('yaw_rate_frac') or 0)))
        if 'mpc_vs_pp' in s:
            m = s['mpc_vs_pp']
            print('  steer_mpc - steer_pp: RMS %.3f rad, max %.3f rad, mean %+.4f rad, correlation %.2f (valid %.0f '
                  '%% of moving ticks)' % (m['rms_rad'], m['max_rad'], m['mean_rad'], m['corr'],
                                           100 * s['mpc_valid_frac']))
    print('  gyro offset (wheel angle from the yaw rate - command, steady samples): %s' % (
        'n/a' if r['gyro_offset_rad'] is None else '%+.4f rad (%+.1f deg, n %d)' % (
            r['gyro_offset_rad'], math.degrees(r['gyro_offset_rad']), r['gyro_offset_n'])))
    print('  steering chain: %s' % r['delay_why'])
    if cmp:
        c = cmp['summary']
        print('  compared with %s (%s): XTE RMS %s / max %s m at v max %s m/s' % (
            cmp['run'], c.get('controller'), c.get('xte_rms'), c.get('xte_max'), c.get('v_max')))
    go, why, _ = verdict(s, r['mpc_delay_s'], cmp['summary'] if cmp else None)
    print('VERDICT: %s' % ('GO' if go else 'NO-GO'))
    for w in why:
        print('  - ' + w)
    print('NEXT: ' + next_args(s, r['mpc_delay_s'], r['mpc_tau_s'], go) if s.get('controller') != 'pp' else
          'NEXT: (baseline run, nothing to decide)')
    return go


def latest(pattern='*_auto_pp_*'):
    import params as vp
    root = Path(vp.evidence_root())
    runs = sorted((p for p in root.glob(pattern) if p.is_dir()), key=lambda p: p.name)
    if not runs:
        raise SystemExit('no %s run in %s' % (pattern, root))
    return runs


def bench(n=400):
    """time per tick of the MPC (and PP) on this computer, on a 21 m test oval"""
    import pure_pursuit_driver as pp
    path = pp.oval_path(6.0, 1.5)
    res = {}
    for c in ('pp', 'mpc'):
        tr = pp.Tracker(path, dict(controller=c, speed_mps=1.5), 0.26)
        t0 = time.perf_counter()
        for i in range(n):
            k = (i * 3) % path['n']
            tr.step((path['x'][k], path['y'][k] + 0.03, path['yaw'][k]), 1.5, i * 0.05, yaw_rate=0.3)
        res[c] = (time.perf_counter() - t0) / n * 1e3
    ok = res["mpc"] < 10.0
    print('per tick: PP %.2f ms, MPC %.2f ms -> %s (MPC must stay < 10 ms at 20 Hz; the Jetson also runs the '
          'rest of the stack)' % (res['pp'], res['mpc'], 'PASS' if ok else 'FAIL: tell Zaid'))
    return ok


# ---------------------------------------------------------------- self-test

def self_test():
    rng = np.random.default_rng(1)
    # status rows of a shadow run: moving 60 s at 20 Hz, offset settles at 0.03, steer_mpc ~ steer_pp
    rows = []
    for i in range(1500):
        t = i * 0.05
        a = 20 <= i < 1400
        sp = 0.2 * math.sin(t)
        rows.append((t, dict(controller='mpc_shadow', active=a, mux_mode='AUTO_ACTIVE' if a else 'ARMED',
                             v_meas=1.5 if a else 0.0, xte=0.05 * math.sin(3 * t), reason=None, steer_pp=sp,
                             steer_mpc=sp + rng.normal(0, 0.01), mpc_offset_rad=0.03 * (1 - math.exp(-t / 3)),
                             yaw_rate=0.3)))
    s = run_summary(rows)
    assert s['controller'] == 'mpc_shadow' and abs(s['moving_auto_s'] - 69.0) < 0.2, s
    assert abs(s['offset_rad'] - 0.03) < 0.001 and s['offset_spread_rad'] < 0.002, s
    assert s['mpc_vs_pp']['rms_rad'] < 0.012 and s['mpc_vs_pp']['corr'] > 0.99 and s['mpc_valid_frac'] == 1.0, s
    assert abs(s['xte_max'] - 0.05) < 0.002, s
    # 22 Dec: a standing start 0.45 m off the line: the verdict XTE starts at v >= 0.9 x target (or 4 s of motion
    # if earlier); the whole-run numbers keep the start
    rows2 = []
    for i in range(1500):
        t = i * 0.05
        a = i >= 20
        vv = min(2.0, max(0.0, 0.8 * (t - 1.0))) if a else 0.0          # 0.8 m/s^2 from t = 1 s: 1.8 m/s at t 3.25 s
        rows2.append((t, dict(controller='mpc', active=a, mux_mode='AUTO_ACTIVE' if a else 'ARMED', v_meas=vv,
                              speed=2.0 if a else 0.0, xte=0.45 if t < 3.0 else 0.05 * math.sin(3 * t),
                              reason=None, mpc_offset_rad=0.01, yaw_rate=0.3, steer_mpc=0.1 * math.sin(t),
                              steer_pp=0.1 * math.sin(t))))
    s3 = run_summary(rows2)
    assert s3['xte_max_all'] == 0.45 and abs(s3['xte_max'] - 0.05) < 0.002, s3
    assert abs(s3['xte_from_s'] - 3.25) < 0.051 and s3['xte_from_rule'].startswith('v >= 0.9 x 2.00'), s3
    rows3 = [(t, dict(r, speed=3.0)) for t, r in rows2]                    # 0.9 x 3.0 never reached in 4 s: 4 s rule
    s4 = run_summary(rows3)
    assert s4['xte_from_rule'] == '4 s after the first motion' and abs(s4['xte_from_s'] - 5.4) < 0.051, s4   # moving from 1.4 s
    assert verdict(dict(s3, v_max=2.0), 0.15)[0] and not verdict(dict(s3, v_max=2.0, xte_max=s3['xte_max_all']), 0.15)[0]
    stg = dict(fit=dict(td_s=0.08, tau_s=0.12, K=1.0, c=0.0, rms=0.05, n=3000), **{'drive->servo': dict(delay_s=0.04)})
    d, tau, why = recommend(stg)
    assert d == 0.17 and tau == 0.12, (d, tau, why)
    go, why, _ = verdict(s, d)
    assert go, why
    assert "SESSION_PP_ARGS='-p controller:=mpc' tools/real_car_tests/session.sh race 1.0" in next_args(s, d, tau, go)
    # an unsteady offset, a missing gyro, too little driving and a bad delay each say NO-GO
    s2 = dict(s, offset_spread_rad=0.05)
    assert not verdict(s2, d)[0]
    assert not verdict(dict(s, yaw_rate_frac=0.2), d)[0]
    assert not verdict(dict(s, moving_auto_s=5.0), d)[0]
    assert recommend(dict(fit=dict(td_s=0.5, tau_s=0.1, rms=0.1, n=500), **{'drive->servo': None}))[0] is None
    # an MPC run: GO to the next speed only without stops, XTE max <= 0.30 and RMS not worse than PP
    m = dict(s, controller='mpc', v_max=1.02, xte_max=0.12, xte_rms=0.05, stop_ticks={})
    assert verdict(m, d, dict(xte_rms=0.08))[0]
    assert '1.5 <map_dir> --profile' in next_args(m, d, tau, True)
    assert not verdict(dict(m, xte_max=0.35), d)[0] and not verdict(m, d, dict(xte_rms=0.035))[0] \
        and verdict(m, d, dict(xte_rms=0.045))[0]   # 20 Dec: within max(0.01 m, 15 %) of PP passes
    assert not verdict(dict(m, stop_ticks=dict(XTE_TOO_LARGE=3)), d)[0]
    assert '2.0 --profile' in next_args(dict(m, v_max=1.5), d, tau, True)
    assert 'done' in next_args(dict(m, v_max=2.0), d, tau, True)
    # the gyro offset: a car turning 0.03 rad more than commanded, 0.1 s late
    T = np.arange(0, 60, 0.01)
    cmd = np.where((T % 10) < 5, 0.05, -0.05)
    tdr, sdr = T[::5], cmd[::5]
    wheel = sd.lowpass(np.interp(T - 0.10, T, cmd), 0.11) + 0.03
    wz = 1.5 * np.tan(wheel) / 0.26
    off, n = yaw_offset(tdr, sdr, T, wz, T, np.full(T.size, 1.5), 0.26)
    assert off is not None and abs(off - 0.03) < 0.005 and n > 1000, (off, n)
    print('PASS: mpc_analyze: status summary (moving AUTO time, XTE, offset median / spread, steer_mpc vs steer_pp); '
          'recommended mpc_delay_s = drive->servo + Td + 0.05, tau from the fit, refused outside 0.10-0.40 s; '
          'verdict GO / NO-GO (shadow: offset steady and < 0.06 rad, yaw rate present, MPC valid >= 95 %%, >= 20 s; '
          'MPC: no XTE / heading stop, XTE max <= 0.30 m, RMS not worse than PP) and the next SESSION_PP_ARGS line; '
          'gyro offset recovers 0.030 rad (got %.4f); 22 Dec: verdict XTE without the standing start (0.45 m start: '
          'whole run 0.45, verdict 0.05; from v >= 0.9 x target, or 4 s after the first motion if earlier). No ROS.' % off)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', nargs='?')
    ap.add_argument('--latest', action='store_true')
    ap.add_argument('--compare')
    ap.add_argument('--compare-latest-pp', action='store_true',
                    help='compare with the newest run before this one whose controller is pp')
    ap.add_argument('--json')
    ap.add_argument('--bench', action='store_true')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if a.bench:
        return 0 if bench() else 1
    import params as vp
    wheelbase = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    tables = sd.load_tables(sd.DEFAULT_CONVERTER_YAML)
    runs = latest() if (a.latest or a.compare_latest_pp) else None
    run = Path(a.run) if a.run else (runs[-1] if runs else None)
    if run is None:
        ap.error('give a run folder or --latest')
    r = analyse_run(run, wheelbase, tables)
    cmp = None
    if a.compare:
        cmp = analyse_run(Path(a.compare), wheelbase, tables)
    elif a.compare_latest_pp:
        for p in reversed(runs):
            if p != run:
                c = analyse_run(p, wheelbase, tables)
                if c['summary'].get('controller') == 'pp':
                    cmp = c
                    break
    go = print_report(r, cmp)
    if a.json:
        Path(a.json).write_text(json.dumps(dict(r, compare=cmp, go=go), indent=2, default=str))
    return 0


if __name__ == '__main__':
    sys.exit(main())
