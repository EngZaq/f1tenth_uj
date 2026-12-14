#!/usr/bin/env python3
"""Steering delay of a recorded run (11 Dec): servo command -> measured yaw response.

  steer_delay.py <run folder | bag folder | bag_0.db3> [--converter-yaml Y] [--v-min 0.3] [--max-lag 1.0] [--stages]
  steer_delay.py --self-test

14 Dec --stages (default output unchanged, the stages printed after it, JSON key "stages"): per stage, on continuous
moving segments only (v > --stage-v-min, default 1.0 m/s, segments >= 1 s):
  drive -> servo      PP command (/exploration/drive) -> servo command curvature: cross-correlation lag (mux +
                      converter + VESC driver)
  servo -> curvature  servo command curvature -> measured curvature yaw rate / v (yaw rate from /ekf_shadow/in/imu
                      when the bag has it, else /imu/data_raw): cross-correlation lag AND a fit "dead time + first
                      order": curvature = K * lowpass(tau)(servo(t - Td)) + c, grid Td 0-0.35 s step 0.01, tau
                      0-0.30 s step 0.01, K / c least squares, reported with the rms residual
  drive -> curvature  PP command -> measured curvature (the whole chain)

Cross-correlates the curvature the servo was told to make, tan(delta(servo)) / wheelbase (delta from the converter's
per-side T3 table, inverted), with the measured curvature yaw_rate / v, while v > --v-min (default 0.3 m/s), for lags
0 .. --max-lag s (10 ms grid, parabolic peak). The servo command is held between samples (it is a step signal).
Yaw rate: the gyro (/imu/data_raw z; the sign is checked: a negative peak means the axis is flipped) and the EKF
twist (/ekf/odom angular z); v: /ekf/odom linear x, else /odom_vesc_observe. When the bag also has a driver command
(/exploration/drive, AckermannDriveStamped, the topic the drivers publish before the mux) the same is done for
driver command -> yaw response (adds the mux + converter + VESC path). The bag is read with sqlite3, only these
topics (no scans). A zstd-only bag is unpacked as a COPY in a temp folder, removed afterwards; the run stays as it
is.

What the number is: servo command published -> yaw rate of the car (servo travel, linkage, tyre build-up, and for
the EKF its own filter lag). The scan age before the driver decides is NOT in it: the driver's steer_delay_s should
be this plus the scan-to-command time (~1 scan period at 30 Hz with compute_on_scan, more with the 20 Hz timer).
Read-only: no ROS node, nothing published.
"""
import argparse
import json
import math
import shutil
import sqlite3
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
REPO = Path(__file__).resolve().parents[2]
DEFAULT_CONVERTER_YAML = REPO / 'config/real_car/t1b_converter_teleop_t3_2dec.yaml'
GRID_S = 0.01
TOPICS = dict(servo='/sensors/servo_position_command', imu='/imu/data_raw', ekf='/ekf/odom',
              vesc='/odom_vesc_observe', drive='/exploration/drive', shadow_imu='/ekf_shadow/in/imu')
STAGE_V_MIN = 1.0               # 14 Dec --stages: moving segments v > 1.0 m/s
STAGE_MIN_SEG_S = 1.0           # ... of at least 1 s
TD_GRID = np.round(np.arange(0.0, 0.3501, 0.01), 2)      # dead time 0 - 0.35 s
TAU_GRID = np.round(np.arange(0.0, 0.3001, 0.01), 2)     # first-order time constant 0 - 0.30 s


# ---------------------------------------------------------------- steering table (pure)

def load_tables(path):
    """converter yaml -> (offset, left [(delta, servo)], right [(delta, servo)])"""
    import yaml
    doc = yaml.safe_load(Path(path).read_text())
    q = doc['t1b_stop_converter']['ros__parameters']

    def pairs(flat):
        return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]
    return float(q['servo_offset']), pairs(q['steer_table_left']), pairs(q['steer_table_right'])


def servo_to_delta(servo, tables):
    """inverse of the per-side table (servo below the offset = left, positive delta); beyond the ends: the end"""
    offset, left, right = tables
    s = np.asarray(servo, dtype=float)
    lx, ly = np.array([p[1] for p in left]), np.array([p[0] for p in left])       # servo falls as delta rises
    rx, ry = np.array([p[1] for p in right]), np.array([p[0] for p in right])     # servo rises as delta falls
    out = np.where(s <= offset, np.interp(s, lx[::-1], ly[::-1]), np.interp(s, rx, ry))
    return out


# ---------------------------------------------------------------- signals (pure)

def hold(ts, vs, grid):
    """zero-order hold of a step signal on grid (before the first sample: nan)"""
    ts, vs = np.asarray(ts), np.asarray(vs)
    i = np.searchsorted(ts, grid, side='right') - 1
    out = np.where(i >= 0, vs[np.clip(i, 0, None)], np.nan)
    return out


def lin(ts, vs, grid, max_gap=0.2):
    """linear interpolation; nan where the nearest samples are more than max_gap apart (dropouts)"""
    ts, vs = np.asarray(ts), np.asarray(vs)
    out = np.interp(grid, ts, vs, left=np.nan, right=np.nan)
    i = np.clip(np.searchsorted(ts, grid), 1, ts.size - 1)
    gap = ts[i] - ts[i - 1]
    out[gap > max_gap] = np.nan
    return out


def xcorr_delay(k_cmd, k_meas, ok, max_lag_s, dt=GRID_S, min_n=200):
    """lag (s) >= 0 at which k_meas(t + lag) best matches k_cmd(t), Pearson r over samples where ok at t and t + lag.
    -> dict(delay_s, r, r_at_0, gain, n, sign) or None. sign -1: the best match is an inverted copy (flipped axis);
    then delay / r are for -k_meas."""
    best = None
    curve = []
    nl = int(round(max_lag_s / dt))
    for sign in (1.0, -1.0):
        rs = []
        for L in range(nl + 1):
            a, b = k_cmd[:k_cmd.size - L], sign * k_meas[L:]
            m = ok[:ok.size - L] & ok[L:] & np.isfinite(a) & np.isfinite(b)
            if m.sum() < min_n:
                rs.append(np.nan)
                continue
            aa, bb = a[m] - a[m].mean(), b[m] - b[m].mean()
            den = math.sqrt(float((aa * aa).sum() * (bb * bb).sum()))
            rs.append(float((aa * bb).sum() / den) if den > 0 else np.nan)
        rs = np.array(rs)
        if np.all(np.isnan(rs)):
            continue
        L = int(np.nanargmax(rs))
        if best is None or rs[L] > best[1][best[0]]:
            best = (L, rs, sign)
        if sign > 0:
            curve = rs
    if best is None:
        return None
    L, rs, sign = best
    frac = 0.0
    if 0 < L < rs.size - 1 and np.all(np.isfinite(rs[L - 1:L + 2])):
        y0, y1, y2 = rs[L - 1], rs[L], rs[L + 1]
        den = y0 - 2 * y1 + y2
        frac = 0.5 * (y0 - y2) / den if den < 0 else 0.0
    a, b = k_cmd[:k_cmd.size - L], sign * k_meas[L:]
    m = ok[:ok.size - L] & ok[L:] & np.isfinite(a) & np.isfinite(b)
    gain = float((a[m] * b[m]).sum() / (a[m] * a[m]).sum()) if (a[m] * a[m]).sum() > 0 else float('nan')
    return dict(delay_s=round((L + frac) * dt, 3), r=round(float(rs[L]), 3),
                r_at_0=None if not np.isfinite(rs[0]) else round(float(rs[0]), 3), gain=round(gain, 3),
                n=int(m.sum()), sign=int(sign), lag_curve_r=[None if not np.isfinite(x) else round(float(x), 3)
                                                             for x in (curve if len(curve) else rs)[::5]])


# ---------------------------------------------------------------- bag reading (sqlite, selected topics)

def find_bag(arg):
    """run folder / bag folder / .db3 / .db3.zstd -> (path of a .db3 or .zstd)"""
    p = Path(arg).expanduser()
    if p.is_file():
        return p
    for d in (p, p / 'bag'):
        if d.is_dir():
            db = sorted(d.glob('*.db3'))
            if db:
                return db[0]
            zs = sorted(d.glob('*.db3.zstd'))
            if zs:
                return zs[0]
    raise SystemExit('no bag (*.db3 or *.db3.zstd) in %s or %s/bag' % (p, p))


def read_topics(db_path, names):
    """{topic: [(t_s, msg)]} for the topics in names that the bag has (sqlite3, read-only)"""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    con = sqlite3.connect('file:%s?mode=ro' % db_path, uri=True)
    try:
        rows = con.execute('SELECT id, name, type FROM topics').fetchall()
        want = {i: (n, get_message(t)) for i, n, t in rows if n in names}
        out = {n: [] for n, _ in want.values()}
        if want:
            q = 'SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN (%s) ORDER BY timestamp' % \
                ','.join(str(i) for i in want)
            for tid, ts, data in con.execute(q):
                n, cls = want[tid]
                out[n].append((ts * 1e-9, deserialize_message(bytes(data), cls)))
    finally:
        con.close()
    return out


def load_bag(arg):
    """-> ({topic: [(t, msg)]}, description of the source)"""
    src = find_bag(arg)
    names = set(TOPICS.values())
    if src.suffix == '.zstd':
        tmp = Path(tempfile.mkdtemp(prefix='steer_delay_'))
        try:
            out = tmp / src.name[:-len('.zstd')]
            subprocess.run(['zstd', '-q', '-d', str(src), '-o', str(out)], check=True)
            return read_topics(out, names), '%s (unpacked copy in a temp folder, removed)' % src
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    return read_topics(src, names), str(src)


# ---------------------------------------------------------------- analysis

def series(data):
    """messages -> numpy arrays {servo, gyro_z, ekf_wz, v, drive_steer} as (t, value)"""
    s = {}
    if data.get(TOPICS['servo']):
        s['servo'] = (np.array([t for t, _ in data[TOPICS['servo']]]), np.array([m.data for _, m in data[TOPICS['servo']]]))
    if data.get(TOPICS['imu']):
        s['gyro_z'] = (np.array([t for t, _ in data[TOPICS['imu']]]),
                       np.array([m.angular_velocity.z for _, m in data[TOPICS['imu']]]))
    if data.get(TOPICS['ekf']):
        e = data[TOPICS['ekf']]
        s['ekf_wz'] = (np.array([t for t, _ in e]), np.array([m.twist.twist.angular.z for _, m in e]))
        s['v'] = (np.array([t for t, _ in e]), np.array([m.twist.twist.linear.x for _, m in e]))
        s['v_source'] = TOPICS['ekf']
    elif data.get(TOPICS['vesc']):
        e = data[TOPICS['vesc']]
        s['v'] = (np.array([t for t, _ in e]), np.array([m.twist.twist.linear.x for _, m in e]))
        s['v_source'] = TOPICS['vesc']
    if data.get(TOPICS['drive']):
        d = data[TOPICS['drive']]
        s['drive_steer'] = (np.array([t for t, _ in d]), np.array([m.drive.steering_angle for _, m in d]))
    if data.get(TOPICS['shadow_imu']):      # 14 Dec --stages: the EKF input gyro (calibrated, base frame)
        d = data[TOPICS['shadow_imu']]
        s['shadow_gz'] = (np.array([t for t, _ in d]), np.array([m.angular_velocity.z for _, m in d]))
    return s


def analyse(s, tables, wheelbase, v_min=0.3, max_lag_s=1.0):
    if 'servo' not in s or 'v' not in s:
        raise SystemExit('the bag needs %s and a speed (%s or %s)' % (TOPICS['servo'], TOPICS['ekf'], TOPICS['vesc']))
    t0 = max(s['servo'][0][0], s['v'][0][0])
    t1 = min(s['servo'][0][-1], s['v'][0][-1])
    grid = np.arange(t0, t1, GRID_S)
    v = lin(*s['v'], grid)
    ok = np.isfinite(v) & (v > v_min)
    k_servo = np.tan(servo_to_delta(hold(*s['servo'], grid), tables)) / wheelbase
    res = dict(v_min_mps=v_min, max_lag_s=max_lag_s, wheelbase_m=wheelbase, v_source=s.get('v_source'),
               moving_s=round(float(ok.sum()) * GRID_S, 1), v_mean_moving=round(float(np.nanmean(v[ok])), 3)
               if ok.any() else None, results={})
    for meas in ('gyro_z', 'ekf_wz'):
        if meas not in s:
            continue
        wz = lin(*s[meas], grid)
        with np.errstate(invalid='ignore', divide='ignore'):
            k_meas = np.where(ok, wz / v, np.nan)
        res['results']['servo->%s' % meas] = xcorr_delay(k_servo, k_meas, ok, max_lag_s)
        if 'drive_steer' in s:
            k_drive = np.tan(hold(*s['drive_steer'], grid)) / wheelbase
            res['results']['drive->%s' % meas] = xcorr_delay(k_drive, k_meas, ok, max_lag_s)
    if 'drive_steer' in s:
        # driver command -> servo command (mux + converter): servo as a curvature too
        k_drive = np.tan(hold(*s['drive_steer'], grid)) / wheelbase
        res['results']['drive->servo'] = xcorr_delay(k_drive, k_servo, np.isfinite(k_servo) & ok, max_lag_s)
    return res


def lowpass(x, tau, dt=GRID_S):
    """first-order low-pass of a step signal held between grid points (x[i] holds on [t_i, t_i+1)), exact:
    y[i] = y[i-1] + (1 - exp(-dt / tau)) (x[i-1] - y[i-1]); tau 0 = x. Starts at the first finite x; a nan input
    holds the state."""
    x = np.asarray(x, dtype=float)
    if tau <= 0:
        return x.copy()
    a = 1.0 - math.exp(-dt / tau)
    y = np.full_like(x, np.nan)
    prev = xin = np.nan
    for i, v in enumerate(x):
        if np.isfinite(prev) and np.isfinite(xin):
            prev = prev + a * (xin - prev)
        elif np.isfinite(v):
            prev = v
        y[i] = prev
        if np.isfinite(v):
            xin = v
    return y


def segments_mask(ok, min_len):
    """keep only runs of True at least min_len samples long"""
    out = np.zeros_like(ok, dtype=bool)
    i, n = 0, ok.size
    while i < n:
        if ok[i]:
            j = i
            while j < n and ok[j]:
                j += 1
            if j - i >= min_len:
                out[i:j] = True
            i = j
        else:
            i += 1
    return out


def fit_dead_time_lag(k_cmd, k_meas, ok, td_grid=TD_GRID, tau_grid=TAU_GRID, dt=GRID_S):
    """k_meas(t) = K lowpass(tau)(k_cmd(t - Td)) + c, least squares K, c for every (Td, tau) of the grids on the
    samples where ok -> dict(td_s, tau_s, K, c, rms, n) of the smallest rms, or None"""
    best = None
    for tau in tau_grid:
        f = lowpass(k_cmd, float(tau), dt)
        for td in td_grid:
            L = int(round(td / dt))
            x = np.full_like(f, np.nan)
            x[L:] = f[:f.size - L] if L else f
            m = ok & np.isfinite(x) & np.isfinite(k_meas)
            n = int(m.sum())
            if n < 200:
                continue
            A = np.vstack([x[m], np.ones(n)]).T
            coef, *_ = np.linalg.lstsq(A, k_meas[m], rcond=None)
            rms = float(np.sqrt(np.mean((A @ coef - k_meas[m]) ** 2)))
            if best is None or rms < best['rms']:
                best = dict(td_s=round(float(td), 2), tau_s=round(float(tau), 2), K=round(float(coef[0]), 3),
                            c=round(float(coef[1]), 4), rms=round(rms, 4), n=n)
    return best


def stages(s, tables, wheelbase, v_min=STAGE_V_MIN, max_lag_s=0.5):
    """14 Dec --stages: drive -> servo lag, servo -> curvature (xcorr + dead time / first-order fit), drive ->
    curvature, on continuous moving segments (v > v_min, >= STAGE_MIN_SEG_S)"""
    if 'servo' not in s or 'v' not in s:
        raise SystemExit('the bag needs %s and a speed (%s or %s)' % (TOPICS['servo'], TOPICS['ekf'], TOPICS['vesc']))
    t0 = max(s['servo'][0][0], s['v'][0][0])
    t1 = min(s['servo'][0][-1], s['v'][0][-1])
    grid = np.arange(t0, t1, GRID_S)
    v = lin(*s['v'], grid)
    ok = segments_mask(np.isfinite(v) & (v > v_min), int(round(STAGE_MIN_SEG_S / GRID_S)))
    k_servo = np.tan(servo_to_delta(hold(*s['servo'], grid), tables)) / wheelbase
    yaw = 'shadow_gz' if 'shadow_gz' in s else ('gyro_z' if 'gyro_z' in s else None)
    out = dict(v_min_mps=v_min, moving_s=round(float(ok.sum()) * GRID_S, 1),
               yaw_source=TOPICS['shadow_imu'] if yaw == 'shadow_gz' else (TOPICS['imu'] if yaw else None))
    k_drive = np.tan(hold(*s['drive_steer'], grid)) / wheelbase if 'drive_steer' in s else None
    out['drive->servo'] = (xcorr_delay(k_drive, k_servo, ok & np.isfinite(k_servo), max_lag_s)
                           if k_drive is not None else None)
    if yaw is None:
        out['servo->curvature'] = out['fit'] = out['drive->curvature'] = None
        return out
    wz = lin(*s[yaw], grid)
    with np.errstate(invalid='ignore', divide='ignore'):
        k_meas = np.where(ok, wz / v, np.nan)
    out['servo->curvature'] = xcorr_delay(k_servo, k_meas, ok, max_lag_s)
    out['fit'] = fit_dead_time_lag(k_servo, k_meas, ok)
    out['drive->curvature'] = xcorr_delay(k_drive, k_meas, ok, max_lag_s) if k_drive is not None else None
    return out


def judge_line(st):
    """one line for session.sh judge (14 Dec I3)"""
    ds = st.get('drive->servo')
    f = st.get('fit')
    return 'steering: drive->servo %s, servo->yaw Td %s tau %s' % (
        '%.0f ms' % (1e3 * ds['delay_s']) if ds else '-',
        '%.2f s' % f['td_s'] if f else '-', '%.2f s' % f['tau_s'] if f else '-')


def report_stages(st):
    print('stages (14 Dec): moving v > %.1f m/s in segments >= %.0f s: %.1f s; yaw from %s' % (
        st['v_min_mps'], STAGE_MIN_SEG_S, st['moving_s'], st['yaw_source']))
    for k in ('drive->servo', 'servo->curvature', 'drive->curvature'):
        r = st.get(k)
        print('  %-18s %s' % (k, 'not available' if r is None else 'lag %.3f s  r %.3f  gain %.3f  n %d%s' % (
            r['delay_s'], r['r'], r['gain'], r['n'], '  SIGN FLIPPED' if r['sign'] < 0 else '')))
    f = st.get('fit')
    print('  %-18s %s' % ('servo->curv. fit', 'not available' if f is None else
                          'Td %.2f s  tau %.2f s  K %.3f  c %+.4f  rms %.4f 1/m  n %d' % (
                              f['td_s'], f['tau_s'], f['K'], f['c'], f['rms'], f['n'])))
    print('  ' + judge_line(st))


def report(res, source):
    print('steer delay: %s' % source)
    print('  moving (v > %.2f m/s, %s): %.1f s, mean v %s m/s; lags 0 .. %.1f s' % (
        res['v_min_mps'], res['v_source'], res['moving_s'], res['v_mean_moving'], res['max_lag_s']))
    for k, r in res['results'].items():
        if r is None:
            print('  %-18s not enough moving samples' % k)
            continue
        print('  %-18s delay %.3f s   r %.3f (r at lag 0: %s)   gain meas / cmd %.3f   n %d%s' % (
            k, r['delay_s'], r['r'], r['r_at_0'], r['gain'], r['n'],
            '   SIGN FLIPPED (axis inverted)' if r['sign'] < 0 else ''))


# ---------------------------------------------------------------- self-test

def _synthetic(delay_s, T=120.0, seed=3, v_level=1.0, noise=0.02, gyro_sign=1.0):
    """steering: random steps every 0.3-1.0 s through the table range, car with a pure transport delay + 60 ms lag"""
    rng = np.random.default_rng(seed)
    tables = load_tables(DEFAULT_CONVERTER_YAML)
    L = 0.26
    t = np.arange(0.0, T, 1 / 50.0)                           # servo command 50 Hz
    servo = np.empty_like(t)
    nxt, val = 0.0, 0.685
    for i, tt in enumerate(t):
        if tt >= nxt:
            val = float(rng.uniform(0.42, 0.96))
            nxt = tt + rng.uniform(0.3, 1.0)
        servo[i] = val
    tv = np.arange(0.0, T, 1 / 100.0)
    v = np.where((tv > 10) & (tv < T - 10), v_level, 0.1)     # standing / creeping ends are masked out
    d = servo_to_delta(hold(t, servo, tv - delay_s), tables)
    d = np.nan_to_num(d, nan=0.0)
    lagd = np.zeros_like(d)
    a = 0.01 / (0.06 + 0.01)
    for i in range(1, d.size):
        lagd[i] = lagd[i - 1] + a * (d[i] - lagd[i - 1])
    wz = v * np.tan(lagd) / L + rng.normal(0, noise, tv.size)
    return dict(servo=(t, servo), gyro_z=(tv, gyro_sign * wz), ekf_wz=(tv, wz), v=(tv, v), v_source='synthetic'), \
        tables, L


def _synthetic_stages(td, tau, drive_lead=0.04, T=150.0, seed=5, K=0.9, c=0.02, v_level=1.5, noise=0.005):
    """14 Dec: PP command steps at random times, the servo command follows drive_lead s later (50 Hz), the car's
    curvature = K lowpass(tau)(servo curvature(t - td)) + c simulated at 1 kHz (exact exponential), gyro at 100 Hz
    on /ekf_shadow/in/imu (yaw = curvature x v)"""
    rng = np.random.default_rng(seed)
    tables = load_tables(DEFAULT_CONVERTER_YAML)
    L = 0.26
    fine = np.arange(0.0, T, 0.001)
    steer = np.zeros_like(fine)
    nxt, val = 0.0, 0.0
    for i, tt in enumerate(fine):
        if tt >= nxt:
            val = float(rng.uniform(-0.3, 0.3))
            nxt = tt + rng.uniform(0.3, 1.2)
        steer[i] = val
    td_ = np.arange(0.0, T, 1 / 40.0)                                  # PP 40 Hz
    drive = hold(fine, steer, td_)
    ts = np.arange(0.0, T, 1 / 50.0)                                   # servo command 50 Hz, drive_lead later
    d_at = hold(fine, steer, ts - drive_lead)
    sg = np.linspace(0.30, 0.99, 7001)                                  # delta -> servo: dense inverse of the table
    dg = servo_to_delta(sg, tables)                                    # (falls as the servo rises)
    servo = np.interp(np.nan_to_num(d_at, nan=0.0), dg[::-1], sg[::-1])
    k_cmd = np.tan(servo_to_delta(hold(ts, servo, fine - td), tables)) / L
    k_cmd = np.nan_to_num(k_cmd, nan=0.0)
    a = 1.0 - math.exp(-0.001 / tau) if tau > 0 else 1.0
    k = np.empty_like(k_cmd)
    prev = 0.0
    for i, x in enumerate(k_cmd):
        prev = prev + a * (x - prev)
        k[i] = prev
    curv = K * k + c
    tv = np.arange(0.0, T, 0.01)
    v = np.where((tv > 5) & (tv < T - 5), v_level, 0.2)
    gz = np.interp(tv, fine, curv) * v + rng.normal(0, noise, tv.size)
    return dict(servo=(ts, servo), shadow_gz=(tv, gz), v=(tv, v), v_source='synthetic',
                drive_steer=(td_, drive)), tables, L


def self_test_stages():
    rows = []
    x = np.array([0.0, 1.0, 1.0, 1.0])
    y = lowpass(x, 0.01, 0.01)
    assert y[0] == 0.0 and y[1] == 0.0 and abs(y[2] - (1 - math.exp(-1))) < 1e-12 and np.allclose(lowpass(x, 0.0), x)
    m = segments_mask(np.array([1, 1, 0, 1, 1, 1, 0, 1], dtype=bool), 3)
    assert list(m) == [False, False, False, True, True, True, False, False]
    for td, tau in ((0.08, 0.15), (0.03, 0.20), (0.12, 0.13), (0.0, 0.0)):
        s, tb, L = _synthetic_stages(td, tau)
        st = stages(s, tb, L)
        f = st['fit']
        assert abs(f['td_s'] - td) <= 0.0101 and abs(f['tau_s'] - tau) <= 0.0101, (td, tau, f)
        assert abs(f['K'] - 0.9) < 0.03 and abs(f['c'] - 0.02) < 0.005, f
        ds = st['drive->servo']
        assert abs(ds['delay_s'] - 0.04) <= 0.01, ds
        assert st['yaw_source'] == '/ekf_shadow/in/imu'
        rows.append('stages: Td %.2f / tau %.2f -> fit Td %.2f tau %.2f K %.3f (drive->servo %.0f ms)' % (
            td, tau, f['td_s'], f['tau_s'], f['K'], 1e3 * ds['delay_s']))
    import re
    assert re.fullmatch(r'steering: drive->servo \d+ ms, servo->yaw Td 0\.00 s tau 0\.00 s', judge_line(st)), \
        judge_line(st)
    s, tb, L = _synthetic_stages(0.08, 0.15)
    del s['shadow_gz']
    assert stages(s, tb, L)['fit'] is None and 'Td - tau -' in judge_line(stages(s, tb, L))
    return rows


def self_test():
    tables = load_tables(DEFAULT_CONVERTER_YAML)
    off, left, right = tables
    assert abs(off - 0.685) < 1e-12
    # table inverse: the measured points come back, centre = 0, beyond the clip = the end
    for dl, sv in left + right:
        assert abs(float(servo_to_delta([sv], tables)[0]) - dl) < 1e-9, (dl, sv)
    assert float(servo_to_delta([0.685], tables)[0]) == 0.0
    assert abs(float(servo_to_delta([0.30], tables)[0]) - 0.349) < 1e-9
    assert abs(float(servo_to_delta([0.99], tables)[0]) + 0.315) < 1e-9
    # hold / lin
    g = np.array([0.0, 0.5, 1.0, 1.5])
    h = hold([0.2, 1.0], [1.0, 2.0], g)
    assert np.isnan(h[0]) and list(h[1:]) == [1.0, 2.0, 2.0]
    li = lin([0.0, 1.0, 1.1, 2.0], [0.0, 1.0, 1.0, 2.0], np.array([0.5, 1.05, 1.5]), max_gap=0.5)
    assert np.isnan(li[0]) and li[1] == 1.0 and np.isnan(li[2])
    rows = []
    # synthetic runs: known delays come back (the 60 ms first-order lag adds 0.04-0.06 s), both yaw sources
    for dly in (0.10, 0.25, 0.40):
        s, tb, L = _synthetic(dly)
        res = analyse(s, tb, L)
        for k in ('servo->gyro_z', 'servo->ekf_wz'):
            r = res['results'][k]
            assert r['sign'] == 1 and abs(r['delay_s'] - (dly + 0.06)) < 0.03 and r['r'] > 0.9, (dly, k, r)
            assert abs(r['gain'] - 1.0) < 0.1, r
        rows.append('delay %.2f s + 60 ms lag -> %.3f s (r %.3f)' % (dly, res['results']['servo->gyro_z']['delay_s'],
                                                                   res['results']['servo->gyro_z']['r']))
    # flipped gyro axis: found, reported as a sign flip with the same delay
    s, tb, L = _synthetic(0.25, gyro_sign=-1.0)
    r = analyse(s, tb, L)['results']['servo->gyro_z']
    assert r['sign'] == -1 and abs(r['delay_s'] - 0.31) < 0.03, r
    # all slow -> nothing to correlate
    s, tb, L = _synthetic(0.25, v_level=0.2)
    assert analyse(s, tb, L)['results']['servo->gyro_z'] is None
    # sqlite reader: a small db3 written here, only the asked topics returned, temp zstd copy removed
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Float64
    from sensor_msgs.msg import Imu
    tmp = Path(tempfile.mkdtemp(prefix='steer_delay_test_'))
    try:
        db = tmp / 'bag' / 'bag_0.db3'
        db.parent.mkdir()
        con = sqlite3.connect(str(db))
        con.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, '
                    'offered_qos_profiles TEXT)')
        con.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)')
        con.execute("INSERT INTO topics VALUES (1, '/sensors/servo_position_command', 'std_msgs/msg/Float64', 'cdr', '')")
        con.execute("INSERT INTO topics VALUES (2, '/imu/data_raw', 'sensor_msgs/msg/Imu', 'cdr', '')")
        con.execute("INSERT INTO topics VALUES (3, '/scan', 'sensor_msgs/msg/LaserScan', 'cdr', '')")
        for i in range(5):
            con.execute('INSERT INTO messages(topic_id, timestamp, data) VALUES (1, ?, ?)',
                        (int((1 + 0.1 * i) * 1e9), serialize_message(Float64(data=0.5 + 0.01 * i))))
            m = Imu()
            m.angular_velocity.z = 0.1 * i
            con.execute('INSERT INTO messages(topic_id, timestamp, data) VALUES (2, ?, ?)',
                        (int((1.05 + 0.1 * i) * 1e9), serialize_message(m)))
        con.execute("INSERT INTO messages(topic_id, timestamp, data) VALUES (3, 1, x'00')")   # never decoded
        con.commit()
        con.close()
        assert find_bag(tmp) == db and find_bag(tmp / 'bag') == db and find_bag(db) == db
        data, src = load_bag(tmp)
        assert set(data) == {'/sensors/servo_position_command', '/imu/data_raw'}, set(data)
        assert [round(m.data, 3) for _, m in data['/sensors/servo_position_command']] == [0.5, 0.51, 0.52, 0.53, 0.54]
        assert abs(data['/imu/data_raw'][2][1].angular_velocity.z - 0.2) < 1e-12
        if shutil.which('zstd'):
            subprocess.run(['zstd', '-q', '--rm', str(db), '-o', str(db) + '.zstd'], check=True)
            before = set(Path(tempfile.gettempdir()).glob('steer_delay_*'))
            data, src = load_bag(tmp)
            assert len(data['/imu/data_raw']) == 5 and 'unpacked copy' in src
            assert not (tmp / 'bag' / 'bag_0.db3').exists()                      # the run folder untouched
            assert set(Path(tempfile.gettempdir()).glob('steer_delay_*')) <= before | {tmp}   # temp copy gone
            rows.append('zstd-only bag read from a temp copy, removed, the run folder unchanged')
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    rows += self_test_stages()
    print('\n'.join('  ' + r for r in rows))
    print('PASS: steer_delay: T3 table inverse (measured points, centre, ends); hold / interpolation with dropouts; '
          'synthetic delays 0.10 / 0.25 / 0.40 s (+ 60 ms lag) recovered within 0.03 s from the gyro and the EKF, '
          'gain 1; a flipped gyro axis reported as a sign flip; below v_min nothing correlated; sqlite reader returns '
          'only the asked topics. No ROS node.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', nargs='?', help='run folder, bag folder or bag_0.db3 (.zstd)')
    ap.add_argument('--converter-yaml', default=str(DEFAULT_CONVERTER_YAML))
    ap.add_argument('--v-min', type=float, default=0.3)
    ap.add_argument('--max-lag', type=float, default=1.0)
    ap.add_argument('--json', help='write the result here')
    ap.add_argument('--stages', action='store_true', help='14 Dec: per-stage report (drive -> servo -> curvature)')
    ap.add_argument('--stage-v-min', type=float, default=STAGE_V_MIN)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if not a.run:
        ap.error('give a run folder (or --self-test)')
    import params as vp
    wheelbase = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    data, src = load_bag(a.run)
    res = analyse(series(data), load_tables(a.converter_yaml), wheelbase, a.v_min, a.max_lag)
    res['source'] = src
    report(res, src)
    if a.stages:
        res['stages'] = stages(series(data), load_tables(a.converter_yaml), wheelbase, a.stage_v_min)
        report_stages(res['stages'])
    if a.json:
        Path(a.json).write_text(json.dumps(res, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
