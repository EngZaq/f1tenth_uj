#!/usr/bin/env python3
"""PS4 teleop stand / floor checks from a teleop_ps4 run folder (28 Nov). Offline, reads the bag + runner_events.csv.

For every stop event of the runner (DEADMAN_RELEASED, BRAKE_BUTTON "L1 pressed", STICK_STOP, KILL, CONTROLLER_LOST):
  reference = the event time, except CONTROLLER_LOST: the last input before the loss (PS4_LINK_LOST: the link
              heartbeat's last report; otherwise the last /ps4/joy message), from the event detail or the bag.
              hidraw heartbeat (run_info.json, 28 Nov): ANY CONTROLLER_LOST uses the last hidraw report, because
              joy_node's autorepeat keeps /ps4/joy going after the controller is gone (a later, wrong reference).
  onset     = first /t1b_stop_converter/status with phase STOP_BRAKE after the reference, minus the reference.
              "not moving" when the converter was not in DRIVE at the reference (nothing to brake).
Controller switched off on the stand: PASS onset < 0.3 s; 0.3..0.5 s MARGINAL; >= 0.5 s -> use the USB cable for the
floor runs (SESSION_HANDOFF). For BRAKE_BUTTON on the floor: speed at the press (/sensors/core ERPM / gain), VESC
distance from the press to |ERPM| < 100, the LiDAR front median (+/-3 deg) change over the same time, and the
estimate v * onset + v^2 / (2 * floor_decel_mps2) (no deadman latency: the operator presses L1).
5 Dec: the VESC reads "stopped" ~0.3 s / 5-8 cm before the car is at rest on the floor (sensorless, 2 Dec), so the
L1 stop is also measured from the BRAKE COMMAND (converter STOP_BRAKE) to REST, rest = the LiDAR front median (and,
separately, the RF2O path) changes by < 1 cm over 0.3 s. Brake gate (Moatasem 5 Dec): brake command -> rest
<= 0.50 m (the larger of LiDAR and RF2O); 'at 0.7' = the stop projected to 0.7 m/s as d x (0.7 / v)^2.

6 Dec (--brake-detail; the output above is unchanged): per L1 stop also the commanded brake current (converter
status 'value' during STOP_BRAKE), the real motor current from /sensors/core (peak / mean |current_motor| from the
brake command until the VESC reads stopped), a wheel-lock flag (|ERPM| < 100 while the LiDAR front median or the
RF2O path still moves > 0.05 m/s for > 0.1 s before rest) and the mean deceleration v^2 / (2 d), d = brake -> rest.
Written to teleop_brake.md / .json (in --out DIR, default the run folder; with --out teleop_onset.* go there too).

  python3 teleop_onset.py <run folder> [--brake-detail] [--out DIR]
  python3 teleop_onset.py --self-test
"""
import argparse
import csv
import json
import math
import os
import re
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import params as vp  # noqa: E402

STOP_EVENTS = ('DEADMAN_RELEASED', 'BRAKE_BUTTON', 'STICK_STOP', 'KILL', 'CONTROLLER_LOST')
PASS_S, USB_S = 0.3, 0.5
STOPPED_ERPM = 100.0
BRAKE_GATE_M = 0.50          # Moatasem 5 Dec: at 0.7 m/s the stop (brake command -> rest) must be <= 0.50 m
REST_STILL_M, REST_STILL_S = 0.01, 0.3
REST_HORIZON_S = 6.0   # 6 Dec: was 3.0 s; a 2.5 m/s stop at 0.9 m/s^2 takes 2.8 s (+ onset + 0.3 s still), at 0.5 m/s^2 5 s.
                       # The first still moment is taken, so every stop that came to rest within 3 s is unchanged.


def wall_from(detail, key):
    m = re.search(r'%s=([0-9.]+)' % key, detail or '')
    return float(m.group(1)) if m else None


def reference(ev, joy_times, heartbeat=None):
    """Reference wall time of a stop event (see module doc). heartbeat = run_info.json link source or None."""
    t = float(ev['wall'])
    if ev['event'] != 'CONTROLLER_LOST':
        return t, 'event'
    link = wall_from(ev['detail'], 'last_link_wall')
    if heartbeat == 'hidraw' and link is not None:
        return link, 'last hidraw report'
    if ev['detail'].startswith('PS4_LINK_LOST'):
        if link is not None:
            return link, 'last link report'
    joy = wall_from(ev['detail'], 'last_joy_wall')
    before = [x for x in joy_times if x <= t]
    if before:
        return before[-1], 'last /ps4/joy in the bag'
    if joy is not None:
        return joy, 'last /ps4/joy (runner)'
    return t, 'event (no earlier input known)'


def phase_at(conv, t):
    """conv = [(t, phase)] sorted; phase of the last status at or before t (None before the first)."""
    ph = None
    for tc, p in conv:
        if tc > t:
            break
        ph = p
    return ph


def brake_onset(conv, t_ref):
    if phase_at(conv, t_ref) != 'DRIVE':
        return None
    for tc, p in conv:
        if tc > t_ref and p == 'STOP_BRAKE':
            return tc - t_ref
    return float('inf')


def stop_distance(erpm, gain, t0):
    """erpm = [(t, erpm)] sorted -> (speed m/s at t0, VESC distance m until |ERPM| < STOPPED_ERPM, time of the stop)."""
    seg = [(t, e) for t, e in erpm if t >= t0]
    if len(seg) < 2:
        return None, None, None
    v0, dist = abs(seg[0][1]) / gain, 0.0
    for (ta, ea), (tb, eb) in zip(seg, seg[1:]):
        if abs(ea) < STOPPED_ERPM:
            return v0, dist, ta
        dist += 0.5 * (abs(ea) + abs(eb)) / gain * (tb - ta)
    return v0, dist, None


def rest_after(series, t0, decreasing=False):
    """series = [(t, value)] sorted (LiDAR front median, or RF2O path length) -> (distance travelled from t0 to rest,
    time of rest) or (None, None). Rest = the first time from which the value stays within REST_STILL_M for
    REST_STILL_S, within REST_HORIZON_S of t0. decreasing: the value falls as the car moves (range to a wall ahead)."""
    seg = [(t, v) for t, v in series if t0 - 0.1 <= t <= t0 + REST_HORIZON_S + REST_STILL_S]
    before = [v for t, v in series if t <= t0]
    if len(seg) < 3 or not before:
        return None, None
    v0 = before[-1]
    for i, (ti, vi) in enumerate(seg):
        if ti < t0:
            continue
        win = [v for t, v in seg[i:] if t <= ti + REST_STILL_S]
        if seg[-1][0] < ti + REST_STILL_S:
            return None, None
        if max(win) - min(win) < REST_STILL_M:
            return ((v0 - vi) if decreasing else (vi - v0)), ti
    return None, None


def brake_gate(d):
    if d is None:
        return 'NO MEASUREMENT'
    return 'PASS (<= %.2f m)' % BRAKE_GATE_M if d <= BRAKE_GATE_M else 'FAIL (> %.2f m)' % BRAKE_GATE_M


def nearest_scan(scans, t, before=False):
    """scans = [(t, front median m)] -> the first scan at or after t, or (before=True) the last one at or before t."""
    if before:
        prior = [r for ts, r in scans if ts <= t]
        return prior[-1] if prior else None
    for ts, r in scans:
        if ts >= t:
            return r
    return None


def verdict(onset):
    if onset is None:
        return 'not moving'
    if not math.isfinite(onset):
        return 'NO BRAKE SEEN'
    if onset < PASS_S:
        return 'PASS (< %.1f s)' % PASS_S
    if onset < USB_S:
        return 'MARGINAL (%.1f..%.1f s)' % (PASS_S, USB_S)
    return 'FAIL (>= %.1f s): use the USB cable for floor runs' % USB_S


def analyse(events, joy_times, conv, erpm, scans, gain, decel, heartbeat=None, rf2o=None):
    rows = []
    for ev in events:
        if ev['event'] not in STOP_EVENTS:
            continue
        if ev['event'] == 'BRAKE_BUTTON' and not ev['detail'].startswith('L1 pressed'):
            continue
        t_ref, src = reference(ev, joy_times, heartbeat)
        onset = brake_onset(conv, t_ref)
        row = dict(event=ev['event'], wall=float(ev['wall']), detail=ev['detail'], reference=src,
                   reference_wall=t_ref, onset_s=onset, verdict=verdict(onset))
        if ev['event'] == 'BRAKE_BUTTON' and onset is not None:
            v0, dist, t_stop = stop_distance(erpm, gain, t_ref)
            r0, r1 = nearest_scan(scans, t_ref, before=True), (nearest_scan(scans, t_stop) if t_stop else None)
            row.update(speed_mps=v0, vesc_distance_m=dist,
                       lidar_distance_m=(r0 - r1) if (r0 is not None and r1 is not None) else None,
                       estimate_m=(v0 * (onset if math.isfinite(onset) else 0.0) + v0 * v0 / (2 * decel))
                       if v0 is not None else None)
            if math.isfinite(onset):                       # 5 Dec: brake command -> rest
                tb = t_ref + onset
                dl, tl = rest_after(scans, tb, decreasing=True)
                dr, tr = rest_after(rf2o or [], tb)
                worst = max([d for d in (dl, dr) if d is not None], default=None)
                rest_t = max([x for x in (tl, tr) if x is not None], default=None)
                row.update(lidar_rest_m=dl, rf2o_rest_m=dr, rest_s=(rest_t - tb) if rest_t else None,
                           brake_stop_m=worst, gate=brake_gate(worst),
                           at_0p7_m=worst * (0.7 / v0) ** 2 if (worst is not None and v0) else None)
        rows.append(row)
    return rows


LOCK_SPEED_MPS, LOCK_MIN_S = 0.05, 0.1
SENSORLESS_ERPM = 2000.0     # = ekf_shadow_inputs.SENSORLESS_ERPM: below this the sensorless VESC speed reads ~0
                             # while the car still rolls (5 Dec: ~0.3 s / 5-8 cm before rest) -> not a lock
LOCK_MARGIN_MPS = 0.10       # the LiDAR / RF2O speed (0.1 s window) lags the real one by ~0.05 m/s while braking


def _speed_series(series, decreasing=False, win=0.1):
    """[(t, value)] -> [(t, speed m/s)] over a window of win s (LiDAR range falls as the car moves)"""
    out, j = [], 0
    for i, (t, v) in enumerate(series):
        while series[j][0] < t - win:
            j += 1
        if t - series[j][0] >= 0.5 * win:
            d = (series[j][1] - v) if decreasing else (v - series[j][1])
            out.append((t, d / (t - series[j][0])))
    return out


def wheel_lock(erpm, scans, rf2o, t0, t1, fast_mps=0.0):
    """longest time in [t0, t1] with |ERPM| < STOPPED_ERPM while the LiDAR or RF2O speed > LOCK_SPEED_MPS -> (s,
    the highest car speed in that stretch m/s)"""
    sp = [x for x in _speed_series(scans, True) + _speed_series(rf2o or []) if t0 <= x[0] <= t1]
    sp.sort()
    longest, start, vmax, best_v = 0.0, None, 0.0, 0.0
    for t, v in sp:
        e = [abs(x) for tt, x in erpm if abs(tt - t) <= 0.02]
        locked = bool(e) and max(e) < STOPPED_ERPM and v > LOCK_SPEED_MPS
        if locked:
            if start is None:
                start, vmax = t, 0.0
            vmax = max(vmax, v)
            if t - start >= longest:
                longest, best_v = t - start, vmax
        else:
            start = None
    return longest, best_v


def brake_detail(rows, conv_values, current, erpm, scans, rf2o, gain=8414.0):
    """rows from analyse(); conv_values = [(t, phase, value A)], current = [(t, current_motor A)] -> rows of the
    L1 stops with the commanded and real brake current, wheel lock and deceleration. zero_erpm_moving_s = the brief's
    measure (|ERPM| ~0 while LiDAR / RF2O > 0.05 m/s); wheel_lock = that > 0.1 s while the car was faster than
    the sensorless floor SENSORLESS_ERPM / gain + LOCK_MARGIN_MPS (~0.34 m/s), where a ~0 reading cannot be the sensorless dropout"""
    out = []
    for r in rows:
        if r['event'] != 'BRAKE_BUTTON' or r.get('onset_s') is None or not math.isfinite(r['onset_s']):
            continue
        tb = r['reference_wall'] + r['onset_s']
        t_rest = tb + (r.get('rest_s') or 1.5)
        cmd = [v for t, ph, v in conv_values if tb <= t <= t_rest and ph == 'STOP_BRAKE' and v is not None]
        _, _, t_vstop = stop_distance(erpm, 1.0, tb)
        t_end = t_vstop if t_vstop is not None else t_rest
        cur = [abs(c) for t, c in current if tb <= t <= t_end]
        lock_s, lock_v = wheel_lock(erpm, scans, rf2o, tb, t_rest)
        d, v0 = r.get('brake_stop_m'), r.get('speed_mps')
        v_sensorless = SENSORLESS_ERPM / gain + LOCK_MARGIN_MPS
        out.append(dict(wall=r['wall'], speed_mps=v0, brake_stop_m=d, cmd_brake_A=max(cmd) if cmd else None,
                        motor_peak_A=max(cur) if cur else None, motor_mean_A=sum(cur) / len(cur) if cur else None,
                        current_samples=len(cur), braking_s=(t_end - tb), zero_erpm_moving_s=lock_s,
                        zero_erpm_max_car_mps=lock_v, wheel_lock_s=lock_s,
                        wheel_lock=lock_s > LOCK_MIN_S and lock_v > v_sensorless, decel_mps2=(v0 * v0 / (2 * d)) if (v0 and d) else None))
    return out


def brake_report(rows):
    out = ['| speed m/s | brake -> rest m | commanded A | motor peak A | motor mean A | braking s (VESC) | '
           'ERPM 0 while moving s (max car m/s) | wheel lock | decel m/s^2 |', '|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        out.append('| %s | %s | %s | %s | %s | %s | %s (%s) | %s | %s |' % (
            fmt(r['speed_mps'], 2), fmt(r['brake_stop_m']), fmt(r['cmd_brake_A'], 1), fmt(r['motor_peak_A'], 1),
            fmt(r['motor_mean_A'], 1), fmt(r['braking_s'], 2), fmt(r['zero_erpm_moving_s'], 2),
            fmt(r['zero_erpm_max_car_mps'], 2),
            ('YES (%.2f s)' % r['wheel_lock_s']) if r['wheel_lock'] else 'no', fmt(r['decel_mps2'], 2)))
    return '\n'.join(out)


def fmt(x, nd=3):
    return '-' if x is None else ('inf' if not math.isfinite(x) else '%.*f' % (nd, x))


def report(rows):
    out = ['| event | reference | brake onset s | verdict | speed m/s | VESC stop m | LiDAR stop m | estimate m | '
           'brake -> rest LiDAR / RF2O m | rest s | at 0.7 m/s m | gate |',
           '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        out.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s / %s | %s | %s | %s |' % (
            r['event'], r['reference'], fmt(r['onset_s']), r['verdict'], fmt(r.get('speed_mps'), 2),
            fmt(r.get('vesc_distance_m')), fmt(r.get('lidar_distance_m')), fmt(r.get('estimate_m')),
            fmt(r.get('lidar_rest_m')), fmt(r.get('rf2o_rest_m')), fmt(r.get('rest_s'), 2), fmt(r.get('at_0p7_m')),
            r.get('gate', '-')))
    return '\n'.join(out)


def load_run(folder, extras=None):
    """extras: a dict to fill with conv_values [(t, phase, value)] and current [(t, current_motor)] (--brake-detail)"""
    import analyze
    from run_test import front_range
    folder = Path(folder)
    with open(folder / 'runner_events.csv') as fp:
        events = list(csv.DictReader(fp))
    data = analyze.read_bag(folder / 'bag')
    joy = [t for t, _ in data.get('/ps4/joy', [])]
    conv = []
    for t, m in data.get('/t1b_stop_converter/status', []):
        try:
            conv.append((t, json.loads(m.data).get('phase')))
        except ValueError:
            continue
    erpm = [(t, float(m.state.speed)) for t, m in data.get('/sensors/core', [])]
    scans = [(t, front_range(m, 3.0)) for t, m in data.get('/scan', [])]
    scans = [(t, r) for t, r in scans if math.isfinite(r)]
    rf2o, path, last = [], 0.0, None                 # RF2O path length along the run
    for t, m in data.get('/odom_rf2o', []):
        xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        if last is not None:
            path += math.hypot(xy[0] - last[0], xy[1] - last[1])
        last = xy
        rf2o.append((t, path))
    if extras is not None:
        cv = []
        for t, m in data.get('/t1b_stop_converter/status', []):
            try:
                d = json.loads(m.data)
            except ValueError:
                continue
            cv.append((t, d.get('phase'), d.get('value')))
        extras['conv_values'] = cv
        extras['current'] = [(t, float(m.state.current_motor)) for t, m in data.get('/sensors/core', [])]
    return events, joy, conv, erpm, scans, run_heartbeat(folder), rf2o


def run_heartbeat(folder):
    """Link heartbeat source of the run (run_info.json teleop_ps4.heartbeat.source, else ps4.link.heartbeat;
    None for runs before 28 Nov)."""
    try:
        info = json.loads((Path(folder) / 'run_info.json').read_text())
    except (OSError, ValueError):
        return None
    hb = ((info.get('teleop_ps4') or {}).get('heartbeat') or {}).get('source')
    return hb or (((info.get('ps4') or {}).get('link') or {}).get('heartbeat'))


def self_test():
    gain, decel = 8414.0, 0.9
    conv = ([(10.0 + 0.02 * k, 'DRIVE') for k in range(50)]                          # 10.00 .. 10.98 driving
            + [(11.0 + 0.02 * k, 'STOP_BRAKE') for k in range(100)]                  # brake from 11.00
            + [(13.0 + 0.02 * k, 'RELEASED') for k in range(50)])
    erpm = [(10.0 + 0.01 * k, 2524.0) for k in range(100)] + [
        (11.0 + 0.01 * k, max(0.0, 2524.0 - 2524.0 / 0.33 * 0.01 * k)) for k in range(100)]
    scans = [(10.9, 2.00), (11.5, 1.85)]
    joy = [10.0 + 0.02 * k for k in range(40)]                                       # last /ps4/joy 10.78
    ev = [dict(wall='10.5', event='ARMED', detail=''),
          dict(wall='11.03', event='CONTROLLER_LOST', detail='PS4_STALE(0.21 s) last_joy_wall=10.78 '
                                                             'last_link_wall=None'),
          dict(wall='10.99', event='BRAKE_BUTTON', detail='L1 pressed: brake 5 A'),
          dict(wall='11.20', event='BRAKE_BUTTON', detail='L1 released: centre'),
          dict(wall='14.0', event='KILL', detail='key PS4_KILL')]
    rows = analyse(ev, joy, conv, erpm, scans, gain, decel)
    assert [r['event'] for r in rows] == ['CONTROLLER_LOST', 'BRAKE_BUTTON', 'KILL'], rows
    lost, l1, kill = rows
    assert lost['reference'] == 'last /ps4/joy in the bag' and abs(lost['onset_s'] - 0.22) < 1e-6, lost
    assert lost['verdict'].startswith('PASS')
    assert abs(l1['onset_s'] - 0.01) < 1e-6 and abs(l1['speed_mps'] - 0.3) < 1e-3, l1
    assert 0.03 < l1['vesc_distance_m'] < 0.06 and abs(l1['lidar_distance_m'] - 0.15) < 1e-9, l1
    assert kill['onset_s'] is None and kill['verdict'] == 'not moving'
    link_ev = dict(wall='11.03', event='CONTROLLER_LOST', detail='PS4_LINK_LOST(no report for 0.20 s) '
                                                                 'last_joy_wall=11.02 last_link_wall=10.50')
    assert reference(link_ev, joy) == (10.50, 'last link report')
    # hidraw source (28 Nov): any CONTROLLER_LOST -> last hidraw report, even PS4_STALE with joy autorepeat later
    stale_hr = dict(wall='11.03', event='CONTROLLER_LOST', detail='PS4_STALE(0.21 s) last_joy_wall=10.78 '
                                                                  'last_link_wall=10.61')
    assert reference(link_ev, joy, 'hidraw') == (10.50, 'last hidraw report')
    assert reference(stale_hr, joy, 'hidraw') == (10.61, 'last hidraw report')
    assert reference(stale_hr, joy, 'motion_sensors')[1] == 'last /ps4/joy in the bag'   # unchanged otherwise
    assert reference(stale_hr, joy)[1] == 'last /ps4/joy in the bag'                     # old runs unchanged
    lost_hr = analyse([dict(link_ev, detail='PS4_LINK_LOST(no report for 0.10 s) last_joy_wall=11.02 '
                                            'last_link_wall=10.93')], joy, conv, erpm, scans, gain, decel, 'hidraw')[0]
    assert lost_hr['reference'] == 'last hidraw report' and abs(lost_hr['onset_s'] - 0.07) < 1e-6, lost_hr
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        assert run_heartbeat(td) is None
        (Path(td) / 'run_info.json').write_text(json.dumps(dict(teleop_ps4=dict(heartbeat=dict(source='hidraw')))))
        assert run_heartbeat(td) == 'hidraw'
        (Path(td) / 'run_info.json').write_text(json.dumps(dict(ps4=dict(link=dict(heartbeat='motion_sensors')))))
        assert run_heartbeat(td) == 'motion_sensors'
    assert verdict(0.29).startswith('PASS') and verdict(0.35).startswith('MARGINAL')
    assert 'USB' in verdict(0.5) and verdict(float('inf')) == 'NO BRAKE SEEN'
    assert brake_onset([(1.0, 'DRIVE'), (2.0, 'DRIVE')], 1.5) == float('inf')
    assert '| CONTROLLER_LOST |' in report(rows)
    # 5 Dec: brake command -> rest. 0.7 m/s, brake at 11.00 (L1 at 10.95), decel 0.9 m/s^2 -> 0.272 m in 0.78 s;
    # LiDAR front median every 33 ms (+/-2 mm noise), RF2O path at 20 Hz; the VESC 'stops' at +0.3 s (sensorless)
    import random
    rnd = random.Random(3)
    v, a, tb = 0.7, 0.9, 11.0

    def x_at(t):                                     # distance driven since 10.0
        if t <= tb:
            return v * (t - 10.0)
        tt = min(t - tb, v / a)
        return v * (tb - 10.0) + v * tt - 0.5 * a * tt * tt
    conv7 = [(10.0 + 0.02 * k, 'DRIVE') for k in range(50)] + [(11.0 + 0.02 * k, 'STOP_BRAKE') for k in range(100)]
    erpm7 = [(10.0 + 0.01 * k, v * gain) for k in range(100)] + [
        (11.0 + 0.01 * k, max(0.0, v * gain * (1 - 0.01 * k / 0.3))) for k in range(300)]
    scans7 = [(10.0 + k / 30.0, 3.0 - x_at(10.0 + k / 30.0) + rnd.uniform(-0.002, 0.002)) for k in range(150)]
    rf7 = [(10.0 + k / 20.0, x_at(10.0 + k / 20.0) * 0.98) for k in range(100)]
    l7 = analyse([dict(wall='10.95', event='BRAKE_BUTTON', detail='L1 pressed: brake 5 A')], joy, conv7, erpm7,
                 scans7, gain, decel, None, rf7)[0]
    want = v * v / (2 * a)
    assert abs(l7['lidar_rest_m'] - want) < 0.02 and abs(l7['rf2o_rest_m'] - 0.98 * want) < 0.02, l7
    assert l7['lidar_distance_m'] < want - 0.05, l7                  # the VESC-timed LiDAR value under-counts
    assert l7['gate'].startswith('PASS') and 0.6 < l7['rest_s'] < 1.0 and abs(l7['at_0p7_m'] - l7['brake_stop_m']) < 0.02
    slow = analyse([dict(wall='10.95', event='BRAKE_BUTTON', detail='L1 pressed: brake 5 A')], joy, conv7, erpm7,
                   scans7, gain, decel, None,
                   [(t, d * 2.0) for t, d in rf7])[0]       # RF2O says twice as far: the larger one decides
    assert abs(slow['brake_stop_m'] - slow['rf2o_rest_m']) < 1e-9 and slow['rf2o_rest_m'] > 0.5
    assert slow['gate'].startswith('FAIL')
    # 6 Dec: 2.5 m/s at 0.9 m/s^2 -> 3.47 m in 2.78 s (beyond the old 3.0 s rest horizon once the 0.3 s still
    # window is added); wall 8 m ahead; LiDAR and RF2O must both find the rest, brake_detail its whole window
    for v25, a25 in ((2.5, 0.9), (2.0, 1.2), (2.5, 0.55)):
        def x25(t, v=v25, a=a25):
            if t <= 11.0:
                return v * (t - 10.0)
            tt = min(t - 11.0, v / a)
            return v * 1.0 + v * tt - 0.5 * a * tt * tt
        n = int((1.0 + v25 / a25 + 1.5) * 100)
        conv25 = [(10.0 + 0.02 * k, 'DRIVE') for k in range(50)] + [(11.0 + 0.02 * k, 'STOP_BRAKE') for k in range(n // 2)]
        erpm25 = [(10.0 + 0.01 * k, v25 * gain) for k in range(100)] + [
            (11.0 + 0.01 * k, max(0.0, (v25 - a25 * 0.01 * k) * gain)) for k in range(n)]
        scans25 = [(10.0 + k / 30.0, 8.0 - x25(10.0 + k / 30.0) + rnd.uniform(-0.002, 0.002)) for k in range(n * 3 // 10)]
        rf25 = [(10.0 + k / 20.0, x25(10.0 + k / 20.0)) for k in range(n // 5)]
        l25 = analyse([dict(wall='10.95', event='BRAKE_BUTTON', detail='L1 pressed: brake 5 A')], joy, conv25, erpm25,
                      scans25, gain, decel, None, rf25)[0]
        want25, ts25 = v25 * v25 / (2 * a25), v25 / a25
        assert abs(l25['lidar_rest_m'] - want25) < 0.03 and abs(l25['rf2o_rest_m'] - want25) < 0.03, (v25, a25, l25)
        assert abs(l25['rest_s'] - ts25) < 0.2 and abs(l25['speed_mps'] - v25) < 0.01, (v25, a25, l25)
        b25 = brake_detail([l25], [(t, p, 5.0) for t, p in conv25], [(t, -4.0) for t, _ in erpm25 if t >= 11.0],
                           erpm25, scans25, rf25)[0]
        assert abs(b25['decel_mps2'] - a25) < 0.03 and not b25['wheel_lock'] and b25['cmd_brake_A'] == 5.0, (v25, b25)
    assert brake_gate(None) == 'NO MEASUREMENT' and brake_gate(0.5).startswith('PASS')
    assert rest_after([(10.0, 1.0), (10.1, 0.9)], 10.0) == (None, None)            # never still within the data
    assert 'gate' in report([l7])
    # 6 Dec --brake-detail: commanded 5 A; motor current 9 A peak; no lock (VESC follows); deceleration v^2 / 2d
    cv7 = [(t, ph, 5.0 if ph == 'STOP_BRAKE' else 0.0) for t, ph in conv7]
    erpm_real = [(10.0 + 0.01 * k, (v - a * max(0.0, 0.01 * k - 1.0)) * gain) for k in range(400)]
    erpm_real = [(t, e if e >= SENSORLESS_ERPM else 0.0) for t, e in erpm_real]      # sensorless: 0 below ~0.24 m/s
    cur7 = [(t, -9.0 if 11.0 <= t < 11.7 else 0.0) for t, _ in erpm_real]
    b = brake_detail([l7], cv7, cur7, erpm_real, scans7, rf7, gain)[0]
    assert b['cmd_brake_A'] == 5.0 and b['motor_peak_A'] == 9.0 and abs(b['motor_mean_A'] - 9.0) < 1e-9, b
    assert not b['wheel_lock'] and abs(b['decel_mps2'] - v * v / (2 * l7['brake_stop_m'])) < 1e-9, b
    assert b['zero_erpm_moving_s'] > 0.1 and b['zero_erpm_max_car_mps'] < 0.3, b   # the sensorless dropout only
    # wheel lock: the VESC reads 0 from 11.05 s (car still at ~0.65 m/s) while the LiDAR range keeps falling
    erpm_lock = [(t, e if t < 11.05 else 0.0) for t, e in erpm_real]
    bl = brake_detail([l7], cv7, cur7, erpm_lock, scans7, rf7, gain)[0]
    assert bl['wheel_lock'] and bl['wheel_lock_s'] > 0.3, bl
    assert 'YES' in brake_report([bl]) and '| no |' in brake_report([b])
    print('PASS: teleop_onset: reference per event (last /ps4/joy, last link report, event time), brake onset from')
    print('      the converter STOP_BRAKE, verdict < 0.3 / 0.3-0.5 / >= 0.5 s (USB), L1 stop distance (VESC, LiDAR,')
    print('      estimate), not-moving events, released-L1 rows skipped; hidraw heartbeat run: CONTROLLER_LOST from')
    print('      the last hidraw report (also PS4_STALE), source read from run_info.json. No ROS, no bag.')
    print('PASS: L1 stop from the brake command to rest (LiDAR front median / RF2O path still < 1 cm over 0.3 s):')
    print('      0.7 m/s at 0.9 m/s^2 -> 0.27 m (VESC-timed value under-counts), larger source decides, gate <= 0.50 m,')
    print('      projection to 0.7 m/s.')
    print('PASS: --brake-detail: commanded vs motor current (peak / mean until the VESC stops), ERPM 0 while LiDAR /')
    print('      RF2O move > 0.05 m/s for > 0.1 s = wheel lock only above the sensorless floor + 0.1 (~0.34 m/s), v^2/2d.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', nargs='?')
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--brake-detail', action='store_true', help='6 Dec: commanded vs real brake current, wheel lock, '
                                                                'deceleration (teleop_brake.md / .json)')
    ap.add_argument('--out', help='write the outputs here instead of the run folder')
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.folder:
        ap.error('run folder or --self-test')
    p, ps4 = vp.load(), vp.load_ps4()
    extras = {} if args.brake_detail else None
    events, joy, conv, erpm, scans, heartbeat, rf2o = load_run(args.folder, extras)
    rows = analyse(events, joy, conv, erpm, scans, float(vp.get(p, 'drivetrain.speed_to_erpm_gain')),
                   float(ps4['floor_decel_mps2']), heartbeat, rf2o)
    print('heartbeat source: %s' % heartbeat)
    text = report(rows)
    print(text)
    out = Path(args.out) if args.out else Path(args.folder)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'teleop_onset.md').write_text(text + '\n')
    (out / 'teleop_onset.json').write_text(json.dumps(rows, indent=2, default=str))
    print('written: %s' % (out / 'teleop_onset.md'))
    if args.brake_detail:
        gain = float(vp.get(p, 'drivetrain.speed_to_erpm_gain'))
        b = brake_detail(rows, extras['conv_values'], extras['current'], erpm, scans, rf2o, gain)
        bt = brake_report(b)
        print(bt)
        (out / 'teleop_brake.md').write_text(bt + '\n')
        (out / 'teleop_brake.json').write_text(json.dumps(b, indent=2, default=str))
        print('written: %s' % (out / 'teleop_brake.md'))


if __name__ == '__main__':
    main()
