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

11 Dec (10 Dec analysis: RF2O reads ~17 % long, the LiDAR front median jumped on 3 of 11 stops, while the wheels and
the time to rest agreed at 0.61-0.65 m): every stop that was moving (L1, and DEADMAN_RELEASED / STICK_STOP / KILL /
CONTROLLER_LOST with the converter in DRIVE) also gets, from the brake command:
  time_to_rest_m = speed x rest_s / 2 (constant deceleration; rest_s as before = the later of LiDAR / RF2O rest)
  vesc_brake_m   = VESC distance from the brake command to |ERPM| < 100 (vesc_distance_m stays from the press)
  ekf_rest_m     = /ekf/odom path from the brake command to rest (only when the bag has /ekf/odom)
  gate_stop_m    = the larger of vesc_brake_m and time_to_rest_m when they agree within --agree-frac (0.15 of the
                   larger), gate_source "wheels+ttr"; otherwise the largest of every measure, gate_source
                   "max (disagree)", disagree true. auto_supervisor.auto_brake_gate uses it (old runs: brake_stop_m).
The 'gate' column (brake_stop_m) and the new 'AUTO gate' column (gate_stop_m) judge against the gate of the stop's
own speed, auto_supervisor.brake_gate_limit_m(speed) (0.50 m up to 0.70 m/s, as before; above: guard travel - 0.15).
--tape CSV (columns wall, tape_m: the filmed stop distance): each tape row is matched to the nearest moving stop
(event wall time, within --tape-window s) and every measure's error against the tape is printed (teleop_tape.md /
.json). wall = epoch seconds or HH:MM:SS[.f] local time on the run's date.
13 Dec: every row of teleop_onset.json carries brake_a = the brake current the converter commanded for THAT stop (the
largest /t1b_stop_converter/status 'value' with phase STOP_BRAKE from the brake command to rest + 0.5 s; rows with no
STOP_BRAKE in that window: the run's most common STOP_BRAKE value, brake_a_source 'run'; none at all: null).
auto_supervisor.auto_brake_gate counts a stop only for the AUTO brake current it was made at (never mixed). The
runner's run_info.json does not record the converter's brake_table, so the bag is the source.

  python3 teleop_onset.py <run folder> [--brake-detail] [--out DIR] [--agree-frac 0.15] [--tape CSV]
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
                             # 11 Dec: kept for speed None only; the table uses auto_supervisor.brake_gate_limit_m(v)
AGREE_FRAC = 0.15            # 11 Dec: wheels and time to rest agree when |a - b| <= AGREE_FRAC x max(a, b)
TAPE_WINDOW_S = 5.0          # --tape: a tape row matches the nearest stop within this many seconds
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


def gate_limit_m(speed):
    """11 Dec: the AUTO gate of the stop's own speed (auto_supervisor.brake_gate_limit_m; 0.50 m without a speed)"""
    if not speed:
        return BRAKE_GATE_M
    from auto_supervisor import brake_gate_limit_m
    return brake_gate_limit_m(speed)


def brake_gate(d, speed=None):
    if d is None:
        return 'NO MEASUREMENT'
    lim = gate_limit_m(speed)
    return 'PASS (<= %.2f m)' % lim if d <= lim else 'FAIL (> %.2f m)' % lim


def gate_measure(vesc_m, ttr_m, others, agree_frac=AGREE_FRAC):
    """11 Dec: -> (gate_stop_m, gate_source, disagree, detail). Wheels and time to rest agree within agree_frac of
    the larger -> the larger of the two; else (or one missing) the largest of every available measure, flagged.
    others = the remaining measures {name: m or None} (LiDAR, RF2O, EKF)."""
    if vesc_m is not None and ttr_m is not None:
        big = max(vesc_m, ttr_m)
        rel = abs(vesc_m - ttr_m) / big if big > 0 else 0.0
        if rel <= agree_frac + 1e-12:
            return big, 'wheels+ttr', False, 'wheels %.3f / ttr %.3f m agree (%.0f %%)' % (vesc_m, ttr_m, 100 * rel)
        detail = 'wheels %.3f / ttr %.3f m differ %.0f %% > %.0f %%' % (vesc_m, ttr_m, 100 * rel, 100 * agree_frac)
    else:
        detail = 'wheels %s / ttr %s: one missing' % (fmt(vesc_m), fmt(ttr_m))
    vals = dict(others, wheels=vesc_m, ttr=ttr_m)
    vals = {k: v for k, v in vals.items() if v is not None}
    if not vals:
        return None, 'none', True, detail
    k = max(vals, key=vals.get)
    return vals[k], 'max (disagree)', True, detail + '; max = %s %.3f m' % (k, vals[k])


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


def analyse(events, joy_times, conv, erpm, scans, gain, decel, heartbeat=None, rf2o=None, ekf=None,
            agree_frac=AGREE_FRAC):
    """ekf = [(t, /ekf/odom path length)] or None (no topic in the bag: ekf_rest_m None)"""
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
        l1 = ev['event'] == 'BRAKE_BUTTON'
        if l1 and onset is not None:
            v0, dist, t_stop = stop_distance(erpm, gain, t_ref)
            r0, r1 = nearest_scan(scans, t_ref, before=True), (nearest_scan(scans, t_stop) if t_stop else None)
            row.update(speed_mps=v0, vesc_distance_m=dist,
                       lidar_distance_m=(r0 - r1) if (r0 is not None and r1 is not None) else None,
                       estimate_m=(v0 * (onset if math.isfinite(onset) else 0.0) + v0 * v0 / (2 * decel))
                       if v0 is not None else None)
        if onset is not None and math.isfinite(onset):     # 5 Dec: brake command -> rest (11 Dec: every stop)
            tb = t_ref + onset
            dl, tl = rest_after(scans, tb, decreasing=True)
            dr, tr = rest_after(rf2o or [], tb)
            worst = max([d for d in (dl, dr) if d is not None], default=None)
            rest_t = max([x for x in (tl, tr) if x is not None], default=None)
            rest_s = (rest_t - tb) if rest_t else None
            if l1:
                v0 = row['speed_mps']
                row.update(lidar_rest_m=dl, rf2o_rest_m=dr, rest_s=rest_s,
                           brake_stop_m=worst, gate=brake_gate(worst, v0),
                           at_0p7_m=worst * (0.7 / v0) ** 2 if (worst is not None and v0) else None)
            else:                                          # 11 Dec: a moving DEADMAN_RELEASED / STICK_STOP / ...
                v0 = stop_distance(erpm, gain, t_ref)[0]
                row.update(speed_mps=v0, lidar_rest_m=dl, rf2o_rest_m=dr, rest_s=rest_s)
            _, vb, tvb = stop_distance(erpm, gain, tb)     # 11 Dec: wheels from the brake command
            de = rest_after(ekf, tb)[0] if ekf else None
            ttr = v0 * rest_s / 2.0 if (v0 is not None and rest_s is not None) else None
            g, gsrc, dis, gdet = gate_measure(vb if tvb is not None else None, ttr,
                                              dict(lidar=dl, rf2o=dr, ekf=de), agree_frac)
            row.update(time_to_rest_m=ttr, vesc_brake_m=vb if tvb is not None else None, ekf_rest_m=de,
                       gate_stop_m=g, gate_source=gsrc, disagree=dis, gate_detail=gdet, agree_frac=agree_frac,
                       gate_limit_m=gate_limit_m(v0), auto_gate=brake_gate(g, v0))
        rows.append(row)
    return rows


def parse_tape_wall(text, day_of):
    """tape 'wall' -> epoch s: a float, or HH:MM:SS[.f] local time on the date of epoch day_of"""
    text = text.strip()
    try:
        return float(text)
    except ValueError:
        pass
    import datetime as dt
    h, m, sec = text.split(':')
    d = dt.datetime.fromtimestamp(day_of).replace(hour=int(h), minute=int(m), second=0, microsecond=0)
    return d.timestamp() + float(sec)


TAPE_MEASURES = (('wheels', 'vesc_brake_m'), ('time to rest', 'time_to_rest_m'), ('RF2O', 'rf2o_rest_m'),
                 ('LiDAR', 'lidar_rest_m'), ('EKF', 'ekf_rest_m'), ('gate_stop_m', 'gate_stop_m'))


def tape_compare(rows, tape, window=TAPE_WINDOW_S):
    """tape = [(wall, tape_m)] -> (matches, summary). Each tape row -> the moving stop (time_to_rest_m or
    vesc_brake_m known) whose event wall time is nearest, within window s; error = measure - tape per measure.
    summary = {measure: dict(n, mean_m, rms_m, mean_pct, max_abs_m)}."""
    moving = [r for r in rows if r.get('gate_source') is not None]
    matches = []
    for wall, tape_m in tape:
        best = min(moving, key=lambda r: abs(r['wall'] - wall), default=None)
        if best is None or abs(best['wall'] - wall) > window:
            matches.append(dict(tape_wall=wall, tape_m=tape_m, event=None, dt_s=None, errors={}))
            continue
        err = {name: (best[k] - tape_m) if best.get(k) is not None else None for name, k in TAPE_MEASURES}
        matches.append(dict(tape_wall=wall, tape_m=tape_m, event=best['event'], event_wall=best['wall'],
                            dt_s=best['wall'] - wall, speed_mps=best.get('speed_mps'),
                            values={name: best.get(k) for name, k in TAPE_MEASURES}, errors=err))
    summary = {}
    for name, _ in TAPE_MEASURES:
        e = [(m['errors'][name], m['tape_m']) for m in matches if m['errors'].get(name) is not None]
        if e:
            summary[name] = dict(n=len(e), mean_m=sum(x for x, _ in e) / len(e),
                                 rms_m=math.sqrt(sum(x * x for x, _ in e) / len(e)),
                                 mean_pct=100.0 * sum(x / t for x, t in e if t) / len(e),
                                 max_abs_m=max(abs(x) for x, _ in e))
    return matches, summary


def tape_report(matches, summary):
    names = [n for n, _ in TAPE_MEASURES]
    out = ['| tape wall | event (dt s) | speed m/s | tape m | ' + ' | '.join('%s m (err)' % n for n in names) + ' |',
           '|' + '---|' * (4 + len(names))]
    for m in matches:
        if m['event'] is None:
            out.append('| %.2f | NO STOP within the window | - | %.3f |' % (m['tape_wall'], m['tape_m'])
                       + ' - |' * len(names))
            continue
        cells = ['%s (%s)' % (fmt(m['values'][n]), ('%+.3f' % m['errors'][n]) if m['errors'][n] is not None else '-')
                 for n in names]
        out.append('| %.2f | %s (%+.2f) | %s | %.3f | %s |' % (m['tape_wall'], m['event'], m['dt_s'],
                                                              fmt(m.get('speed_mps'), 2), m['tape_m'],
                                                              ' | '.join(cells)))
    out += ['', '| measure | stops | mean error m | RMS m | mean error % | max abs m |', '|---|---|---|---|---|---|']
    for n in names:
        s_ = summary.get(n)
        out.append('| %s | %s |' % (n, ' | '.join(['-'] * 5)) if not s_ else '| %s | %d | %+.3f | %.3f | %+.1f | %.3f |'
                   % (n, s_['n'], s_['mean_m'], s_['rms_m'], s_['mean_pct'], s_['max_abs_m']))
    return '\n'.join(out)


def load_tape(path, day_of):
    with open(path) as fp:
        rows = list(csv.DictReader(fp))
    if not rows or 'wall' not in rows[0] or 'tape_m' not in rows[0]:
        raise SystemExit('%s: needs the columns wall, tape_m' % path)
    return [(parse_tape_wall(r['wall'], day_of), float(r['tape_m'])) for r in rows if r.get('tape_m', '').strip()]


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
    """11 Dec: the first 12 columns as before; then wheels / time to rest / EKF from the brake command, gate_stop_m
    (source) and the AUTO gate verdict (auto_supervisor uses gate_stop_m), and the flagged disagreements below"""
    out = ['| event | reference | brake onset s | verdict | speed m/s | VESC stop m | LiDAR stop m | estimate m | '
           'brake -> rest LiDAR / RF2O m | rest s | at 0.7 m/s m | gate | wheels / ttr / EKF m | gate_stop_m (source) | '
           'AUTO gate |',
           '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        out.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s / %s | %s | %s | %s | %s / %s / %s | %s | %s |' % (
            r['event'], r['reference'], fmt(r['onset_s']), r['verdict'], fmt(r.get('speed_mps'), 2),
            fmt(r.get('vesc_distance_m')), fmt(r.get('lidar_distance_m')), fmt(r.get('estimate_m')),
            fmt(r.get('lidar_rest_m')), fmt(r.get('rf2o_rest_m')), fmt(r.get('rest_s'), 2), fmt(r.get('at_0p7_m')),
            r.get('gate', '-'), fmt(r.get('vesc_brake_m')), fmt(r.get('time_to_rest_m')), fmt(r.get('ekf_rest_m')),
            ('%s (%s)' % (fmt(r.get('gate_stop_m')), r['gate_source'])) if r.get('gate_source') else '-',
            r.get('auto_gate', '-')))
    flagged = [r for r in rows if r.get('disagree')]
    if flagged:
        out.append('')
        out += ['DISAGREE %s at %.2f: %s' % (r['event'], r['wall'], r.get('gate_detail')) for r in flagged]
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
    rf2o = odom_path(data.get('/odom_rf2o', []))     # RF2O path length along the run
    ekf = odom_path(data.get('/ekf/odom', [])) or None   # 11 Dec: None = no /ekf/odom in the bag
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
    return events, joy, conv, erpm, scans, run_heartbeat(folder), rf2o, ekf


def add_brake_a(rows, conv_values):
    """13 Dec: rows from analyse() + conv_values [(t, phase, value A)] -> each row gets brake_a (A, 0.1 resolution)
    and brake_a_source ('stop' = commanded in this stop's window, 'run' = the run's most common STOP_BRAKE value,
    None = no STOP_BRAKE in the bag). Returns rows."""
    brakes = [(t, float(v)) for t, ph, v in conv_values if ph == 'STOP_BRAKE' and v is not None]
    run_a = None
    if brakes:
        vals = [round(v, 1) for _, v in brakes]
        run_a = max(set(vals), key=vals.count)
    for r in rows:
        a, src = None, None
        ref, on = r.get('reference_wall'), r.get('onset_s')
        if ref is not None and on is not None and math.isfinite(on):
            tb = ref + on
            t_end = tb + (r.get('rest_s') or 1.5) + 0.5
            w = [v for t, v in brakes if tb - 1e-6 <= t <= t_end]
            if w:
                a, src = round(max(w), 1), 'stop'
        if a is None and run_a is not None:
            a, src = run_a, 'run'
        r['brake_a'], r['brake_a_source'] = a, src
    return rows


def odom_path(msgs):
    """[(t, Odometry)] -> [(t, path length m)]"""
    out, path, last = [], 0.0, None
    for t, m in msgs:
        xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        if last is not None:
            path += math.hypot(xy[0] - last[0], xy[1] - last[1])
        last = xy
        out.append((t, path))
    return out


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
    self_test_11dec(gain, joy)
    print('PASS: teleop_onset: reference per event (last /ps4/joy, last link report, event time), brake onset from')
    print('      the converter STOP_BRAKE, verdict < 0.3 / 0.3-0.5 / >= 0.5 s (USB), L1 stop distance (VESC, LiDAR,')
    print('      estimate), not-moving events, released-L1 rows skipped; hidraw heartbeat run: CONTROLLER_LOST from')
    print('      the last hidraw report (also PS4_STALE), source read from run_info.json. No ROS, no bag.')
    print('PASS: L1 stop from the brake command to rest (LiDAR front median / RF2O path still < 1 cm over 0.3 s):')
    print('      0.7 m/s at 0.9 m/s^2 -> 0.27 m (VESC-timed value under-counts), larger source decides, gate <= 0.50 m,')
    print('      projection to 0.7 m/s.')
    print('PASS: --brake-detail: commanded vs motor current (peak / mean until the VESC stops), ERPM 0 while LiDAR /')
    print('      RF2O move > 0.05 m/s for > 0.1 s = wheel lock only above the sensorless floor + 0.1 (~0.34 m/s), v^2/2d.')


def _stop_scene(v, a, gain, lidar_jump_m=0.0, rf2o_scale=1.0, lock_at=None, t_press=10.95, tb=11.0, seed=5):
    """synthetic stop at v m/s, decel a from the brake command tb: conv, erpm (sensorless below SENSORLESS_ERPM; reads
    0 from lock_at = a wheel lock), LiDAR front median (wall 8 m ahead; lidar_jump_m = a false range drop from
    tb + 0.3 s on), RF2O path x rf2o_scale, EKF path (true) -> (conv, erpm, scans, rf2o, ekf, true distance)"""
    import random
    rnd = random.Random(seed)
    stop_t = v / a

    def x(t):
        if t <= tb:
            return v * (t - 10.0)
        tt = min(t - tb, stop_t)
        return v * (tb - 10.0) + v * tt - 0.5 * a * tt * tt
    n = int((tb - 10.0 + stop_t + 2.0) * 100)
    conv = [(10.0 + 0.02 * k, 'DRIVE') for k in range(int((tb - 10.0) / 0.02))] + \
           [(tb + 0.02 * k, 'STOP_BRAKE') for k in range(n // 2)]
    erpm = []
    for k in range(n):
        t = 10.0 + 0.01 * k
        e = max(0.0, (v - a * max(0.0, t - tb))) * gain
        if e < SENSORLESS_ERPM or (lock_at is not None and t >= lock_at):
            e = 0.0
        erpm.append((t, e))
    scans = [(10.0 + k / 30.0, 8.0 - x(10.0 + k / 30.0) - (lidar_jump_m if 10.0 + k / 30.0 >= tb + 0.3 else 0.0)
              + rnd.uniform(-0.002, 0.002)) for k in range(n * 3 // 10)]
    rf2o = [(10.0 + k / 20.0, x(10.0 + k / 20.0) * rf2o_scale) for k in range(n // 5)]
    ekf = [(10.0 + k / 50.0, x(10.0 + k / 50.0)) for k in range(n // 2)]
    return conv, erpm, scans, rf2o, ekf, v * v / (2 * a)


def self_test_11dec(gain, joy):
    """11 Dec: wheels / time to rest / EKF per stop, gate_stop_m, per-speed table gate, --tape, old rows"""
    l1 = [dict(wall='10.95', event='BRAKE_BUTTON', detail='L1 pressed: brake 5 A')]
    # (a) 10 Dec 162531-like 5 A stop from 1.5 m/s, 0.62 m: the LiDAR front median jumps 0.68 m (1.30 m), RF2O 17 %
    #     long; wheels + time to rest agree -> gate_stop_m ~0.62 m passes the 1.5 m/s gate (1.275 m)
    conv, erpm, scans, rf2o, ekf, true_m = _stop_scene(1.5, 1.5 ** 2 / (2 * 0.62), gain, lidar_jump_m=0.68,
                                                         rf2o_scale=1.17)
    r = analyse(l1, joy, conv, erpm, scans, gain, 0.9, None, rf2o, ekf)[0]
    assert r['lidar_rest_m'] > 1.2 and abs(r['rf2o_rest_m'] - 1.17 * true_m) < 0.03, r
    assert r['brake_stop_m'] > 1.275 and r['gate'].startswith('FAIL (> 1.27'), r       # old measure: refused
    assert abs(r['vesc_brake_m'] - true_m) < 0.04 and abs(r['time_to_rest_m'] - true_m) < 0.06, r
    assert abs(r['ekf_rest_m'] - true_m) < 0.02, r
    assert r['gate_source'] == 'wheels+ttr' and not r['disagree'], r
    assert abs(r['gate_stop_m'] - max(r['vesc_brake_m'], r['time_to_rest_m'])) < 1e-12, r
    assert r['auto_gate'].startswith('PASS (<= 1.27') and abs(r['gate_limit_m'] - 1.275) < 1e-9, r
    from auto_supervisor import auto_brake_gate
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        run = Path(td) / '20261210_162531_teleop_ps4_v1.50_brake5A_erpmmax13880_armed'
        run.mkdir()
        (run / 'teleop_onset.json').write_text(json.dumps([r] * 3, default=str))
        ok, why = auto_brake_gate(td, 1.5)
        assert ok and 'wheels+ttr' in why, why
    # (b) wheels and time to rest disagree (a wheel lock from tb + 0.15 s: the VESC reads 0 while the car rolls)
    #     -> the largest of all measures, flagged, named in the table
    cb, eb, sb, rb, kb, true_b = _stop_scene(1.5, 1.5 ** 2 / (2 * 0.62), gain, rf2o_scale=1.17, lock_at=11.15)
    rbad = analyse(l1, joy, cb, eb, sb, gain, 0.9, None, rb, kb)[0]
    assert rbad['vesc_brake_m'] < 0.3 and rbad['disagree'] and rbad['gate_source'] == 'max (disagree)', rbad
    allm = [rbad[k] for k in ('vesc_brake_m', 'time_to_rest_m', 'lidar_rest_m', 'rf2o_rest_m', 'ekf_rest_m')]
    assert rbad['gate_stop_m'] == max(allm) and abs(rbad['gate_stop_m'] - rbad['rf2o_rest_m']) < 1e-12, rbad
    assert 'differ' in rbad['gate_detail'] and 'max = rf2o' in rbad['gate_detail'], rbad
    assert 'DISAGREE BRAKE_BUTTON' in report([rbad]) and 'max (disagree)' in report([rbad])
    # agree_frac: a looser value accepts the same pair
    assert gate_measure(0.5, 0.56, {}, 0.15)[1] == 'wheels+ttr' and gate_measure(0.5, 0.6, {}, 0.15)[2]
    assert gate_measure(0.5, 0.6, {}, 0.2)[1] == 'wheels+ttr'
    assert gate_measure(None, 0.6, dict(lidar=0.7, ekf=None), 0.15)[:3] == (0.7, 'max (disagree)', True)
    assert gate_measure(None, None, dict(lidar=None))[0] is None
    # no /ekf/odom in the bag -> ekf_rest_m None, gate unchanged
    r_noekf = analyse(l1, joy, conv, erpm, scans, gain, 0.9, None, rf2o, None)[0]
    assert r_noekf['ekf_rest_m'] is None and r_noekf['gate_source'] == 'wheels+ttr', r_noekf
    # (c) a moving DEADMAN_RELEASED stop gets the same measures; a not-moving one none
    dm = analyse([dict(wall='10.98', event='DEADMAN_RELEASED', detail='')], joy, conv, erpm, scans, gain, 0.9, None,
                 rf2o, ekf)[0]
    assert dm['gate_source'] == 'wheels+ttr' and abs(dm['time_to_rest_m'] - true_m) < 0.06, dm
    assert 'gate' not in dm and 'brake_stop_m' not in dm and 'vesc_distance_m' not in dm, dm     # L1-only fields
    still = analyse([dict(wall='14.5', event='DEADMAN_RELEASED', detail='')], joy, conv, erpm, scans, gain, 0.9,
                    None, rf2o, ekf)[0]
    assert still['verdict'] == 'not moving' and 'gate_stop_m' not in still
    # per-speed table gate (auto_supervisor.brake_gate_limit_m): 0.50 m <= 0.70 m/s, 0.65 m at 1.0 m/s
    assert brake_gate(0.55, 0.7).startswith('FAIL (> 0.50') and brake_gate(0.55, 1.0).startswith('PASS (<= 0.65')
    assert brake_gate(0.55).startswith('FAIL (> 0.50')
    # (d) old JSON rows (before 11 Dec): no new fields -> report, tape and the AUTO gate still work
    old = dict(event='BRAKE_BUTTON', wall=10.95, reference='event', onset_s=0.03, verdict='PASS', speed_mps=1.5,
               brake_stop_m=0.70, gate='FAIL (> 0.50 m)')
    assert '| BRAKE_BUTTON |' in report([old]) and tape_compare([old], [(10.95, 0.6)])[0][0]['event'] is None
    # (e) --tape: rows matched to the nearest moving stop, error per measure; a tape row with no stop near is shown
    rows = [dict(r, wall=100.0), dict(rbad, wall=130.0), dict(still, wall=115.0)]
    matches, summ = tape_compare(rows, [(100.8, 0.60), (129.5, 0.64), (200.0, 0.5)], window=5.0)
    assert [m['event'] for m in matches] == ['BRAKE_BUTTON', 'BRAKE_BUTTON', None], matches
    assert abs(matches[0]['errors']['LiDAR'] - (r['lidar_rest_m'] - 0.60)) < 1e-12
    assert summ['wheels']['n'] == 2 and summ['EKF']['n'] == 2 and summ['RF2O']['mean_m'] > 0.05, summ
    txt = tape_report(matches, summ)
    assert 'NO STOP within the window' in txt and '| time to rest |' in txt
    assert abs(parse_tape_wall('1765380000.5', 0) - 1765380000.5) < 1e-9
    t0 = parse_tape_wall('16:25:31.5', 1765380000.0)
    import datetime as dt
    d0 = dt.datetime.fromtimestamp(t0)
    assert (d0.hour, d0.minute, d0.second, d0.microsecond) == (16, 25, 31, 500000)
    with tempfile.TemporaryDirectory() as td:
        f = Path(td) / 'tape.csv'
        f.write_text('wall,tape_m\n100.8,0.60\n129.5,0.64\n')
        assert load_tape(f, 0) == [(100.8, 0.60), (129.5, 0.64)]
        f.write_text('time,m\n1,2\n')
        try:
            load_tape(f, 0)
            raise AssertionError('bad tape header accepted')
        except SystemExit:
            pass
    # 13 Dec: brake_a per row from the converter's STOP_BRAKE values
    cvs = [(10.0, 'DRIVE', 1000.0), (10.5, 'STOP_BRAKE', 15.0), (11.0, 'STOP_BRAKE', 15.0), (13.0, 'RELEASED', 0.0),
           (20.2, 'STOP_BRAKE', 5.0), (22.5, 'RELEASED', 0.0), (30.1, 'STOP_BRAKE', 15.0)]
    rws = [dict(event='BRAKE_BUTTON', reference_wall=10.45, onset_s=0.05, rest_s=0.8),
           dict(event='BRAKE_BUTTON', reference_wall=20.15, onset_s=0.05, rest_s=0.8),
           dict(event='KILL', reference_wall=40.0, onset_s=None),
           dict(event='BRAKE_BUTTON', reference_wall=50.0, onset_s=0.04, rest_s=0.5)]
    add_brake_a(rws, cvs)
    assert [(r['brake_a'], r['brake_a_source']) for r in rws] == [(15.0, 'stop'), (5.0, 'stop'), (15.0, 'run'),
                                                                 (15.0, 'run')], rws
    assert add_brake_a([dict(event='KILL', onset_s=None)], [(1.0, 'DRIVE', 9.0)])[0]['brake_a'] is None
    print('PASS: 13 Dec: brake_a per stop = the commanded STOP_BRAKE current in its window (15 / 5 A told apart in')
    print('      one run), else the run\'s most common value (source run), none without STOP_BRAKE.')
    print('PASS: 11 Dec: per stop wheels (VESC from the brake command), time to rest (v x rest / 2), EKF path;')
    print('      gate_stop_m = larger of wheels / ttr when within 15 %%: a 1.5 m/s stop with a 1.30 m LiDAR jump and')
    print('      RF2O 17 %% long passes the 1.275 m gate on wheels+ttr (old brake_stop_m fails), also through')
    print('      auto_brake_gate; a wheel lock (wheels %.2f vs ttr %.2f m) -> max of all, flagged; moving DEADMAN stops'
          % (rbad['vesc_brake_m'], rbad['time_to_rest_m']))
    print('      measured; no /ekf/odom = EKF none; table gate per speed (0.50 / 0.65 m); old rows work; --tape matching')
    print('      (nearest stop within 5 s, error per measure, HH:MM:SS or epoch).')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', nargs='?')
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--brake-detail', action='store_true', help='6 Dec: commanded vs real brake current, wheel lock, '
                                                                'deceleration (teleop_brake.md / .json)')
    ap.add_argument('--out', help='write the outputs here instead of the run folder')
    ap.add_argument('--agree-frac', type=float, default=AGREE_FRAC,
                    help='11 Dec: wheels and time to rest agree within this fraction of the larger (default 0.15)')
    ap.add_argument('--tape', help='11 Dec: CSV with columns wall, tape_m (filmed stops) -> error of every measure')
    ap.add_argument('--tape-window', type=float, default=TAPE_WINDOW_S,
                    help='--tape: match within this many seconds of the event (default 5)')
    args = ap.parse_args()
    if not 0.0 < args.agree_frac < 1.0:
        ap.error('--agree-frac must be in (0, 1)')
    if args.self_test:
        self_test()
        return
    if not args.folder:
        ap.error('run folder or --self-test')
    p, ps4 = vp.load(), vp.load_ps4()
    extras = {}          # 13 Dec: always (brake_a per row needs the converter values)
    events, joy, conv, erpm, scans, heartbeat, rf2o, ekf = load_run(args.folder, extras)
    rows = analyse(events, joy, conv, erpm, scans, float(vp.get(p, 'drivetrain.speed_to_erpm_gain')),
                   float(ps4['floor_decel_mps2']), heartbeat, rf2o, ekf, args.agree_frac)
    add_brake_a(rows, extras['conv_values'])
    print('brake current per stop (13 Dec, brake_a): %s' % sorted(set(r['brake_a'] for r in rows
                                                                     if r.get('brake_a') is not None)))
    print('heartbeat source: %s; /ekf/odom: %s; agree_frac %.2f' % (heartbeat, 'yes' if ekf else 'NOT in the bag',
                                                                    args.agree_frac))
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
    if args.tape:
        day = min((r['wall'] for r in rows), default=0.0)
        matches, summary = tape_compare(rows, load_tape(args.tape, day), args.tape_window)
        tt = tape_report(matches, summary)
        print(tt)
        (out / 'teleop_tape.md').write_text(tt + '\n')
        (out / 'teleop_tape.json').write_text(json.dumps(dict(matches=matches, summary=summary), indent=2,
                                                         default=str))
        print('written: %s' % (out / 'teleop_tape.md'))


if __name__ == '__main__':
    main()
