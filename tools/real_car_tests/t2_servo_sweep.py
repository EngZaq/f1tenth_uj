#!/usr/bin/env python3
"""T2 servo sweep (F-02, F-06, F-17): servo value -> wheel angles, range, backlash, linear fit.

Stack: t2_servo_only.launch.py (vesc_driver alone). Motor phases DISCONNECTED; the tool also
reads back that every vesc_driver motor limit is 0 and that no mux / converter is running.
The tool is the only /commands/servo/position publisher. Line input (both hands are free to
measure); servo commands are slew-limited at 50 Hz.

Rules (Moatasem, 14 Nov; two servos already burned on this car), values in vehicle_params.yaml t2:
- Start inside the approved range (vehicle_params.yaml t2, 0.10-0.60 since 19 Nov) in 0.02 steps
  from the centre (vehicle_params steering.servo_offset: 0.320 on 19 Nov, 0.330 on 20 Nov, 0.335 since 21 Nov), then 0.01.
- Every new outward point is first visited for at most pulse_s (< 1 s) and the operator answers
  "binding / noise?". Yes -> that side ends at the previous point and the tool never goes back.
  No -> the point is confirmed and may be held for measuring (back to centre after max_hold_s).
  e -> no binding seen, but that side ends at the previous point (recorded as ended, not binding).
- A point outside the vesc_driver hard clip needs a relaunch with a clip just outside it
  (that relaunch is the approval). The operator can instead end that side there (e). Both sides
  run before any pause; the tool then saves and prints one relaunch command for both, then --resume.
- Any exit (q, Ctrl+C, SSH loss, error) slews back to the centre first.
- --extend-right DIR (19 Nov): continues the RIGHT side of an earlier run beyond its last free point
  in extend_step (0.02) steps, same 0.8 s visit + y/n/e prompt at every point, up to the driver clip
  (relaunch to go further) and the VESC maximum 1.0. Rows are appended to DIR/points.csv (note
  "extend_right"), fit.json is refitted (old one kept as fit_before_extend_right.json), and
  DIR/extend_right.json records the last free point, the stop and the proposed right driving clip
  (= last free point, one step before the stop). The left side is never commanded.

- --centre VALUE (1 Dec): sweep from VALUE instead of vehicle_params steering.servo_offset; it must
  be inside the approved t2 range (and the driver clip). vehicle_params.yaml is not changed.
- --measure-at LIST (1 Dec): the sweep still visits every 0.02 point with the binding prompt, but asks
  for wheel angles only at the grid point nearest each listed value (printed at the start), plus
  each side's last free point (end of travel) when that side ends. That last point is approached
  outward (from one step inside), like the other points of its side.
- --backlash-check (1 Dec): after both sides (no relaunch pending): centre-0.08, then 0.02 steps up
  to the centre and measure (approach from the left), then centre+0.08, steps down, measure (approach
  from the right). Never further out than that side's last free point.
- The options of a new sweep are stored in DIR/run.json; --resume / --extend-right / --fit use them.
- points.csv column approach: from_left = the last servo move was upward (servo increasing, i.e.
  coming from the left-steer side), from_right = downward, unknown = no move yet (start point).
- fit.json adds: per_side (offset, gain servo/rad and deg/servo; one backlash branch each: left =
  points approached from_right, right = from_left), centre_by_approach (servo
  where the mean of the two wheel angles is 0, per approach direction, and their midpoint),
  backlash_deg (mean angle) / backlash_servo from that pair inside it, and the measure_at plan.
  The top-level backlash_deg / backlash_servo keep their old meaning (centre_from_<side> pair).

Wheel angles in degrees, + = wheel turned LEFT (servo below the centre steers left: gain -0.50).

  t2_servo_sweep.py                  new sweep
  t2_servo_sweep.py --centre 0.36 --measure-at 0.30,0.22,0.12,0.36,0.42,0.50,0.60 --backlash-check
  t2_servo_sweep.py --resume DIR     continue after relaunching with a wider clip
  t2_servo_sweep.py --extend-right DIR   right-side limit extension, linked to that run
  t2_servo_sweep.py --fit DIR        fit only (offline)
  t2_servo_sweep.py --self-test
"""
import argparse
import csv
import json
import math
import os
import select
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import params as vp  # noqa: E402

FIELDS = ['wall', 'kind', 'side', 'servo', 'servo_seen', 'left_deg', 'right_deg', 'binding', 'note',
          'approach']
FORBIDDEN_NODES = {'physical_drive_mux', 'ackermann_to_vesc_node', 't1b_stop_converter',
                   'real_car_test_runner'}
ZERO_LIMITS = ['speed_min', 'speed_max', 'current_min', 'current_max', 'brake_min', 'brake_max',
               'duty_cycle_min', 'duty_cycle_max', 'position_min', 'position_max']
RATE_HZ = 50.0
EXT_TAG = 'extend_right'
VESC_SERVO_MAX = 1.0    # VESC firmware truncates the servo output to 0..1 (pwm_servo.c)
BACKLASH_SPAN = 0.08    # --backlash-check: start this far from the centre on each side
BACKLASH_DWELL_S = 0.3  # --backlash-check: pause at each step on the way back to the centre
BACKLASH_NOTES = {'left': ('backlash_from_left', 'centre_from_left'),
                  'right': ('backlash_from_right', 'centre_from_right')}
SIGN_HELP = ('  Sign: + = wheel turned LEFT, - = wheel turned RIGHT (degrees, left wheel first).\n'
             '  Example: "12.5 9.8" = both wheels left, "-9.8 -12.5" = both wheels right. '
             's = skip, q = quit.')


# ---------------------------------------------------------------- pure logic

def next_point(side, edge, rules):
    """Next outward servo value after the confirmed edge. side 'left' = decreasing servo."""
    lo, hi = rules['approved_servo_min'], rules['approved_servo_max']
    inside, outside = rules['inside_step'], rules['outside_step']
    if side == 'left':
        if edge - inside >= lo - 1e-9:
            return round(edge - inside, 3)
        return round(lo, 3) if edge > lo + 1e-9 else round(edge - outside, 3)
    if edge + inside <= hi + 1e-9:
        return round(edge + inside, 3)
    return round(hi, 3) if edge < hi - 1e-9 else round(edge + outside, 3)


def clip_needed(target, clip_lo, clip_hi, margin):
    """None if the driver clip already allows target, else the clip pair to relaunch with."""
    if clip_lo - 1e-9 <= target <= clip_hi + 1e-9:
        return None
    if target < clip_lo:
        return round(target - margin, 3), clip_hi
    return clip_lo, round(target + margin, 3)


def merge_clip(current, need):
    """Widest clip covering both pending relaunch requests (None = no request yet)."""
    if current is None:
        return need
    return round(min(current[0], need[0]), 3), round(max(current[1], need[1]), 3)


def equivalent_angle(left_deg, right_deg):
    """Bicycle-model angle (rad) from the two front wheels: cot d = (cot dL + cot dR) / 2."""
    a, b = math.radians(left_deg), math.radians(right_deg)
    if a * b > 0 and abs(a) > 1e-3 and abs(b) > 1e-3:
        return math.atan(2.0 / (1.0 / math.tan(a) + 1.0 / math.tan(b)))
    return 0.5 * (a + b)


def linear_fit(xs, ys):
    """ys = offset + gain * xs; returns (offset, gain, rms residual in ys units)."""
    n = len(xs)
    if n < 2:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 0:
        return None
    gain = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    offset = my - gain * mx
    rms = math.sqrt(sum((y - offset - gain * x) ** 2 for x, y in zip(xs, ys)) / n)
    return offset, gain, rms


def fit_rows(rows, centre, plan=None):
    """Servo -> angle results from measured rows (binding rows excluded)."""
    meas = [r for r in rows if r['kind'] == 'measure' and r['left_deg'] not in ('', None)]
    pts = [(float(r['servo']), equivalent_angle(float(r['left_deg']), float(r['right_deg'])), r)
           for r in meas]
    out = {'points': len(pts)}
    if len(pts) < 3:
        out['error'] = 'need >= 3 measured points'
        return out
    full = linear_fit([d for _, d, _ in pts], [s for s, _, _ in pts])
    if full:
        off, g, rms = full
        out.update(offset=round(off, 4), gain=round(g, 4), rms_servo=round(rms, 5),
                   rms_deg=round(math.degrees(rms / abs(g)), 3) if g else None,
                   centre=centre, offset_disagrees_with_centre=abs(off - centre) > 0.005)
    # Per-side fit = one backlash branch: rows with an approach recorded join the side whose outward
    # moves share it (left: from_right, right: from_left; 'unknown' joins neither); older rows
    # without the column are split by the wheel-angle sign as before.
    outward = {'left': 'from_right', 'right': 'from_left'}
    for name, sel in (('left', lambda d: d >= -1e-3), ('right', lambda d: d <= 1e-3)):
        sub = [(s, d) for s, d, r in pts
               if (r.get('approach') == outward[name] if r.get('approach') else sel(d))]
        f = linear_fit([d for _, d in sub], [s for s, _ in sub])
        if f:
            out['%s_offset' % name], out['%s_gain' % name] = round(f[0], 4), round(f[1], 4)
            out['%s_rms_servo' % name] = round(f[2], 5)
    angles = [d for _, d, _ in pts]
    out['max_left_rad'] = round(max(angles), 4)
    out['max_right_rad'] = round(min(angles), 4)
    out['max_left_servo'] = min((s for s, d, _ in pts if d == max(angles)), default=None)
    out['max_right_servo'] = max((s for s, d, _ in pts if d == min(angles)), default=None)
    per_side = {}
    for name in ('left', 'right'):
        g = out.get('%s_gain' % name)
        if g is not None:
            per_side[name] = dict(offset=out['%s_offset' % name], gain_servo_per_rad=g,
                                  gain_deg_per_servo=round(math.degrees(1.0 / g), 2) if g else None,
                                  rms_servo=out['%s_rms_servo' % name],
                                  approach=sorted({r.get('approach') or 'unknown' for r in meas
                                                   if r['side'] == name}))
    out['per_side'] = per_side
    # Legacy top-level backlash (unchanged, so refitting older runs gives the same numbers):
    # equivalent Ackermann angle of the centre_from_<side> pair, full-fit gain.
    c = {r['note']: equivalent_angle(float(r['left_deg']), float(r['right_deg']))
         for r in meas if r['note'] in ('centre_from_left', 'centre_from_right')}
    if len(c) == 2:
        dd = c['centre_from_left'] - c['centre_from_right']
        out['backlash_deg'] = round(math.degrees(dd), 3)
        if full and full[1]:
            out['backlash_servo'] = round(abs(dd * full[1]), 4)
    cba = centre_by_approach(meas, out)
    if cba:
        out['centre_by_approach'] = cba
    if plan:
        out['measure_at'] = [dict(p, measured=measured_at(rows, p['side'], p['grid'])) for p in plan]
    out['binding'] = [dict(servo=float(r['servo']), side=r['side'], note=r['note'])
                      for r in rows if r['kind'] == 'pulse' and r['binding'] == 'yes']
    out['ended_by_operator'] = [dict(servo=float(r['servo']), side=r['side'], note=r['note'])
                                for r in rows if r['binding'] == 'end']
    for side, pick in (('left', min), ('right', max)):
        pul = [r for r in rows if r['side'] == side and r['kind'] == 'pulse']
        free = [float(r['servo']) for r in pul if r['binding'] == 'no']
        stops = [float(r['servo']) for r in pul if r['binding'] == 'yes']
        if free:
            out['%s_last_free_servo' % side] = pick(free)
        if stops:
            out['%s_stop_servo' % side] = stops[0]
    return out


def centre_by_approach(meas, fit):
    """Centre per approach direction: servo where the mean of the two wheel angles is 0, from the
    centre measurement approached from that side (--backlash-check row, else the older
    centre_from_<side> row): centre = servo - g * mean (rad), g = near-centre gain (mean of the
    per-side gains, else the full fit). Backlash = from_left - from_right (mean angle, deg) and the
    centre gap (servo). None without any centre measurement of a known side."""
    gains = [fit[k] for k in ('left_gain', 'right_gain') if fit.get(k)]
    g = sum(gains) / len(gains) if len(gains) == 2 else fit.get('gain')
    cen = {}
    for side, notes in BACKLASH_NOTES.items():
        for note in notes:
            rs = [r for r in meas if r['note'] == note]
            if rs:
                r = rs[-1]
                mean = 0.5 * (float(r['left_deg']) + float(r['right_deg']))
                c = round(float(r['servo']) - g * math.radians(mean), 4) if g else None
                cen[side] = dict(servo=float(r['servo']), mean_deg=round(mean, 3), centre_servo=c,
                                 source=note, approach=r.get('approach') or 'unknown')
                break
    if not cen:
        return None
    res = dict(from_left=cen.get('left'), from_right=cen.get('right'),
               near_centre_gain=round(g, 4) if g else None)
    if len(cen) == 2:
        res['backlash_deg'] = round(cen['left']['mean_deg'] - cen['right']['mean_deg'], 3)
        cl, cr = cen['left']['centre_servo'], cen['right']['centre_servo']
        if cl is not None and cr is not None:
            res['midpoint_servo'] = round(0.5 * (cl + cr), 4)
            res['backlash_servo'] = round(abs(cl - cr), 4)
    return res


def approach_label(direction):
    """+1 = last servo move upward (came from the left-steer side), -1 = downward, None = no move."""
    return {1: 'from_left', -1: 'from_right'}.get(direction, 'unknown')


def check_centre(value, rules):
    """--centre: finite and strictly inside the approved t2 range; rounded to 0.001."""
    lo, hi = float(rules['approved_servo_min']), float(rules['approved_servo_max'])
    v = float(value)
    if not math.isfinite(v) or not lo < round(v, 3) < hi:
        raise SystemExit('--centre %s: must be inside the approved t2 range (%.3f < centre < %.3f).'
                         % (value, lo, hi))
    return round(v, 3)


def side_grid(side, centre, rules):
    """The points the sweep visits on one side inside the approved range, in visiting order."""
    lo, hi = float(rules['approved_servo_min']), float(rules['approved_servo_max'])
    out, e = [], centre
    while True:
        e = next_point(side, e, rules)
        if not lo - 1e-9 <= e <= hi + 1e-9:
            return out
        out.append(e)


def parse_list(text):
    try:
        vals = [float(x) for x in text.split(',') if x.strip()]
    except ValueError:
        raise SystemExit('--measure-at: comma-separated servo values, e.g. 0.30,0.22,0.36')
    if not vals:
        raise SystemExit('--measure-at: empty list')
    return vals


def measure_plan(values, centre, rules):
    """--measure-at: the sweep grid point nearest each value (tie: the one nearer the centre)."""
    lo, hi = float(rules['approved_servo_min']), float(rules['approved_servo_max'])
    plan = []
    for v in values:
        if not math.isfinite(v) or not lo - 1e-9 <= v <= hi + 1e-9:
            raise SystemExit('--measure-at %s: outside the approved t2 range %.3f..%.3f.' % (v, lo, hi))
        v = round(v, 3)
        if abs(v - centre) < 1e-6:
            plan.append(dict(requested=v, side='centre', grid=centre))
            continue
        side = 'left' if v < centre else 'right'
        grid = side_grid(side, centre, rules)
        if not grid:
            raise SystemExit('--measure-at %s: no sweep point on the %s side.' % (v, side))
        g = min(grid, key=lambda x: (round(abs(x - v), 6), abs(x - centre)))
        plan.append(dict(requested=v, side=side, grid=g))
    return plan


def plan_targets(plan, side, servo):
    """Requested values of the plan that map to this grid point of this side."""
    return [p['requested'] for p in plan or [] if p['side'] == side and abs(p['grid'] - servo) < 1e-6]


def backlash_path(centre, side, edge, step, span=BACKLASH_SPAN):
    """--backlash-check: servo values from centre -/+ span (never past that side's last free point)
    back to the centre in step steps; [] if that side has no free point a full step out."""
    sign = -1 if side == 'left' else 1
    n = int(math.floor(min(span, abs(edge - centre)) / step + 1e-6))
    return [round(centre + sign * k * step, 3) for k in range(n, -1, -1)] if n else []


def extend_state(rows):
    """Right-side extension: (last free right servo or None, extension done, stop servo or None)."""
    edge, done, stop = None, False, None
    for r in rows:
        if r['side'] != 'right':
            continue
        s = float(r['servo'])
        if r['kind'] == 'pulse' and r['binding'] == 'no':
            edge = s if edge is None else max(edge, s)
        if r['note'].startswith(EXT_TAG) and r['binding'] in ('yes', 'end'):
            done = True
            if r['binding'] == 'yes' and stop is None:
                stop = s
    return edge, done, stop


def extend_next(edge, step):
    """Next extension point, or None past the VESC maximum."""
    t = round(edge + step, 3)
    return t if t <= VESC_SERVO_MAX + 1e-9 else None


def measured_at(rows, side, servo):
    return any(r['kind'] == 'measure' and r['side'] == side and r['left_deg'] not in ('', None)
               and abs(float(r['servo']) - servo) < 1e-6 for r in rows)


def extend_right(node, rules, rows, record, measure, clip_hi):
    """Right-side limit extension (see module doc). Returns the target that needs a wider clip, or None."""
    edge, done, _ = extend_state(rows)
    if edge is None:
        raise SystemExit('No confirmed right point in this run: run the normal sweep first.')
    if done:
        print('Right extension already ended in this run (last free point %.3f).' % edge)
        return None
    step = float(rules['extend_step'])
    print('Right extension from %.3f in %.3f steps; driver clip max %.3f.' % (edge, step, clip_hi))
    node.go(edge)  # slews through confirmed points only
    pending = None
    while True:
        target = extend_next(edge, step)
        if target is None:
            record(kind='end', side='right', servo=edge, binding='end',
                   note='%s: VESC servo maximum %.1f reached' % (EXT_TAG, VESC_SERVO_MAX))
            break
        if target > clip_hi + 1e-9:
            ans = (ask('Next point %.3f is above the driver clip %.3f. Enter = pause for a wider clip, '
                       'e = end the right side here:' % (target, clip_hi), 300) or '').lower()
            if ans == 'e':
                record(kind='end', side='right', servo=edge, binding='end',
                       note='%s: ended by operator at the clip, next %.3f' % (EXT_TAG, target))
            else:
                pending = target
            break
        node.go(target)
        time.sleep(float(rules['pulse_s']))
        node.go(edge)
        ans = None
        while ans not in ('y', 'n', 'e'):
            ans = (ask('Binding, end stop or noise at %.3f? [y/n, e = no binding, end side here]:'
                       % target, 300) or '').lower()
        if ans == 'y':
            record(kind='pulse', side='right', servo=target, binding='yes', note='%s: stop' % EXT_TAG)
            print('Right side: stop at %.3f, last free point %.3f.' % (target, edge))
            break
        if ans == 'e':
            record(kind='pulse', side='right', servo=target, binding='end',
                   note='%s: no binding; ended by operator at %.3f' % (EXT_TAG, edge))
            print('Right side ends at %.3f (operator).' % edge)
            break
        record(kind='pulse', side='right', servo=target, binding='no', note=EXT_TAG)
        edge = target
        measure(edge, 'right', EXT_TAG)
    edge, done, _ = extend_state(rows)
    if done and not measured_at(rows, 'right', edge):
        print('Last free point %.3f: measure it now (this sets max_right).' % edge)
        measure(edge, 'right', '%s_last_free' % EXT_TAG)
    return pending


def extend_summary(rows, linked, clip_hi):
    edge, done, stop = extend_state(rows)
    ext = [dict(servo=float(r['servo']), binding=r['binding'], kind=r['kind'], note=r['note'])
           for r in rows if r['side'] == 'right' and r['note'].startswith(EXT_TAG)]
    return dict(linked_run=str(linked), driver_clip_max=clip_hi, step_points=ext,
                last_free_servo=edge, stop_servo=stop, ended=done,
                last_free_measured=measured_at(rows, 'right', edge) if edge is not None else False,
                proposed_right_driving_clip=edge if done else None,
                rule='driving clip = last free point, one step before the stop (left: 0.10, stop ~0.08)')


def edges_from_rows(rows, centre):
    """Resume: confirmed outward edge and done flag per side from earlier rows."""
    state = {'left': [centre, False], 'right': [centre, False]}
    for r in rows:
        side = r['side']
        if side not in state:
            continue
        s = float(r['servo'])
        if r['binding'] in ('yes', 'end'):  # binding pulse, or side ended by the operator
            state[side][1] = True
        elif r['kind'] == 'pulse' and r['binding'] == 'no':
            if (side == 'left' and s < state[side][0]) or (side == 'right' and s > state[side][0]):
                state[side][0] = s
    return state


def self_test():
    p = vp.load()
    rules = vp.get(p, 't2')
    centre = 0.320   # algorithm / fit fixture (the 19 Nov T2 grid), independent of the yaml
    live_centre = float(vp.get(p, 'steering.servo_offset'))

    def walk(side, n, r, c=centre):
        out, e = [], c
        for _ in range(n):
            e = next_point(side, e, r)
            out.append(e)
        return out
    # Step algorithm on a fixed range (independent of the yaml): 0.02 inside, edge, then 0.01
    fixed = dict(rules, approved_servo_min=0.22, approved_servo_max=0.455)
    left = walk('left', 7, fixed)
    assert left == [0.30, 0.28, 0.26, 0.24, 0.22, 0.21, 0.20], left
    right = walk('right', 9, fixed)
    assert right == [0.34, 0.36, 0.38, 0.40, 0.42, 0.44, 0.455, 0.465, 0.475], right
    # 19 Nov grid (centre 0.320, range 0.10-0.60): the measured points 0.28 0.20 0.10 / 0.36 0.46 0.60
    # lie on it, and the next point after each edge is outside a 0.10-0.60 clip (operator answered e).
    r19 = dict(rules, approved_servo_min=0.10, approved_servo_max=0.60)
    left = walk('left', 12, r19)
    assert left[:11] == [0.30, 0.28, 0.26, 0.24, 0.22, 0.20, 0.18, 0.16, 0.14, 0.12, 0.10], left
    assert left[11] == 0.09 and clip_needed(0.09, 0.10, 0.60, rules['clip_margin']) is not None
    right = walk('right', 15, r19)
    assert right[:14] == [0.34, 0.36, 0.38, 0.40, 0.42, 0.44, 0.46, 0.48, 0.50, 0.52, 0.54, 0.56,
                          0.58, 0.60], right
    assert right[14] == 0.61 and clip_needed(0.61, 0.10, 0.60, rules['clip_margin']) is not None
    # Live yaml (centre and approved range): 0.02 steps from the centre, ending exactly on each edge,
    # then 0.01 beyond it, which needs a wider clip.
    lo, hi = float(rules['approved_servo_min']), float(rules['approved_servo_max'])
    assert lo < live_centre < hi
    for side, edge, sign in (('left', lo, -1), ('right', hi, 1)):
        pts = walk(side, 60, rules, live_centre)
        k = pts.index(round(edge, 3))
        steps = [round(b - a, 3) for a, b in zip([live_centre] + pts[:k], pts[:k + 1])]
        assert all(abs(x) == 0.02 for x in steps[:-1]) and 0 < abs(steps[-1]) <= 0.02 + 1e-9, (side, steps)
        assert pts[k + 1] == round(edge + sign * 0.01, 3)
        assert clip_needed(pts[k + 1], lo, hi, rules['clip_margin']) is not None
    assert clip_needed(0.10, 0.10, 0.60, rules['clip_margin']) is None
    assert clip_needed(0.60, 0.10, 0.60, rules['clip_margin']) is None
    assert clip_needed(0.22, 0.215, 0.46, 0.005) is None
    assert clip_needed(0.21, 0.215, 0.46, 0.005) == (0.205, 0.46)
    assert clip_needed(0.465, 0.215, 0.46, 0.005) == (0.215, 0.47)
    assert abs(equivalent_angle(10, 10) - math.radians(10)) < 1e-9
    assert abs(equivalent_angle(-5, -5) + math.radians(5)) < 1e-9
    assert equivalent_angle(0.0, 0.0) == 0.0
    d = equivalent_angle(22.0, 18.0)   # Ackermann: inner wheel turns more
    assert math.radians(18) < d < math.radians(22)
    # Fit recovers servo = 0.320 - 0.50 d on the right and -0.45 d on the left
    rows = []
    for s in (0.30, 0.28, 0.26, 0.34, 0.36, 0.38):
        g = -0.45 if s < centre else -0.50
        deg = math.degrees((s - centre) / g)
        rows.append(dict(kind='measure', side='left' if s < centre else 'right', servo=s,
                         left_deg=deg, right_deg=deg, binding='', note=''))
    rows.append(dict(kind='measure', side='centre', servo=centre, left_deg=0.3, right_deg=0.3,
                     binding='', note='centre_from_left'))
    rows.append(dict(kind='measure', side='centre', servo=centre, left_deg=-0.2, right_deg=-0.2,
                     binding='', note='centre_from_right'))
    rows.append(dict(kind='pulse', side='left', servo=0.24, left_deg='', right_deg='',
                     binding='yes', note=''))
    f = fit_rows(rows, centre)
    assert abs(f['left_gain'] + 0.45) < 0.02 and abs(f['right_gain'] + 0.50) < 0.02, f
    assert abs(f['backlash_deg'] - 0.5) < 1e-6 and f['binding'][0]['servo'] == 0.24
    assert f['max_left_servo'] == 0.26 and f['max_right_servo'] == 0.38
    pulses = [dict(kind='pulse', side='left', servo=0.30, binding='no'),
              dict(kind='pulse', side='left', servo=0.28, binding='no'),
              dict(kind='pulse', side='right', servo=0.34, binding='no'),
              dict(kind='pulse', side='right', servo=0.36, binding='yes')]
    st = edges_from_rows(pulses, centre)
    assert st == {'left': [0.28, False], 'right': [0.34, True]}, st
    # 'e' after a pulse: side done, edge stays at the last confirmed point; 'e' at the clip likewise
    ended = pulses[:3] + [dict(kind='pulse', side='right', servo=0.36, binding='end', note=''),
                          dict(kind='end', side='left', servo=0.28, binding='end', note='')]
    st = edges_from_rows(ended, centre)
    assert st == {'left': [0.28, True], 'right': [0.34, True]}, st
    f = fit_rows(rows + ended, centre)
    assert [e['side'] for e in f['ended_by_operator']] == ['right', 'left'] and len(f['binding']) == 1
    # Both sides paused at the clip: one relaunch covering both
    assert merge_clip(None, (0.205, 0.46)) == (0.205, 0.46)
    assert merge_clip((0.205, 0.46), (0.215, 0.47)) == (0.205, 0.47)
    # --extend-right: state from a finished main run (right ended by e at the 0.60 clip)
    main = [dict(kind='pulse', side='right', servo=v, binding='no', note='') for v in (0.34, 0.46, 0.60)]
    main += [dict(kind='measure', side='right', servo=0.60, left_deg=-19.0, right_deg=-11.0,
                  binding='', note=''),
             dict(kind='end', side='right', servo=0.60, binding='end', note='ended by operator at the clip')]
    assert extend_state(main) == (0.60, False, None)       # main-run clip end is not an extension end
    assert extend_next(0.60, 0.02) == 0.62 and extend_next(0.98, 0.02) == 1.0
    assert extend_next(1.0, 0.02) is None

    class FakeNode:
        def __init__(self):
            self.went = []

        def go(self, v):
            self.went.append(round(v, 3))

    def scripted(answers):
        it = iter(answers)
        return lambda prompt, timeout: next(it)

    def run_ext(answers, measures, clip_hi):
        rows = [dict(r) for r in main]
        node, meas = FakeNode(), iter(measures)

        def record(**kw):
            rows.append({k: kw.get(k, '') for k in FIELDS})

        def measure(servo, side, note=''):
            m = next(meas)
            if m is not None:
                record(kind='measure', side=side, servo=servo, left_deg=m[0], right_deg=m[1], note=note)
        saved = globals()['ask']
        globals()['ask'] = scripted(answers)
        try:
            pending = extend_right(node, dict(rules, pulse_s=0.0), rows, record, measure, clip_hi)
        finally:
            globals()['ask'] = saved
        return rows, node, pending
    # n, n, y with 's' at 0.62/0.64, then the last free point 0.64 is measured at the end
    rows_x, node, pending = run_ext(['n', 'n', 'y'], [None, None, (-24.0, -15.0)], 1.0)
    assert pending is None and node.went[:4] == [0.60, 0.62, 0.60, 0.64], node.went
    assert max(node.went) == 0.66 and 0.68 not in node.went     # stop point visited, never passed
    assert extend_state(rows_x) == (0.64, True, 0.66)
    f = fit_rows(rows + rows_x, centre)      # with the fit fixture: >= 3 measured points
    assert f['max_right_servo'] == 0.64 and f['right_last_free_servo'] == 0.64, f
    assert f['right_stop_servo'] == 0.66 and 0.66 in [b['servo'] for b in f['binding']]
    assert f['left_stop_servo'] == 0.24
    sm = extend_summary(rows_x, '/x', 1.0)
    assert sm['proposed_right_driving_clip'] == 0.64 and sm['last_free_measured'] and sm['stop_servo'] == 0.66
    # e after one free point: ended, no stop, last free 0.62 already measured -> no extra prompt
    rows_e, _, _ = run_ext(['n', 'e'], [(-21.0, -13.0)], 1.0)
    assert extend_state(rows_e) == (0.62, True, None)
    assert sum(r['kind'] == 'measure' for r in rows_e) == 2      # main 0.60 + 0.62, no extra prompt
    # clip 0.64: two free points, then the clip prompt: Enter -> pause at 0.66 (not commanded)
    rows_p, node, pending = run_ext(['n', 'n', ''], [None, None], 0.64)
    assert pending == 0.66 and 0.66 not in node.went and extend_state(rows_p) == (0.64, False, None)
    # an extension that already ended commands nothing and asks nothing
    idle = FakeNode()
    assert extend_right(idle, rules, rows_x, None, None, 1.0) is None and idle.went == []
    self_test_centre_options(rules)
    print('PASS: sweep order (0.02 inside the range, then 0.01), live range 0.10-0.60 grid and')
    print('      edges, clip relaunch values,')
    print('      equivalent Ackermann angle, linear + per-side fit, backlash, binding record,')
    print('      resume edges, side ended by operator (e), one relaunch for both sides,')
    print('      --extend-right (y / e / clip pause, stop never passed, last free point measured,')
    print('      fit max_right + last free / stop, summary driving clip),')
    print('      --centre (approved range only), --measure-at (nearest grid point, tie nearer the centre,')
    print('      outside range refused, binding prompt at every 0.02 point, last free point measured')
    print('      outward), --backlash-check (0.02 steps to the centre from -0.08 / +0.08, never past a')
    print('      free point), approach per point, centre per approach + midpoint + backlash, run.json.')
    print('      No ROS imported; nothing published.')


def self_test_centre_options(rules):
    """--centre / --measure-at / --backlash-check on a fake servo with backlash (no ROS)."""
    import tempfile
    from types import SimpleNamespace
    r = dict(rules, approved_servo_min=0.10, approved_servo_max=0.60, inside_step=0.02,
             outside_step=0.01, pulse_s=0.0)
    # --centre: strictly inside the approved range
    assert check_centre(0.36, r) == 0.36 and check_centre('0.3604', r) == 0.36
    for bad in (0.10, 0.60, 0.05, 0.65, float('nan'), float('inf')):
        try:
            check_centre(bad, r)
        except SystemExit:
            continue
        raise AssertionError('centre %r accepted' % bad)
    # grid from 0.36: 0.02 steps reach both edges exactly
    assert side_grid('left', 0.36, r) == [round(0.34 - 0.02 * k, 3) for k in range(13)]
    assert side_grid('right', 0.36, r) == [round(0.38 + 0.02 * k, 3) for k in range(12)]
    today = parse_list('0.30,0.22,0.12,0.36,0.42,0.50,0.60')
    plan = measure_plan(today, 0.36, r)
    assert [(q['side'], q['grid']) for q in plan] == [
        ('left', 0.30), ('left', 0.22), ('left', 0.12), ('centre', 0.36), ('right', 0.42),
        ('right', 0.50), ('right', 0.60)], plan
    # off-grid values (centre 0.335): nearest grid point, tie -> the one nearer the centre
    q = measure_plan([0.30, 0.305, 0.50], 0.335, r)
    assert [x['grid'] for x in q] == [0.295, 0.315, 0.495], q
    for bad in ('0.09', '0.61', 'x', ''):
        try:
            measure_plan(parse_list(bad), 0.36, r)
        except SystemExit:
            continue
        raise AssertionError('measure-at %r accepted' % bad)
    assert backlash_path(0.36, 'left', 0.10, 0.02) == [0.28, 0.30, 0.32, 0.34, 0.36]
    assert backlash_path(0.36, 'right', 0.60, 0.02) == [0.44, 0.42, 0.40, 0.38, 0.36]
    assert backlash_path(0.36, 'left', 0.32, 0.02) == [0.32, 0.34, 0.36]   # never past the free point
    assert backlash_path(0.36, 'right', 0.36, 0.02) == []
    assert approach_label(1) == 'from_left' and approach_label(-1) == 'from_right'
    assert approach_label(None) == 'unknown'
    assert '+ = wheel turned LEFT' in SIGN_HELP and '"12.5 9.8"' in SIGN_HELP and '"-9.8 -12.5"' in SIGN_HELP

    true_c, back = 0.362, 0.03          # model: centre 0.362, 0.03 servo backlash, gains -0.45 / -0.50

    class Car:
        def __init__(self):
            self.pos, self.dir, self.went = 0.36, None, []

        def go(self, v):
            v = round(v, 3)
            if abs(v - self.pos) > 1e-6:
                self.dir = 1 if v > self.pos else -1
            self.pos = v
            self.went.append(v)

        def approach(self):
            return approach_label(self.dir)

        def wheels(self):
            eff = self.pos - (self.dir or 0) * back / 2      # linkage lags the servo
            d = math.degrees((eff - true_c) / (-0.45 if eff < true_c else -0.50))
            return round(d, 3), round(d, 3)

    def run_sweep(answers, plan, backlash=True):
        car, rows, it = Car(), [], iter(answers)

        def record(**kw):
            rows.append({k: kw.get(k, '') for k in FIELDS})

        def measure(servo, side, note=''):
            car.go(servo)
            ld, rd = car.wheels()
            record(kind='measure', side=side, servo=servo, left_deg=ld, right_deg=rd, note=note,
                   approach=car.approach())
        saved = globals()['ask']
        globals()['ask'] = lambda prompt, timeout: next(it)
        try:
            if plan_targets(plan, 'centre', 0.36):
                measure(0.36, 'centre', 'centre_start')
            relaunch = sweep_sides(car, r, 0.36, rows, record, measure, 0.10, 0.60, plan)
            if backlash and not relaunch:
                backlash_check(car, r, 0.36, rows, measure, dwell=0.0)
        finally:
            globals()['ask'] = saved
        assert next(it, 'END') == 'END', 'unused answers'          # no prompt skipped
        return car, rows, relaunch

    # Today: 13 left points n + e at the 0.09 clip prompt, 12 right points n + e at 0.61
    car, rows, relaunch = run_sweep(['n'] * 13 + ['e'] + ['n'] * 12 + ['e'], plan)
    assert relaunch is None and min(car.went) == 0.10 and max(car.went) == 0.60
    pulses = [float(x['servo']) for x in rows if x['kind'] == 'pulse']
    assert pulses == side_grid('left', 0.36, r) + side_grid('right', 0.36, r)  # prompt at every point
    lo_new, hi_new, lo, hi = [], [], 0.36, 0.36                  # outward only: each new extreme once
    for v in car.went:
        if v < lo - 1e-9:
            lo = v
            lo_new.append(v)
        if v > hi + 1e-9:
            hi = v
            hi_new.append(v)
    assert lo_new == side_grid('left', 0.36, r) and hi_new == side_grid('right', 0.36, r)
    m = [(x['servo'], x['note'], x['approach']) for x in rows if x['kind'] == 'measure']
    assert m == [(0.36, 'centre_start', 'unknown'),
                 (0.30, 'measure_at 0.300', 'from_right'), (0.22, 'measure_at 0.220', 'from_right'),
                 (0.12, 'measure_at 0.120', 'from_right'), (0.10, 'last_free', 'from_right'),
                 (0.42, 'measure_at 0.420', 'from_left'), (0.50, 'measure_at 0.500', 'from_left'),
                 (0.60, 'measure_at 0.600', 'from_left'),          # 0.60 = last free, measured once
                 (0.36, 'backlash_from_left', 'from_left'), (0.36, 'backlash_from_right', 'from_right')], m
    i = len(car.went) - 1 - car.went[::-1].index(0.28)
    assert car.went[i:] == [0.28, 0.30, 0.32, 0.34, 0.36, 0.36, 0.44, 0.42, 0.40, 0.38, 0.36, 0.36], car.went[i:]
    f = fit_rows(rows, 0.36, plan)
    cb = f['centre_by_approach']
    assert abs(cb['from_left']['centre_servo'] - (true_c + back / 2)) < 0.003, cb
    assert abs(cb['from_right']['centre_servo'] - (true_c - back / 2)) < 0.003, cb
    assert abs(cb['midpoint_servo'] - true_c) < 0.002 and abs(cb['backlash_servo'] - back) < 0.003, f
    assert cb['backlash_deg'] > 0 and 'backlash_deg' not in f and all(x['measured'] for x in f['measure_at'])
    assert abs(f['per_side']['right']['gain_servo_per_rad'] + 0.50) < 0.02, f['per_side']
    assert f['per_side']['left']['approach'] == ['from_right'], f['per_side']
    assert f['per_side']['right']['approach'] == ['from_left'], f['per_side']
    # binding at 0.30 on the left: side ends at 0.32, measured approached outward from 0.34; nothing
    # below 0.30 is ever commanded; the backlash check starts at 0.32, not 0.28
    car, rows, _ = run_sweep(['n', 'n', 'y'] + ['n'] * 12 + ['e'], plan)
    assert min(car.went) == 0.30 and car.went.count(0.30) == 1
    lf = [x for x in rows if x['note'] == 'last_free']
    assert len(lf) == 1 and lf[0]['servo'] == 0.32 and lf[0]['approach'] == 'from_right'
    assert 0.28 not in car.went
    assert [x['measured'] for x in fit_rows(rows, 0.36, plan)['measure_at']][:3] == [False] * 3
    # clip pause on the right (Enter): no backlash check yet, one relaunch returned
    car, rows, relaunch = run_sweep(['n'] * 13 + ['e'] + ['n'] * 12 + [''], plan)
    assert relaunch == (0.10, 0.615) and not any(x['note'].startswith('backlash') for x in rows)
    # run.json: resume / fit reuse the stored options; options on the command line are refused
    with tempfile.TemporaryDirectory() as d:
        Path(d, 'run.json').write_text(json.dumps(dict(centre=0.36, measure_at=plan, backlash_check=True)))
        a = SimpleNamespace(resume=d, extend_right=None, fit=None, centre=None, measure_at=None,
                            backlash_check=False)
        c, pl, bk, _ = resolve_options(a, {}, r)
        assert c == 0.36 and pl == plan and bk
        try:
            resolve_options(SimpleNamespace(**dict(vars(a), centre=0.335)), {}, r)
        except SystemExit:
            pass
        else:
            raise AssertionError('--centre accepted on a run with run.json')


# ---------------------------------------------------------------- operator I/O

class Abort(Exception):
    pass


def ask(prompt, timeout):
    """Line input with a timeout; None on timeout. Abort on EOF (SSH lost) or 'q'."""
    print(prompt, end=' ', flush=True)
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        print('(timeout)')
        return None
    line = sys.stdin.readline()
    if not line:
        raise Abort('terminal closed')
    line = line.strip()
    if line.lower() == 'q':
        raise Abort('operator quit')
    return line


# ---------------------------------------------------------------- sweep loop (no ROS; self-tested)

def sweep_sides(node, rules, centre, rows, record, measure, clip_lo, clip_hi, plan=None):
    """Both sides outward from the centre, left first (rules in the module doc). Without a plan every
    confirmed point is measured and the centre is measured after each side (centre_from_<side>).
    With a --measure-at plan only its grid points and each side's last free point are measured.
    Returns the clip pair for one pending relaunch, or None."""
    edges = edges_from_rows(rows, centre)
    step = float(rules['inside_step'])
    relaunch = None
    for side in ('left', 'right'):
        edge, done = edges[side]
        start_edge, ended = edge, False
        while not done:
            target = next_point(side, edge, rules)
            need = clip_needed(target, clip_lo, clip_hi, float(rules['clip_margin']))
            if need:
                ans = (ask('%s side: next point %.3f is outside the driver clip %.3f..%.3f. '
                           'Enter = pause for a wider clip, e = end this side here:' % (
                               side, target, clip_lo, clip_hi), 300) or '').lower()
                if ans == 'e':
                    record(kind='end', side=side, servo=edge, binding='end',
                           note='ended by operator at the clip, next %.3f' % target)
                    print('%s side ends at %.3f (operator).' % (side, edge))
                    ended = True
                else:
                    relaunch = merge_clip(relaunch, need)
                break
            # First visit: at most pulse_s at the new point, then back to the confirmed edge.
            node.go(target)
            time.sleep(float(rules['pulse_s']))
            node.go(edge)
            ans = None
            while ans not in ('y', 'n', 'e'):
                ans = (ask('Binding, end stop or noise at %.3f? [y/n, e = no binding, end side here]:'
                           % target, 300) or '').lower()
            if ans == 'e':
                record(kind='pulse', side=side, servo=target, binding='end',
                       note='no binding; side ended by operator at %.3f' % edge)
                print('%s side ends at %.3f (operator).' % (side, edge))
                ended = True
                break
            record(kind='pulse', side=side, servo=target, binding='yes' if ans == 'y' else 'no')
            if ans == 'y':
                print('%s side ends at %.3f (binding at %.3f).' % (side, edge, target))
                ended = True
                break
            edge = target
            if plan is None:
                measure(edge, side)
            else:
                req = plan_targets(plan, side, edge)
                if req:
                    print('Measure point: requested %s -> sweep grid %.3f.' % (
                        ', '.join('%.3f' % v for v in req), edge))
                    measure(edge, side, 'measure_at %s' % ' '.join('%.3f' % v for v in req))
        if plan is not None:
            if ended and abs(edge - centre) > 1e-6 and not measured_at(rows, side, edge):
                inner = round(edge + (1 if side == 'left' else -1) * min(step, abs(edge - centre)), 3)
                print('%s side: end of travel, last free point %.3f (approached outward from %.3f).'
                      % (side, edge, inner))
                node.go(inner)
                node.go(edge)
                measure(edge, side, 'last_free')
        elif edge != start_edge:
            # Approach the centre from this side (only if the side moved now, so a resume does not
            # ask again for a side finished earlier).
            node.go(centre)
            measure(centre, 'centre', 'centre_from_%s' % side)
    return relaunch


def backlash_check(node, rules, centre, rows, measure, dwell=BACKLASH_DWELL_S):
    """--backlash-check (after both sides): centre from below in steps, measure; then from above."""
    step = float(rules['inside_step'])
    edges = edges_from_rows(rows, centre)
    for side in ('left', 'right'):
        note = BACKLASH_NOTES[side][0]
        if any(r['kind'] == 'measure' and r['note'] == note for r in rows):
            continue                               # done in an earlier session of this run
        path = backlash_path(centre, side, edges[side][0], step)
        if not path:
            print('Backlash check from the %s skipped: no free point %.2f out on that side.' % (side, step))
            continue
        print('Backlash check, approach from the %s: %.3f -> %.3f in %.3f steps.' % (
            side, path[0], centre, step))
        for v in path:
            node.go(v)
            time.sleep(dwell)
        measure(centre, 'centre', note)


# ---------------------------------------------------------------- ROS

def resolve_options(args, p, rules):
    """(centre, measure_at plan or None, backlash_check, stored run.json or None). A new sweep takes
    them from the command line; --resume / --extend-right / --fit from the run's run.json."""
    folder = args.resume or args.extend_right or args.fit
    meta = None
    if folder and (Path(folder).expanduser() / 'run.json').exists():
        meta = json.loads((Path(folder).expanduser() / 'run.json').read_text())
        given = [o for o, v in (('--centre', args.centre), ('--measure-at', args.measure_at),
                                ('--backlash-check', args.backlash_check)) if v]
        if given:
            raise SystemExit('%s: this run stores its options in run.json (centre %.3f); drop %s.'
                             % (folder, meta['centre'], ' '.join(given)))
        return float(meta['centre']), meta.get('measure_at'), bool(meta.get('backlash_check')), meta
    if args.centre is not None:
        centre = check_centre(args.centre, rules)
    else:
        centre = float(vp.get(p, 'steering.servo_offset'))
    plan = measure_plan(parse_list(args.measure_at), centre, rules) if args.measure_at else None
    return centre, plan, bool(args.backlash_check), None


def run(args, centre, plan, backlash):
    from run_test import RosSession, get_node_params
    from rclpy.node import Node
    from std_msgs.msg import Float64

    p = vp.load()
    rules = vp.get(p, 't2')
    slew = float(rules['slew_per_s']) / RATE_HZ

    class Servo(Node):
        def __init__(self):
            super().__init__('t2_servo_sweep')
            self.pub = self.create_publisher(Float64, '/commands/servo/position', 10)
            self.create_subscription(Float64, '/sensors/servo_position_command', self.on_seen, 10)
            self.lock = threading.Lock()
            self.cmd = None          # nothing published until the checks pass
            self.target = centre
            self.seen = None
            self.last_dir = None     # sign of the last real slew step (approach direction)
            self.running = True
            threading.Thread(target=self.loop, daemon=True).start()

        def on_seen(self, msg):
            self.seen = msg.data

        def loop(self):
            while self.running:
                with self.lock:
                    if self.cmd is not None:
                        step = max(-slew, min(slew, self.target - self.cmd))
                        if abs(step) > 1e-6:
                            self.last_dir = 1 if step > 0 else -1
                        self.cmd += step
                        self.pub.publish(Float64(data=self.cmd))
                time.sleep(1.0 / RATE_HZ)

        def go(self, value, timeout=5.0):
            """Slew to value and wait until the command is there."""
            with self.lock:
                self.target = value
                if self.cmd is None:
                    self.cmd = centre
            t_end = time.monotonic() + timeout
            while time.monotonic() < t_end:
                with self.lock:
                    if abs(self.cmd - value) < 1e-6:
                        return
                time.sleep(0.01)
            raise Abort('servo command did not reach %.3f' % value)

        def approach(self):
            with self.lock:
                return approach_label(self.last_dir)

    with RosSession(Servo) as node:
        try:
            sweep(args, node, p, rules, centre, plan, backlash, get_node_params)
        finally:
            try:
                node.go(centre)
                print('Servo back at centre %.3f.' % centre)
            except Abort as exc:
                print('WARNING: %s' % exc)
            node.running = False
            time.sleep(0.1)


def sweep(args, node, p, rules, centre, plan, backlash, get_node_params):
    time.sleep(1.0)  # discovery
    names = set(node.get_node_names())
    if 'vesc_driver' not in names:
        raise SystemExit('No /vesc_driver: start t2_servo_only.launch.py first.')
    if names & FORBIDDEN_NODES:
        raise SystemExit('T2 needs the servo-only stack; found %s.' % sorted(names & FORBIDDEN_NODES))
    lim = get_node_params(node, 'vesc_driver', ZERO_LIMITS + ['servo_min', 'servo_max'])
    nonzero = {k: lim.get(k) for k in ZERO_LIMITS if lim.get(k) != 0.0}
    if nonzero:
        raise SystemExit('vesc_driver motor limits must all be 0 for T2: %s' % nonzero)
    clip_lo, clip_hi = float(lim['servo_min']), float(lim['servo_max'])
    if not clip_lo < centre < clip_hi:
        raise SystemExit('Centre %.3f is not inside the driver clip %.3f..%.3f.' % (centre, clip_lo, clip_hi))
    servo_pubs = len(node.get_publishers_info_by_topic('/commands/servo/position'))
    motor_pubs = {t: len(node.get_publishers_info_by_topic(t)) for t in (
        '/commands/motor/speed', '/commands/motor/current', '/commands/motor/brake',
        '/commands/motor/duty_cycle', '/commands/motor/position')}
    if servo_pubs != 1 or any(motor_pubs.values()):
        raise SystemExit('Other command sources: servo publishers %d, motor %s' % (servo_pubs, motor_pubs))
    print('vesc_driver: motor limits 0, servo clip %.3f..%.3f. Approved range %.3f..%.3f. Centre %.3f.' % (
        clip_lo, clip_hi, rules['approved_servo_min'], rules['approved_servo_max'], centre))
    if plan is not None:
        print('Measured points (requested -> sweep grid); every 0.02 point still gets the binding prompt:')
        for q in plan:
            moved = '  (nearest grid point)' if abs(q['requested'] - q['grid']) > 1e-6 else ''
            print('  %.3f -> %.3f %s%s' % (q['requested'], q['grid'], q['side'], moved))
        print('  + the last free point of each side (end of travel).')
    if backlash:
        print('Backlash check after both sides: from %.3f up to %.3f, then from %.3f down.' % (
            centre - BACKLASH_SPAN, centre, centre + BACKLASH_SPAN))
    if ask('Motor phase wires disconnected? Type "disconnected":', 120) != 'disconnected':
        raise SystemExit('Not confirmed.')

    if args.resume or args.extend_right:
        out = Path(args.resume or args.extend_right).expanduser()
        with open(out / 'points.csv') as fp:
            reader = csv.DictReader(fp)
            fields = reader.fieldnames
            rows = list(reader)
    else:
        out = vp.evidence_root() / ('%s_t2_servo_sweep' % datetime.now().strftime('%Y%m%d_%H%M%S'))
        out.mkdir(parents=True)
        rows, fields = [], FIELDS
        with open(out / 'points.csv', 'w', newline='') as fp:
            csv.DictWriter(fp, FIELDS).writeheader()
        (out / 'run.json').write_text(json.dumps(dict(
            centre=centre, centre_source='--centre' if args.centre is not None else 'vehicle_params',
            measure_at=plan, backlash_check=backlash, clip=[clip_lo, clip_hi],
            started=datetime.now().isoformat(timespec='seconds')), indent=2))
    print('Results: %s' % out)

    def record(**kw):
        row = dict(wall=time.time(), servo_seen=node.seen, **kw)
        row = {k: row.get(k, '') for k in FIELDS}
        rows.append(row)
        with open(out / 'points.csv', 'a', newline='') as fp:   # older runs keep their own header
            csv.DictWriter(fp, fields, extrasaction='ignore').writerow(row)

    def measure(servo, side, note=''):
        while True:
            node.go(servo)
            appr = node.approach()
            print(SIGN_HELP)
            ans = ask('servo %.3f (approach %s): left_deg right_deg [b = binding]:' % (servo, appr),
                      float(rules['max_hold_s']))
            if ans is None:
                node.go(centre)
                ask('Hold time over, servo at centre. Enter to go back to %.3f:' % servo, 3600)
                continue
            if ans.lower() == 's':
                return
            parts = ans.split()
            try:
                left, right = float(parts[0]), float(parts[1])
            except (IndexError, ValueError):
                print('Type two numbers, e.g. "12.5 9.8", or s / q.')
                continue
            record(kind='measure', side=side, servo=servo, left_deg=left, right_deg=right,
                   binding='yes' if 'b' in parts[2:] else '', note=note, approach=appr)
            return

    if args.extend_right:
        pending = extend_right(node, rules, rows, record, measure, clip_hi)
        summary = extend_summary(rows, out, clip_hi)
        (out / 'extend_right.json').write_text(json.dumps(summary, indent=2))
        if (out / 'fit.json').exists() and not (out / 'fit_before_extend_right.json').exists():
            (out / 'fit_before_extend_right.json').write_text((out / 'fit.json').read_text())
        fit = fit_rows(rows, centre, plan)
        (out / 'fit.json').write_text(json.dumps(fit, indent=2))
        with open(out / 'README.md', 'a') as fp:
            fp.write('\n## Right-side extension (%s)\n\n```\n%s\n```\n' % (
                datetime.now().strftime('%Y-%m-%d %H:%M'), json.dumps(summary, indent=2)))
        print(json.dumps(summary, indent=2))
        print('fit.json: max_right_servo %s, max_right_rad %s' % (
            fit.get('max_right_servo'), fit.get('max_right_rad')))
        if pending is not None:
            hi = min(VESC_SERVO_MAX, round(pending + float(rules['clip_margin']), 3))
            print('\nTo approve %.3f: stop the launch, relaunch with\n'
                  '  ros2 launch ~/f1tenth_uj/tools/real_car_tests/t2_servo_only.launch.py '
                  'servo_min:=%.3f servo_max:=%.3f\nand continue with\n'
                  '  python3 %s --extend-right %s' % (pending, clip_lo, hi, os.path.realpath(__file__), out))
        return

    node.go(centre)
    if not args.resume and (plan is None or plan_targets(plan, 'centre', centre)):
        measure(centre, 'centre', 'centre_start')
    relaunch = sweep_sides(node, rules, centre, rows, record, measure, clip_lo, clip_hi, plan)
    if backlash:
        if relaunch:
            print('Backlash check after the relaunch (--resume), when both sides are done.')
        else:
            backlash_check(node, rules, centre, rows, measure)

    fit = fit_rows(rows, centre, plan)
    (out / 'fit.json').write_text(json.dumps(fit, indent=2))
    lines = ['# T2 servo sweep', '', 'Driver clip %.3f..%.3f; approved %.3f..%.3f; centre %.3f.' % (
        clip_lo, clip_hi, rules['approved_servo_min'], rules['approved_servo_max'], centre), '',
        '```', json.dumps(fit, indent=2), '```']
    if relaunch:
        lines += ['', 'Paused for a wider clip: %.3f..%.3f' % relaunch]
    (out / 'README.md').write_text('\n'.join(lines) + '\n')
    print(json.dumps(fit, indent=2))
    if relaunch:
        print('\nTo approve the next point: stop the launch, then relaunch with\n'
              '  ros2 launch ~/f1tenth_uj/tools/real_car_tests/t2_servo_only.launch.py '
              'servo_min:=%.3f servo_max:=%.3f\nand continue with\n'
              '  python3 %s --resume %s' % (relaunch[0], relaunch[1], os.path.realpath(__file__), out))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--resume', help='results folder of an earlier sweep')
    ap.add_argument('--fit', help='fit an existing results folder (offline)')
    ap.add_argument('--extend-right', metavar='DIR',
                    help='right-side limit extension, appended to an earlier sweep folder')
    ap.add_argument('--centre', type=float, metavar='VALUE',
                    help='sweep from this servo value (inside the approved t2 range) instead of '
                         'vehicle_params steering.servo_offset')
    ap.add_argument('--measure-at', metavar='LIST',
                    help='comma-separated servo values: measure only at the nearest sweep grid points '
                         '(+ each side\'s last free point)')
    ap.add_argument('--backlash-check', action='store_true',
                    help='after both sides: centre approached from centre-0.08 and from centre+0.08')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    if sum(bool(x) for x in (args.resume, args.fit, args.extend_right)) > 1:
        raise SystemExit('Use only one of --resume, --fit, --extend-right.')
    if args.self_test:
        self_test()
        return
    p = vp.load()
    centre, plan, backlash, _ = resolve_options(args, p, vp.get(p, 't2'))
    if args.fit:
        folder = Path(args.fit).expanduser()
        with open(folder / 'points.csv') as fp:
            rows = list(csv.DictReader(fp))
        fit = fit_rows(rows, centre, plan)
        (folder / 'fit.json').write_text(json.dumps(fit, indent=2))
        print(json.dumps(fit, indent=2))
        return
    if not sys.stdin.isatty():
        raise SystemExit('T2 needs an interactive terminal.')
    try:
        run(args, centre, plan, backlash)
    except Abort as exc:
        print('Stopped: %s' % exc)


if __name__ == '__main__':
    main()
