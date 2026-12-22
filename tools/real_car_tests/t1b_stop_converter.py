#!/usr/bin/env python3
"""T1b TEST-ONLY converter: replaces ackermann_to_vesc_node for the stop-method comparison (F-01).

Launched INSTEAD of ackermann_to_vesc (real_car_test.launch.py converter:=t1b), never next to
it, so the mux still sees exactly one /drive subscriber and one /commands/motor/speed publisher.
While /drive asks for speed it does what ackermann_to_vesc does (gain/offset from
config/real_car/vehicle_params.yaml). The only difference is what it sends once the
request is zero or /drive is stale (> 0.2 s):
  speed0    /commands/motor/speed 0              (= ackermann_to_vesc; control run)
  brake     /commands/motor/brake brake_current_a for brake_hold_s, then /commands/motor/current 0
  current0  /commands/motor/current 0            (motor released, coasts)
Brake units are AMPS (vesc_packet.cpp: brake x 1000 -> mA); vesc_driver clips at brake_max
(10.0 in config/real_car/vesc_t1b_erpm4630.yaml). Output at 50 Hz so the VESC never times out
mid-brake. Diagnostics: /t1b_stop_converter/status (JSON). Not an emergency stop.
Parameter servo_offset (default = vehicle_params steering.servo_offset) is a TEST-ONLY override of
the straight-ahead servo value (T4 20 Nov: --ros-args --params-file
config/real_car/t1b_converter_t4_offset0358.yaml); validated against the baseline and T2 driving clip.
Parameters servo_gain_left / servo_gain_right (default = vehicle_params steering.servo_gain) are TEST-ONLY
per-side steering gains (T3 21 Nov: config/real_car/t1b_converter_t3_t2gain.yaml, T2 per-side fit):
servo = offset + (left gain if steer > 0 else right gain) x steer. Validated in SERVO_GAIN_RANGE. The servo
output is clamped to the driving clip SERVO_DRIVE_CLIP (2 Dec, new servo: 0.40-0.98, Moatasem; the per-test VESC yaml clips
again).
Optional parameters steer_table_left / steer_table_right (T3 ground, 22 Nov: config/real_car/t1b_converter_t3_table.yaml)
are TEST-ONLY per-side piecewise-linear steering tables, flat [delta_rad, servo, delta_rad, servo, ...] starting
with (0, servo_offset); left angles >= 0 rising, right angles <= 0 falling, servo monotonic outward and inside
the driving clip. When given (both or neither), they replace the per-side gains; the command is clamped to
the table's end angles. Empty (default) = per-side gains, as before.
Backlash compensation (2 Dec, OFF by default): backlash_gap_servo (0 = off), backlash_k, backlash_reversal_threshold_servo.
The steering direction is tracked in servo units on the uncompensated command u (+1 rising, -1 falling, 0 before the
first move; it flips only after u came back more than the threshold from its extreme), and the output is
u + direction x k x gap / 2, clamped to the driving clip. Stand 2 Dec: straight at 0.72 approached rising (from the
left), 0.65 falling (from the right) -> gap 0.07 around 0.685; the gap to use comes from a ground measurement.

Speed-scheduled brake current (6 Dec, OFF by default): parameter brake_table = flat [v_mps, amps, v_mps, amps, ...]
(speeds rising, amps in (0, BRAKE_TABLE_MAX_A]). Empty / unset (default) = brake_current_a at every stop, as before.
When given, every stop (zero request, stale /drive = mux STOP / KILL / release) brakes with the table value at the
speed COMMANDED just before the stop (linear between rows, the end values outside them; the commanded speed, not a
measured one: the converter subscribes to /drive only), for brake_hold_s. A one-row table [0, A] = a constant A at
every speed (the brake-table floor test at 12 / 15 A, which brake_current_a (<= 10 A) cannot express).
Values above 10 A are clipped by the vesc_driver brake_max (10 in every VESC yaml before 6 Dec): use a yaml with
brake_max >= the table maximum (vesc_teleop_erpm13880_brake15.yaml). 15 A = the VESC firmware ceiling.

  t1b_stop_converter.py --self-test
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import params as vp  # noqa: E402

METHODS = ('speed0', 'brake', 'current0')
BRAKE_MAX_A = 10.0      # never above the T1b yaml brake_max
BRAKE_TABLE_MAX_A = 15.0   # brake_table only (6 Dec): the VESC firmware ceiling; needs a yaml with brake_max >= it
HOLD_MAX_S = 5.0
SERVO_OFFSET_MAX_DELTA = 0.05     # test override at most this far from the baseline offset
SERVO_DRIVE_CLIP = (0.40, 0.98)   # NEW servo 2 Dec (Moatasem): left 0.40 (stop 0.38), right 0.98 (stop); = vehicle_params t2
OLD_SERVO_CLIP = (0.10, 0.68)     # old servo (T2 19 Nov): self-test of the table logic on the old yaml tables only
SERVO_HARD_MIN = 0.40             # never below (Moatasem 2 Dec: left stop 0.38; 0.34 stalls)
BACKLASH_GAP_MAX = 0.10           # servo units (stand 2 Dec: 0.07)
BACKLASH_K_MAX = 1.0
BACKLASH_THRESHOLD_RANGE = (0.001, 0.05)
SERVO_GAIN_RANGE = (-1.2, -0.4)  # test gain override limits (baseline -0.50, T2 fit -0.87 / -1.06)
STEER_TABLE_MAX_RAD = 0.40       # table angles never beyond the mux steer ceiling
STALE_S = 0.2           # same order as the mux COMMAND_TTL (0.22 s)
RATE_HZ = 50.0


def validate(method, brake_a, hold_s):
    if method not in METHODS:
        raise ValueError('method must be one of %s' % (METHODS,))
    if not (math.isfinite(brake_a) and 0.0 < brake_a <= BRAKE_MAX_A):
        raise ValueError('brake_current_a must be in (0, %.1f] A' % BRAKE_MAX_A)
    if not (math.isfinite(hold_s) and 0.0 < hold_s <= HOLD_MAX_S):
        raise ValueError('brake_hold_s must be in (0, %.1f] s' % HOLD_MAX_S)


def validate_servo_offset(offset, baseline, clip=None):
    clip = SERVO_DRIVE_CLIP if clip is None else clip
    if not (math.isfinite(offset) and abs(offset - baseline) <= SERVO_OFFSET_MAX_DELTA + 1e-9
            and clip[0] <= offset <= clip[1]):
        raise ValueError('servo_offset %r must be within %.2f of the baseline %.3f and inside %.2f..%.2f'
                         % (offset, SERVO_OFFSET_MAX_DELTA, baseline, clip[0], clip[1]))


def validate_servo_gain(g):
    if not (math.isfinite(g) and SERVO_GAIN_RANGE[0] <= g <= SERVO_GAIN_RANGE[1]):
        raise ValueError('servo gain %r must be in %.2f..%.2f' % (g, SERVO_GAIN_RANGE[0], SERVO_GAIN_RANGE[1]))


def parse_steer_table(flat, side, offset, clip=None):
    """Flat [delta, servo, ...] -> [(delta, servo)] for side 'left' (delta >= 0, rising; servo falling) or
    'right' (delta <= 0, falling; servo rising). First pair must be (0, offset). Raises ValueError."""
    clip = SERVO_DRIVE_CLIP if clip is None else clip
    vals = [float(v) for v in flat]
    if len(vals) < 4 or len(vals) % 2 or not all(math.isfinite(v) for v in vals):
        raise ValueError('steer_table_%s needs >= 2 finite [delta_rad, servo] pairs, got %r' % (side, flat))
    pts = list(zip(vals[0::2], vals[1::2]))
    if abs(pts[0][0]) > 1e-9 or abs(pts[0][1] - offset) > 1e-6:
        raise ValueError('steer_table_%s must start with (0, servo_offset %.3f), got %r' % (side, offset, pts[0]))
    sgn = 1.0 if side == 'left' else -1.0
    for (d0, s0), (d1, s1) in zip(pts, pts[1:]):
        if not sgn * d1 > sgn * d0:
            raise ValueError('steer_table_%s angles must move outward (%s): %r -> %r' % (side, side, d0, d1))
        if not -sgn * s1 > -sgn * s0:          # left: servo falls; right: servo rises
            raise ValueError('steer_table_%s servo must move outward: %r -> %r' % (side, s0, s1))
    for d, sv in pts:
        if abs(d) > STEER_TABLE_MAX_RAD + 1e-9 or not clip[0] <= sv <= clip[1]:
            raise ValueError('steer_table_%s point (%r, %r) outside |delta| <= %.2f / servo %s'
                             % (side, d, sv, STEER_TABLE_MAX_RAD, clip))
    return pts


def table_servo(table, steer):
    """Piecewise-linear servo for steer on one side's table; steer clamped to the table's end angle."""
    d_end = table[-1][0]
    steer = min(steer, d_end) if d_end > 0 else max(steer, d_end)
    for (d0, s0), (d1, s1) in zip(table, table[1:]):
        if min(d0, d1) <= steer <= max(d0, d1):
            return s0 + (s1 - s0) * (steer - d0) / (d1 - d0)
    return table[-1][1]


def servo_command(offset, gain_left, gain_right, steer, tables=None, clip=None):
    """Servo position for a steering angle (+ = left): per-side table (tables = (left, right)) or per-side
    linear gain, always clamped to the driving clip (None = SERVO_DRIVE_CLIP, read at call time)."""
    clip = SERVO_DRIVE_CLIP if clip is None else clip
    if tables:
        servo = table_servo(tables[0], steer) if steer > 0 else table_servo(tables[1], steer)
    else:
        servo = offset + (gain_left if steer > 0 else gain_right) * steer
    return min(clip[1], max(clip[0], servo))


def validate_backlash(gap, k, threshold):
    if not (math.isfinite(gap) and 0.0 <= gap <= BACKLASH_GAP_MAX):
        raise ValueError('backlash_gap_servo %r must be in 0..%.2f (0 = off)' % (gap, BACKLASH_GAP_MAX))
    if not (math.isfinite(k) and 0.0 <= k <= BACKLASH_K_MAX):
        raise ValueError('backlash_k %r must be in 0..%.1f' % (k, BACKLASH_K_MAX))
    lo, hi = BACKLASH_THRESHOLD_RANGE
    if not (math.isfinite(threshold) and lo <= threshold <= hi):
        raise ValueError('backlash_reversal_threshold_servo %r must be in %.3f..%.3f' % (threshold, lo, hi))


class BacklashComp:
    """Steering backlash compensation (2 Dec, OFF when gap or k is 0). step(u) -> u + dir x k x gap / 2, clamped to
    the clip; dir = direction of the last servo movement larger than threshold (+1 rising, -1 falling, 0 none yet)."""

    def __init__(self, gap, k, threshold, clip=None):
        validate_backlash(gap, k, threshold)
        clip = SERVO_DRIVE_CLIP if clip is None else clip
        self.half, self.threshold, self.clip = k * gap / 2.0, threshold, clip
        self.enabled = self.half > 0.0
        self.dir, self.ref = 0, None

    def step(self, u):
        if not self.enabled:
            return u
        if self.ref is None:
            self.ref = u
        elif self.dir == 0:
            if abs(u - self.ref) > self.threshold:
                self.dir, self.ref = (1 if u > self.ref else -1), u
        elif self.dir * (u - self.ref) > 0:
            self.ref = u                                    # further in the same direction: new extreme
        elif abs(u - self.ref) > self.threshold:
            self.dir, self.ref = -self.dir, u               # reversal
        return min(self.clip[1], max(self.clip[0], u + self.dir * self.half))


def parse_brake_table(flat):
    """flat [v, A, v, A, ...] -> [(v, A)] or None (empty). ValueError: odd length, speeds not rising from >= 0,
    amps outside (0, BRAKE_TABLE_MAX_A], non-finite."""
    flat = [float(x) for x in (flat or [])]
    if not flat:
        return None
    if len(flat) % 2:
        raise ValueError('brake_table needs pairs [v_mps, amps, ...], got %d values' % len(flat))
    rows = list(zip(flat[0::2], flat[1::2]))
    for i, (v, a) in enumerate(rows):
        if not (math.isfinite(v) and math.isfinite(a) and v >= 0.0 and 0.0 < a <= BRAKE_TABLE_MAX_A):
            raise ValueError('brake_table row %d (%r, %r): speed >= 0 and amps in (0, %.0f] needed'
                             % (i, v, a, BRAKE_TABLE_MAX_A))
        if i and v <= rows[i - 1][0]:
            raise ValueError('brake_table speeds must rise, got %r after %r' % (v, rows[i - 1][0]))
    return rows


def brake_from_table(rows, v):
    """linear interpolation of the table at speed v; the end values outside"""
    v = abs(v) if math.isfinite(v) else 0.0
    if v <= rows[0][0]:
        return rows[0][1]
    for (v0, a0), (v1, a1) in zip(rows, rows[1:]):
        if v <= v1:
            return a0 + (a1 - a0) * (v - v0) / (v1 - v0)
    return rows[-1][1]


class StopLogic:
    """Pure output selection. step() -> ('speed'|'brake'|'current', value, phase)."""

    def __init__(self, method, brake_a, hold_s, erpm_gain, erpm_offset, brake_table=None):
        validate(method, brake_a, hold_s)
        self.method, self.brake_a, self.hold_s = method, brake_a, hold_s
        self.gain, self.offset = erpm_gain, erpm_offset
        self.table = parse_brake_table(brake_table)     # None = brake_a at every stop (default)
        self.moving = False
        self.t_zero = None
        self.v_last = 0.0                               # last commanded speed while driving
        self.stop_a = brake_a                           # current of the stop in progress

    def step(self, now, speed, drive_age):
        fresh = drive_age is not None and drive_age < STALE_S
        if fresh and math.isfinite(speed) and speed > 1e-6:
            self.moving, self.t_zero, self.v_last = True, None, speed
            return 'speed', self.gain * speed + self.offset, 'DRIVE'
        if self.moving:  # falling edge (zero request or stale /drive)
            self.moving, self.t_zero = False, now
            self.stop_a = self.brake_a if self.table is None else brake_from_table(self.table, self.v_last)
        if self.method == 'speed0':
            return 'speed', 0.0, 'STOP_SPEED0'
        if self.method == 'brake' and self.t_zero is not None and now - self.t_zero < self.hold_s:
            return 'brake', self.stop_a, 'STOP_BRAKE'
        return 'current', 0.0, 'RELEASED'  # brake after hold, current0, or idle before any motion


def self_test():
    p = vp.load()
    g = float(vp.get(p, 'drivetrain.speed_to_erpm_gain'))
    for bad in (('coast', 5, 2), ('brake', 0, 2), ('brake', 10.5, 2), ('brake', 5, 0), ('brake', 5, 6),
                ('brake', float('nan'), 2)):
        try:
            validate(*bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % (bad,))
    s = StopLogic('brake', 5.0, 2.0, g, 0.0)
    assert s.step(0.0, 0.0, 0.01) == ('current', 0.0, 'RELEASED')        # idle: no brake at start
    assert s.step(0.1, 0.5, 0.01) == ('speed', 0.5 * g, 'DRIVE')
    assert s.step(1.0, 0.0, 0.01) == ('brake', 5.0, 'STOP_BRAKE')        # falling edge
    assert s.step(2.9, 0.0, 0.01) == ('brake', 5.0, 'STOP_BRAKE')
    assert s.step(3.0, 0.0, 0.01) == ('current', 0.0, 'RELEASED')        # hold over
    assert s.step(3.1, 0.5, 0.01)[0] == 'speed'                          # next repeat
    assert s.step(3.2, 0.5, 0.25) == ('brake', 5.0, 'STOP_BRAKE')        # stale /drive = stop
    assert s.step(3.3, float('nan'), 0.01)[0] == 'brake'                 # non-finite = stop
    # 6 Dec brake_table: default (none) = brake_a; table by the commanded speed before the stop; one row = constant
    assert parse_brake_table([]) is None and parse_brake_table(None) is None
    for bad in ([0.5], [0.5, 0.0], [0.5, 15.5], [1.0, 5.0, 0.5, 8.0], [-0.1, 5.0], [0.5, float('nan')]):
        try:
            parse_brake_table(bad)
            raise AssertionError('brake_table accepted %r' % (bad,))
        except ValueError:
            pass
    tab = [0.5, 5.0, 1.0, 8.0, 1.5, 12.0]
    t = StopLogic('brake', 5.0, 2.0, g, 0.0, tab)
    t.step(0.0, 1.0, 0.01)
    assert t.step(0.1, 0.0, 0.01) == ('brake', 8.0, 'STOP_BRAKE')
    t.step(3.0, 1.25, 0.01)
    assert t.step(3.1, 1.25, 0.3) == ('brake', 10.0, 'STOP_BRAKE')     # stale /drive: table at 1.25 m/s
    t.step(6.0, 0.3, 0.01)
    assert t.step(6.1, 0.0, 0.01)[1] == 5.0                             # below the first row: its value
    t.step(9.0, 1.6, 0.01)
    assert t.step(9.1, 0.0, 0.01)[1] == 12.0                            # above the last row: its value
    one = StopLogic('brake', 5.0, 2.0, g, 0.0, [0.0, 15.0])
    one.step(0.0, 0.7, 0.01)
    assert one.step(0.1, 0.0, 0.01) == ('brake', 15.0, 'STOP_BRAKE')
    d = StopLogic('brake', 5.0, 2.0, g, 0.0)
    d.step(0.0, 1.5, 0.01)
    assert d.step(0.1, 0.0, 0.01) == ('brake', 5.0, 'STOP_BRAKE')      # default unchanged at any speed
    c = StopLogic('current0', 5.0, 2.0, g, 0.0)
    c.step(0.0, 0.5, 0.01)
    assert c.step(0.1, 0.0, 0.01) == ('current', 0.0, 'RELEASED')
    z = StopLogic('speed0', 5.0, 2.0, g, 0.0)
    z.step(0.0, 0.5, 0.01)
    assert z.step(0.1, 0.0, 0.01) == ('speed', 0.0, 'STOP_SPEED0')
    assert z.step(0.2, 0.5, None) == ('speed', 0.0, 'STOP_SPEED0')       # never received = stop
    # Table / offset / gain LOGIC on the old servo's yaml tables (centre 0.335, clip 0.10-0.68): same checks as
    # before 2 Dec, with the old clip passed explicitly. The live clip refuses those tables (checked below).
    O = OLD_SERVO_CLIP
    base = 0.335

    def vso(o, b_):
        return validate_servo_offset(o, b_, O)

    def pst(f, sd, o):
        return parse_steer_table(f, sd, o, O)

    def sc(*a_):
        return servo_command(*a_, clip=O)
    for ok in (base, 0.358, base + 0.05, base - 0.05):
        vso(ok, base)
    for bad in (base + 0.051, base - 0.051, float('nan'), float('inf')):
        try:
            vso(bad, base)
        except ValueError:
            continue
        raise AssertionError('servo_offset %r accepted' % bad)
    try:
        vso(0.69, 0.66)       # inside the delta but outside the T2 clip
        raise AssertionError('servo_offset outside the T2 clip accepted')
    except ValueError:
        pass
    for gl in (-0.4, -0.874, -1.2):
        validate_servo_gain(gl)
    for bad in (-0.39, -1.21, 0.5, float('nan')):
        try:
            validate_servo_gain(bad)
        except ValueError:
            continue
        raise AssertionError('servo gain %r accepted' % bad)
    sg = -0.50                                                  # old baseline gain
    assert abs(sc(base, sg, sg, 0.1) - (base + sg * 0.1)) < 1e-12       # baseline: unchanged
    assert sc(base, sg, sg, 0.0) == base
    assert abs(sc(0.335, -0.874, -1.062, 0.26) - 0.10776) < 1e-9        # T3 left 0.26 rad
    assert abs(sc(0.335, -0.874, -1.062, -0.26) - 0.61112) < 1e-9       # T3 right 0.26 rad
    assert sc(0.335, -0.874, -1.062, 0.40) == O[0]        # clamped, never past
    assert sc(0.335, -0.874, -1.062, -0.40) == O[1]
    # T3 ground table (22 Nov): config/real_car/t1b_converter_t3_table.yaml
    import yaml
    tp = yaml.safe_load((vp.CONFIG / 't1b_converter_t3_table.yaml').read_text())['t1b_stop_converter']['ros__parameters']
    tl = pst(tp['steer_table_left'], 'left', 0.335)
    tr = pst(tp['steer_table_right'], 'right', 0.335)
    tab = (tl, tr)
    assert sc(0.335, -0.5, -0.5, 0.0, tab) == 0.335
    assert abs(sc(0.335, -0.5, -0.5, 0.2042, tab) - 0.178) < 1e-9          # left 11.7 deg point
    assert abs(sc(0.335, -0.5, -0.5, -0.1414, tab) - 0.526) < 1e-9         # right 8.1 deg point
    assert abs(sc(0.335, -0.5, -0.5, 0.1021, tab) - (0.335 + (0.178 - 0.335) * 0.5)) < 1e-9  # halfway
    assert abs(sc(0.335, -0.5, -0.5, 0.40, tab) - 0.11) < 1e-9             # clamped: left clip 0.11
    assert abs(sc(0.335, -0.5, -0.5, -0.40, tab) - tr[-1][1]) < 1e-9        # clamped at -0.28
    assert tl[-1][0] == 0.28 and tr[-1][0] == -0.28
    prev = 1.0
    for k in range(1, 300):                                      # monotonic, continuous across the centre
        sv = sc(0.335, -0.5, -0.5, 0.30 - k * 0.002, tab)
        assert sv >= prev - 1e-12 or prev == 1.0, (k, sv, prev)
        prev = sv
    for bad, side in (([0.0, 0.335], 'left'),                                 # one pair only
                      ([0.01, 0.335, 0.2, 0.18], 'left'),                     # does not start at 0
                      ([0.0, 0.330, 0.2, 0.18], 'left'),                      # centre != servo_offset
                      ([0.0, 0.335, 0.2, 0.40], 'left'),                      # left servo must fall
                      ([0.0, 0.335, -0.2, 0.18], 'left'),                     # left angle must be > 0
                      ([0.0, 0.335, 0.2, 0.05], 'left'),                      # below the 0.10 clip
                      ([0.0, 0.335, -0.2, 0.30], 'right'),                    # right servo must rise
                      ([0.0, 0.335, -0.45, 0.60], 'right'),                   # beyond the 0.40 ceiling
                      ([0.0, 0.335, 0.2], 'left'), ([0.0, 0.335, float('nan'), 0.2], 'left')):
        try:
            pst(bad, side, 0.335)
        except ValueError:
            continue
        raise AssertionError('steer table %r (%s) accepted' % (bad, side))
    assert sc(0.335, -0.874, -1.062, 0.26, None) == sc(0.335, -0.874, -1.062, 0.26)  # no table
    # 28 Nov PROVISIONAL teleop table: config/real_car/t1b_converter_teleop_provisional.yaml (linear, centre 0.36)
    pp = yaml.safe_load((vp.CONFIG / 't1b_converter_teleop_provisional.yaml').read_text())['t1b_stop_converter'][
        'ros__parameters']
    po = float(pp['servo_offset'])
    assert po == 0.36
    vso(po, base)                         # within 0.05 of the vehicle_params baseline
    pt = (pst(pp['steer_table_left'], 'left', po), pst(pp['steer_table_right'], 'right', po))
    assert pt == ([(0.0, 0.36), (0.28, 0.10)], [(0.0, 0.36), (-0.28, 0.68)]), pt
    assert sc(po, -0.5, -0.5, 0.0, pt) == 0.36
    assert abs(sc(po, -0.5, -0.5, 0.28, pt) - 0.10) < 1e-12
    assert abs(sc(po, -0.5, -0.5, -0.28, pt) - 0.68) < 1e-12
    assert abs(sc(po, -0.5, -0.5, 0.07, pt) - 0.295) < 1e-9          # linear: 1/4 of the way left
    assert abs(sc(po, -0.5, -0.5, 0.40, pt) - 0.10) < 1e-12          # clamped at the table end
    assert abs(sc(po, -0.5, -0.5, -0.40, pt) - 0.68) < 1e-12
    for bad_off in (0.335,):                                # the table needs its own offset override
        try:
            pst(pp['steer_table_left'], 'left', bad_off)
        except ValueError:
            continue
        raise AssertionError('provisional table accepted with offset %r' % bad_off)
    # 1 Dec table from T2 1 Dec: config/real_car/t1b_converter_teleop_t2_1dec.yaml (linear, centre 0.34, left end 0.25)
    pd = yaml.safe_load((vp.CONFIG / 't1b_converter_teleop_t2_1dec.yaml').read_text())['t1b_stop_converter'][
        'ros__parameters']
    do = float(pd['servo_offset'])
    assert do == 0.34
    vso(do, base)
    dt = (pst(pd['steer_table_left'], 'left', do), pst(pd['steer_table_right'], 'right', do))
    assert dt == ([(0.0, 0.34), (0.25, 0.10)], [(0.0, 0.34), (-0.28, 0.56)]), dt
    assert sc(do, -0.5, -0.5, 0.0, dt) == 0.34
    assert abs(sc(do, -0.5, -0.5, 0.25, dt) - 0.10) < 1e-12
    assert abs(sc(do, -0.5, -0.5, -0.28, dt) - 0.56) < 1e-12
    assert abs(sc(do, -0.5, -0.5, 0.28, dt) - 0.10) < 1e-12           # clamped at the 0.25 left end
    assert abs(sc(do, -0.5, -0.5, -0.14, dt) - 0.45) < 1e-9           # linear halfway right
    try:
        pst(pd['steer_table_left'], 'left', 0.335)
        raise AssertionError('1 Dec table accepted without its 0.34 offset')
    except ValueError:
        pass
    # NEW servo 2 Dec (live values): clip = vehicle_params t2 approved range 0.40-0.98, centre inside
    t2 = p['t2']
    assert SERVO_DRIVE_CLIP == (float(t2['approved_servo_min']), float(t2['approved_servo_max'])), (SERVO_DRIVE_CLIP, t2)
    assert SERVO_DRIVE_CLIP == (0.40, 0.98) and SERVO_DRIVE_CLIP[0] >= SERVO_HARD_MIN == 0.40
    live = float(vp.get(p, 'steering.servo_offset'))
    assert live == 0.685 and SERVO_DRIVE_CLIP[0] < live < SERVO_DRIVE_CLIP[1], live
    validate_servo_offset(live, live)
    for bad in (0.335, 0.39, 0.99):
        try:
            validate_servo_offset(bad, bad)                 # outside the new driving clip
        except ValueError:
            continue
        raise AssertionError('servo_offset %r accepted on the new servo' % bad)
    assert servo_command(live, -1.0, -1.0, 0.40) == SERVO_DRIVE_CLIP[0]      # gain mode clamped at 0.40, never below
    assert servo_command(live, -1.0, -1.0, -0.40) == SERVO_DRIVE_CLIP[1]
    for name, off in (('t1b_converter_t3_table.yaml', 0.335), ('t1b_converter_teleop_provisional.yaml', 0.36),
                      ('t1b_converter_teleop_t2_1dec.yaml', 0.34)):   # old-servo tables: refused on the new servo
        op = yaml.safe_load((vp.CONFIG / name).read_text())['t1b_stop_converter']['ros__parameters']
        for args_ in ((op['steer_table_left'], 'left', off), (op['steer_table_right'], 'right', off)):
            try:
                parse_steer_table(*args_)
            except ValueError:
                continue
            raise AssertionError('old-servo table %s %s accepted on the new servo' % (name, args_[1]))
    # 2 Dec PROVISIONAL table: config/real_car/t1b_converter_teleop_provisional_2dec.yaml (centre 0.685, +/-0.30 rad)
    pn = yaml.safe_load((vp.CONFIG / 't1b_converter_teleop_provisional_2dec.yaml').read_text())['t1b_stop_converter'][
        'ros__parameters']
    no = float(pn['servo_offset'])
    assert no == live
    validate_servo_offset(no, live)
    nt = (parse_steer_table(pn['steer_table_left'], 'left', no), parse_steer_table(pn['steer_table_right'], 'right', no))
    assert nt == ([(0.0, 0.685), (0.30, 0.41)], [(0.0, 0.685), (-0.30, 0.95)]), nt
    assert servo_command(no, -0.5, -0.5, 0.0, nt) == 0.685
    assert abs(servo_command(no, -0.5, -0.5, 0.30, nt) - 0.41) < 1e-12
    assert abs(servo_command(no, -0.5, -0.5, -0.30, nt) - 0.95) < 1e-12
    assert abs(servo_command(no, -0.5, -0.5, 0.40, nt) - 0.41) < 1e-12            # clamped at the table end
    assert abs(servo_command(no, -0.5, -0.5, -0.15, nt) - 0.8175) < 1e-9          # linear halfway right
    assert float(pn['backlash_gap_servo']) == 0.0                                 # compensation OFF in the file
    # 2 Dec T3 table: config/real_car/t1b_converter_teleop_t3_2dec.yaml (ground circles; left end +0.31, right -0.25)
    pt = yaml.safe_load((vp.CONFIG / 't1b_converter_teleop_t3_2dec.yaml').read_text())['t1b_stop_converter'][
        'ros__parameters']
    to = float(pt['servo_offset'])
    assert to == live
    validate_servo_offset(to, live)
    tt = (parse_steer_table(pt['steer_table_left'], 'left', to), parse_steer_table(pt['steer_table_right'], 'right', to))
    assert tt[0][-1] == (0.349, 0.40) and tt[1][-1] == (-0.315, 0.98), tt          # left INTERPOLATED, right measured
    assert tt[0][1:-1] == [(0.220, 0.502), (0.288, 0.456), (0.347, 0.410)], tt      # measured points kept exactly
    assert tt[1][1:-1] == [(-0.190, 0.862), (-0.232, 0.906), (-0.276, 0.950)], tt
    assert servo_command(to, -0.5, -0.5, 0.0, tt) == 0.685
    assert abs(servo_command(to, -0.5, -0.5, 0.288, tt) - 0.456) < 1e-12
    assert abs(servo_command(to, -0.5, -0.5, -0.232, tt) - 0.906) < 1e-12
    assert abs(servo_command(to, -0.5, -0.5, 0.347, tt) - 0.410) < 1e-12          # measured full lock 2 Dec
    assert abs(servo_command(to, -0.5, -0.5, 0.40, tt) - 0.40) < 1e-12             # clamped at the table end
    assert abs(servo_command(to, -0.5, -0.5, -0.40, tt) - 0.98) < 1e-12
    assert abs(servo_command(to, -0.5, -0.5, 0.28, tt) - (0.502 - 0.046 * 0.06 / 0.068)) < 1e-9   # teleop +0.28
    assert abs(servo_command(to, -0.5, -0.5, -0.28, tt) - (0.950 + 0.03 * 0.004 / 0.039)) < 1e-9  # teleop -0.28
    assert abs(servo_command(to, -0.5, -0.5, 0.11, tt) - (0.685 - 0.183 * 0.11 / 0.220)) < 1e-9   # centre..1st pt
    assert float(pt['backlash_gap_servo']) == 0.0
    # Backlash compensation (2 Dec)
    off_ = BacklashComp(0.0, 1.0, 0.005)
    assert not off_.enabled and [off_.step(u) for u in (0.685, 0.5, 0.9)] == [0.685, 0.5, 0.9]   # off: unchanged
    assert not BacklashComp(0.07, 0.0, 0.005).enabled
    for bad in ((-0.01, 1.0, 0.005), (0.11, 1.0, 0.005), (0.07, 1.1, 0.005), (0.07, -0.1, 0.005),
                (0.07, 1.0, 0.0005), (0.07, 1.0, 0.06), (float('nan'), 1.0, 0.005), (0.07, float('inf'), 0.005)):
        try:
            validate_backlash(*bad)
        except ValueError:
            continue
        raise AssertionError('backlash %r accepted' % (bad,))
    bc = BacklashComp(0.07, 1.0, 0.005)
    assert bc.step(0.685) == 0.685 and bc.dir == 0                                # start: no direction yet
    assert bc.step(0.688) == 0.688 and bc.dir == 0                                # within the threshold
    assert abs(bc.step(0.70) - 0.735) < 1e-12 and bc.dir == 1                      # rising: + gap/2
    assert abs(bc.step(0.80) - 0.835) < 1e-12                                     # further: same side
    assert abs(bc.step(0.797) - 0.832) < 1e-12 and bc.dir == 1                     # back < threshold: no flip
    assert abs(bc.step(0.79) - 0.755) < 1e-12 and bc.dir == -1                     # back > threshold: reversal
    assert abs(bc.step(0.685) - 0.65) < 1e-12                                     # falling to the centre = 0.65 (stand)
    assert abs(bc.step(0.70) - 0.735) < 1e-12 and bc.dir == 1                      # rising again
    assert abs(bc.step(0.95) - 0.98) < 1e-12                                      # clamped at the clip, never past
    assert abs(bc.step(0.42) - 0.40) < 1e-12 and bc.dir == -1                      # falling, clamped at 0.40
    assert min(bc.step(u) for u in (0.41, 0.42, 0.41)) >= SERVO_HARD_MIN           # never below 0.40
    half = BacklashComp(0.07, 0.5, 0.005)
    half.step(0.685)
    assert abs(half.step(0.70) - 0.7175) < 1e-12                                  # k scales the offset
    print('PASS: method/limit validation, drive pass-through, brake hold then release, brake_table (6 Dec, default off):')
    print('      table by the commanded speed before the stop, ends held, one row = constant, bad tables refused,')
    print('      current0, speed0, stale and non-finite /drive stop, servo_offset override limits,')
    print('      per-side servo gains (limits, T3 values), output clamp (old-servo logic on 0.10-0.68);')
    print('      steering table (T3 yaml points, interpolation, clamp to +/-0.28, monotonic, 10 bad tables refused);')
    print('      28 Nov provisional teleop table (offset 0.36 allowed, linear to 0.10 / 0.68, clamp, needs its offset);')
    print('      1 Dec T2 table (offset 0.34, left end 0.25 -> 0.10, right -0.28 -> 0.56, clamp, needs its offset).')
    print('      2 Dec NEW servo: clip 0.40-0.98 = vehicle_params t2, floor 0.40, centre 0.685; old-servo')
    print('      tables refused; provisional table +/-0.30 rad -> 0.41 / 0.95; T3 table (measured points incl. full-lock ends')
    print('      left +0.349 -> 0.40 interpolated, right -0.315 -> 0.98, clamp, teleop +/-0.28); backlash compensation (off by default, direction')
    print('      with threshold, k x gap / 2, clamped to the clip, bad parameters refused).')
    print('      No ROS imported.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--self-test', action='store_true')
    args, _ros_args = ap.parse_known_args()
    if args.self_test:
        self_test()
        return

    import rclpy
    from rclpy.node import Node
    from ackermann_msgs.msg import AckermannDriveStamped
    from std_msgs.msg import Float64, String
    from rclpy.parameter import Parameter
    from rclpy.exceptions import ParameterUninitializedException

    p = vp.load()
    gain = float(vp.get(p, 'drivetrain.speed_to_erpm_gain'))
    offset = float(vp.get(p, 'drivetrain.speed_to_erpm_offset'))
    s_gain = float(vp.get(p, 'steering.servo_gain'))
    s_offset = float(vp.get(p, 'steering.servo_offset'))

    class Converter(Node):
        def __init__(self):
            super().__init__('t1b_stop_converter')
            self.declare_parameter('method', 'speed0')
            self.declare_parameter('brake_current_a', 5.0)
            self.declare_parameter('brake_hold_s', 2.0)
            self.declare_parameter('servo_offset', s_offset)
            self.declare_parameter('servo_gain_left', s_gain)
            self.declare_parameter('servo_gain_right', s_gain)
            self.declare_parameter('steer_table_left', Parameter.Type.DOUBLE_ARRAY)    # unset = per-side gains
            self.declare_parameter('steer_table_right', Parameter.Type.DOUBLE_ARRAY)
            self.declare_parameter('brake_table', Parameter.Type.DOUBLE_ARRAY)       # unset = brake_current_a
            self.declare_parameter('backlash_gap_servo', 0.0)                  # 0 = compensation OFF (default)
            self.declare_parameter('backlash_k', 1.0)
            self.declare_parameter('backlash_reversal_threshold_servo', 0.005)
            method = str(self.get_parameter('method').value)
            brake_a = float(self.get_parameter('brake_current_a').value)
            hold_s = float(self.get_parameter('brake_hold_s').value)
            try:
                table = list(self.get_parameter('brake_table').value or [])
            except ParameterUninitializedException:
                table = []
            self.logic = StopLogic(method, brake_a, hold_s, gain, offset, table)  # raises -> node exits
            if self.logic.table:
                self.get_logger().warn('TEST speed-scheduled brake table (v m/s -> A, commanded speed before the stop):'
                                       ' %s. Above 10 A the vesc_driver yaml needs brake_max >= %.1f.' % (
                                           self.logic.table, max(a for _, a in self.logic.table)))
            self.servo_offset = float(self.get_parameter('servo_offset').value)
            validate_servo_offset(self.servo_offset, s_offset)              # raises -> node exits
            if abs(self.servo_offset - s_offset) > 1e-9:
                self.get_logger().warn('TEST servo_offset override %.3f (baseline %.3f in vehicle_params.yaml)'
                                       % (self.servo_offset, s_offset))
            self.gain_left = float(self.get_parameter('servo_gain_left').value)
            self.gain_right = float(self.get_parameter('servo_gain_right').value)
            for g in (self.gain_left, self.gain_right):
                validate_servo_gain(g)                                       # raises -> node exits
            if abs(self.gain_left - s_gain) > 1e-9 or abs(self.gain_right - s_gain) > 1e-9:
                self.get_logger().warn('TEST servo gains left %.3f / right %.3f (baseline %.3f in vehicle_params.yaml)'
                                       % (self.gain_left, self.gain_right, s_gain))
            raw = {}
            for side in ('left', 'right'):
                try:
                    raw[side] = list(self.get_parameter('steer_table_%s' % side).value or [])
                except ParameterUninitializedException:
                    raw[side] = []
            if bool(raw['left']) != bool(raw['right']):
                raise ValueError('steer_table_left and steer_table_right must be given together')
            self.tables = None
            if raw['left']:
                self.tables = (parse_steer_table(raw['left'], 'left', self.servo_offset),     # raises -> node exits
                               parse_steer_table(raw['right'], 'right', self.servo_offset))
                self.get_logger().warn('TEST steering TABLE (gains unused): left %s | right %s' % (
                    self.tables[0], self.tables[1]))
            self.backlash = BacklashComp(float(self.get_parameter('backlash_gap_servo').value),      # raises -> exits
                                         float(self.get_parameter('backlash_k').value),
                                         float(self.get_parameter('backlash_reversal_threshold_servo').value))
            if self.backlash.enabled:
                self.get_logger().warn('TEST backlash compensation ON: +/- %.4f servo (k x gap / 2), reversal '
                                       'threshold %.4f' % (self.backlash.half, self.backlash.threshold))
            self.speed_pub = self.create_publisher(Float64, '/commands/motor/speed', 10)
            self.brake_pub = self.create_publisher(Float64, '/commands/motor/brake', 10)
            self.current_pub = self.create_publisher(Float64, '/commands/motor/current', 10)
            self.servo_pub = self.create_publisher(Float64, '/commands/servo/position', 10)
            self.status_pub = self.create_publisher(String, '/t1b_stop_converter/status', 10)
            self.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, 10)
            self.speed, self.steer, self.drive_at = 0.0, 0.0, None
            self.create_timer(1.0 / RATE_HZ, self.tick)
            self.get_logger().warn('T1b TEST CONVERTER: method=%s brake=%.1f A hold=%.1f s. '
                                   'Replaces ackermann_to_vesc. Not an emergency stop.' % (method, brake_a, hold_s))

        def on_drive(self, msg):
            self.speed = float(msg.drive.speed)
            self.steer = float(msg.drive.steering_angle)
            self.drive_at = time.monotonic()

        def tick(self):
            now = time.monotonic()
            age = None if self.drive_at is None else now - self.drive_at
            kind, value, phase = self.logic.step(now, self.speed, age)
            pub = {'speed': self.speed_pub, 'brake': self.brake_pub, 'current': self.current_pub}[kind]
            pub.publish(Float64(data=float(value)))
            steer = self.steer if (age is not None and age < STALE_S and math.isfinite(self.steer)) else 0.0
            servo_raw = servo_command(self.servo_offset, self.gain_left, self.gain_right, steer, self.tables)
            servo = self.backlash.step(servo_raw)
            self.servo_pub.publish(Float64(data=servo))
            self.status_pub.publish(String(data=json.dumps(dict(
                method=self.logic.method, phase=phase, out=kind, value=round(value, 3),
                speed_in=round(self.speed, 4), drive_age_s=None if age is None else round(age, 3),
                servo=round(servo, 4), servo_offset=self.servo_offset, servo_gain_left=self.gain_left,
                servo_gain_right=self.gain_right, steer_mode='table' if self.tables else 'gain',
                steer_limits=[self.tables[1][-1][0], self.tables[0][-1][0]] if self.tables else None,
                servo_raw=round(servo_raw, 4), backlash_dir=self.backlash.dir,
                backlash_half=round(self.backlash.half, 4),
                brake_table=self.logic.table, v_before_stop=round(self.logic.v_last, 3)),
                separators=(',', ':'))))

    rclpy.init()
    node = Converter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best effort, like ackermann_to_vesc: release the motor on exit. Not a safe stop.
        try:
            for _ in range(5):
                node.current_pub.publish(Float64(data=0.0))
                time.sleep(0.01)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
