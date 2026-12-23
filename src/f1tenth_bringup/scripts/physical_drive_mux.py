#!/usr/bin/env python3
"""F1TENTH physical vehicle command mux (ROS 2).

This program CAN publish to the REAL /drive actuator chain. It is not an E-stop,
not a replacement for independent hardware motor cutoff or VESC firmware limits.

Start DISARMED. MANUAL uses joystick button 5. AUTO uses a separately
supervised /control/auto_hold Bool heartbeat (no RC remote required); loss of
hold latches STOP. A ROS hold is NOT a physical motor cutoff or emergency stop.
AUTO remains separately disabled unless explicitly configured at launch.

Only this node should publish to /drive. Other publishers to /drive and the VESC
motor topic are detected and inhibit *this* node, but cannot be physically
prevented without an external safety-rated command arbiter.
"""
import argparse
import json
import math
import time
from physical_path_guard import (swept_path_guard, speed_dependent_travel, LOOKAHEAD_TRAVEL_M, UNKNOWN_END_M,
                                 SPEED_TRAVEL_ZONE_EXTRA_M, SPEED_TRAVEL_DECEL_MPS2, GUARD_IMPLS, load_cpp_guard,
                                 GUARD_LENGTH_MODES, GUARD_PATH_SOURCES, PLAN_MAX_AGE_S, load_brake_table,
                                 brake_table_length, plan_to_current, plan_trajectory)
from physical_stop_evidence import make_snapshot, save_snapshot

MAX_SPEED = 0.35
MAX_STEER = 0.10
# Per-test caps (parameters max_speed_mps / max_steer_rad) can never exceed these.
# 2 Dec (Moatasem, real-car tests; for Zaid's review): optional PER-SIDE steering caps max_steer_left_rad /
# max_steer_right_rad (magnitudes, same ceiling). Default -1 = not set = max_steer_rad on that side, so every launch
# without them behaves exactly as before. The steering clamp is [-right, +left] (+ = left).
# 13 Dec (Moatasem, FOR ZAID'S REVIEW): 2.0 (was 1.5) for the AUTO race at 2.0 m/s with the PP speed profile and 15 A
# brakes (tools/real_car_tests/session.sh race 2.0 --profile only; every other AUTO speed keeps its own cap).
# 17 Dec (Moatasem, approved, FOR ZAID'S REVIEW): 3.0 for race 2.5 / 3.0 --profile at 15 A (session.sh), each behind
# the auto_supervisor 15 A floor brake gate at that speed.
MAX_SPEED_CEILING = 3.0
# 6 Dec (Moatasem, PS4 floor brake tests at 2.0 / 2.5 m/s; FOR ZAID'S REVIEW): with safety_mode teleop ONLY (PS4
# runner, R1 deadman; that mode refuses enable_autonomous_actuation) max_speed_mps may go up to
# TELEOP_MAX_SPEED_CEILING. safety_mode autonomy (every AUTO / MANUAL keyboard run) keeps MAX_SPEED_CEILING (2.0).
# 17 Dec (Moatasem, approved, FOR ZAID'S REVIEW): 3.0 (was 2.5) for the PS4 floor brake test at 3.0 m/s, 15 A.
TELEOP_MAX_SPEED_CEILING = 3.0
MAX_STEER_CEILING = 0.40
COMMAND_TTL = 0.22
JOY_TTL = 0.20
SCAN_TTL = 0.22
ODOM_TTL = 0.30
MAP_TTL = 8.0
AUTO_HOLD_TTL = 0.20  # supervised input, NOT a safety-rated physical switch
MANUAL_LOW_VISIBILITY_FLOOR = 0.10  # manual_allow_reduced_visibility only (was 0.35); standard MANUAL stays 0.75
# safety_mode (start-up parameter; approved by Moatasem 28 Nov for PS4 manual driving by line of sight):
#   'autonomy' (DEFAULT): every gate exactly as before.
#   'teleop': the MANUAL front-visibility gate and the 0.80 m front-obstacle gate do NOT stop or latch; they are
#     still computed and published as WARN fields (teleop_warn*). Kept: arming handshake, /drive and
#     /commands/motor/speed ownership check, speed / steering caps, /joy deadman + JOY_TTL, plus a mux-side PS4
#     check (stale-input stop): /ps4/joy arrival and header stamp younger than TELEOP_JOY_TTL, raw R1 held,
#     exactly one /ps4/joy publisher. Arms only on the PS4 runner's TELEOP_MANUAL_REQUEST (a plain MANUAL, e.g.
#     the keyboard runner, is refused); AUTO is refused; refuses to start with enable_autonomous_actuation.
SAFETY_MODES = ('autonomy', 'teleop')
DEFAULT_SAFETY_MODE = 'autonomy'
TELEOP_MANUAL_REQUEST = 'MANUAL_PS4'
TELEOP_JOY_TTL = 0.25
# auto_low_visibility_test (3 Dec, Moatasem, for Zaid's review; start-up parameter, default false = unchanged):
#   AUTO only. Two swept-path verdicts that come from NO-RETURN rays crossing the swept body, not from a return,
#   do NOT stop: SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE and SWEEP_INSUFFICIENT_MEASURED_COVERAGE. They are logged (WARN once
#   per change) and published in /control/status (auto_low_visibility_waived). Unchanged: a measured return in the
#   swept path (MEASURED_OBSTACLE_IN_SWEPT_PATH), no measured return on any path ray (NO_MEASURED_FORWARD_RANGES,
#   checked here as well because the guard reports coverage first when nothing was measured), bad scan geometry /
#   sector / too few rays / compute deadline, stale scan, the auto_hold deadman, command / odom / map freshness, caps,
#   actuator ownership and operator STOP (KILL). Refused at start-up unless safety_mode is autonomy and
#   max_speed_mps <= the cap (auto_low_visibility_max_speed_mps, default 0.30).
# auto_low_visibility_max_speed_mps (5 Dec, Moatasem, for Zaid's review; start-up parameter): that cap. Default 0.30
#   = unchanged; any value outside (0, 2.00] is refused at start-up, with or without the mode (hard ceiling 0.70 on
#   5 Dec, Moatasem; raised to 1.50 = MAX_SPEED_CEILING on 6 Dec for the 1.0 / 1.5 m/s steps, and to 2.00 on 13 Dec for
#   race 2.0, FOR ZAID'S REVIEW; each speed only behind a measured floor brake test at that speed and brake current
#   (auto_supervisor.py gate)). Default unchanged. 17 Dec (Moatasem, approved, FOR ZAID'S REVIEW): 3.00 for race 2.5 / 3.0.
AUTO_LOW_VISIBILITY_MAX_SPEED = 0.30
AUTO_LOW_VISIBILITY_MAX_SPEED_CEILING = 3.00
AUTO_LOW_VISIBILITY_WAIVABLE = ('SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE', 'SWEEP_INSUFFICIENT_MEASURED_COVERAGE')
# guard_speed_dependent (6 Dec, Moatasem overnight, FOR ZAID'S REVIEW; start-up parameter, default false = unchanged):
#   the AUTO swept-path guard checks travel = physical_path_guard.speed_dependent_travel(requested speed)
#   (max(0.80, v x 0.10 + v^2 / 2.0 + 0.15): 0.80 m up to ~1.0 m/s, 1.43 m at 1.5 m/s) instead of the fixed 0.80 m,
#   and the unknown-ray zone ends at travel + 0.40 (1.20 m by default). Needed above ~1.0 m/s, where the measured stop
#   no longer fits inside 0.80 m.
# guard_decel_mps2 (13 Dec, Moatasem, FOR ZAID'S REVIEW; start-up parameter, default 1.0 = unchanged): the deceleration
#   speed_dependent_travel uses (v x 0.10 + v^2 / (2 x decel) + 0.15). 1.0 = the 5 A brake. Only with
#   guard_speed_dependent true (refused otherwise unless 1.0); range [1.0, 5.0]. session.sh passes 2.2 for the 15 A race
#   at 2.0 m/s only (12 Dec 15 A floor stops: smallest decel 2.64 m/s^2 / 1.2): travel 1.26 m at 2.0 m/s instead of 2.35.
GUARD_DECEL_RANGE = (1.0, 5.0)
# guard_impl (14 Dec, Moatasem, FOR ZAID'S REVIEW; start-up parameter, default python = unchanged): cpp = the per-ray
#   matrix of swept_path_guard in C++ (src/control/f1tenth_guard_cpp, bit-identical farthest / hit; 0 mismatches on
#   every scan of 4 runs at 7 speeds). The mux refuses to start when cpp is asked and the library cannot be loaded.
#   Every verdict, margin, the compute deadline (GUARD_DEADLINE_MS) and the report are unchanged. swept_path.cpu_ms (thread CPU time of the
#   guard call, time.thread_time) is reported next to compute_ms (wall), report only.
# forward_on_arrival (14 Dec, Moatasem, FOR ZAID'S REVIEW; start-up parameter, default false = unchanged): an
#   /exploration/drive arrival runs the same tick() at once (at most 50 per second, ARRIVAL_TICK_MIN_S apart), so a
#   driver command reaches /drive without waiting up to 50 ms for the 20 Hz timer (median ~25 ms). The timer keeps
#   running; every check of tick() runs on each extra tick exactly as on a timer tick.
ARRIVAL_TICK_MIN_S = 0.02
# guard_length_mode (17 Dec G1, Moatasem, FOR ZAID'S REVIEW; start-up parameter, default fixed = unchanged): brake_table
#   = the AUTO swept-path travel is the brake-table length physical_path_guard.brake_table_length (v x 0.10 + d_brake(v)
#   + 0.15 m past the bumper, >= 0.20 m, never below the length at 0.5 m/s = G3 start / re-arm), v = max(commanded,
#   measured /odom_vesc_observe speed), d_brake from guard_brake_table (yaml) at guard_brake_current_a; it replaces
#   the fixed 0.80 m and guard_speed_dependent / guard_decel_mps2 (those are then unused, logged). Refuses to start
#   without a readable table holding rows for that current. The unknown-ray zone ends at max(1.20, length + 0.40).
#   Status swept_path: length_m, length_mode, length_extrapolated (speed above the highest measured row),
#   length_speed_mps, v_meas_mps.
# guard_path_source (17 Dec G2, same review; default arc = unchanged): plan = the same body + margin swept along
#   /pure_pursuit/plan (nav_msgs/Path, base_link at the pose stamp, published by Pure Pursuit only) for the G1 length,
#   moved to the current base_link by speed x age on the commanded arc. Falls back to the arc (status path_source says
#   which and why) when the plan is older than 0.15 s (stamp or arrival), empty, not in base_link, shorter than the
#   length, or absent (FTG / wall follower publish no plan: always arc). Needs guard_length_mode brake_table.
GUARD_SPEED_TTL = 0.30
WHEELBASE_M_MUX = 0.260   # = physical_path_guard.WHEELBASE_M (self-test corridor steer only)
GUARD_DEADLINE_MS = 50.0   # 23 Dec 15:10 (Moatasem): was 40. Wall time of one guard call; above it the tick fails closed
#   (SWEEP_COMPUTE_DEADLINE_EXCEEDED). 23 Dec G3b / G3 / G3c: 3 stops at 40.2-42.2 ms with the guard computing only 8-10 ms
#   (cpu_ms): the thread waited for the CPU (MPC, AMCL, EKF, bag at 3.0 m/s). 50 ms = one 20 Hz mux tick; the scan is 30 Hz.


def validate_guard_length(mode, source, table_path, current_a):
    """Start-up only: -> (mode, source, table or None); ValueError on any bad combination"""
    m, src = str(mode), str(source)
    if m not in GUARD_LENGTH_MODES:
        raise ValueError('guard_length_mode must be fixed or brake_table, got %r' % (mode,))
    if src not in GUARD_PATH_SOURCES:
        raise ValueError('guard_path_source must be arc or plan, got %r' % (source,))
    if src == 'plan' and m != 'brake_table':
        raise ValueError('guard_path_source plan needs guard_length_mode brake_table')
    if m == 'fixed':
        return m, src, None
    if not str(table_path):
        raise ValueError('guard_length_mode brake_table needs guard_brake_table (config/real_car/brake_table.yaml)')
    table = load_brake_table(str(table_path))
    a = float(current_a)
    if a not in table:
        raise ValueError('guard_brake_table %s has no rows for guard_brake_current_a %.1f A (has %s)'
                         % (table_path, a, sorted(table)))
    return m, src, table


def guard_call(mode, source, table, current_a, cmd_speed, cmd_steer, v_meas, plan, speed_dependent, decel):
    """-> (keyword arguments of swept_path_guard, status fields). mode fixed: today's arguments exactly
    (guard_travel_args). plan = None or (px, py, stamp age s, arrival age s, frame_id)."""
    if mode == 'fixed':
        return guard_travel_args(speed_dependent, cmd_speed, decel), {}
    L = brake_table_length(table, current_a, cmd_speed, v_meas)
    kw = {'lookahead_travel_m': L['length_m'],
          'unknown_end_m': max(UNKNOWN_END_M, L['length_m'] + SPEED_TRAVEL_ZONE_EXTRA_M)}
    st = {'length_m': round(L['length_m'], 4), 'length_mode': 'brake_table',
          'length_extrapolated': L['extrapolated'], 'length_speed_mps': round(L['speed_used_mps'], 4),
          'v_meas_mps': None if v_meas is None else round(v_meas, 4), 'path_source': 'arc'}
    if source != 'plan':
        return kw, st
    why = None
    if plan is None:
        why = 'NO_PLAN'
    else:
        px, py, age, arrival_age, frame = plan
        if frame != 'base_link':
            why = 'PLAN_FRAME_%s' % frame
        elif len(px) < 2:
            why = 'PLAN_EMPTY'
        elif not (-0.05 <= age <= PLAN_MAX_AGE_S) or arrival_age > PLAN_MAX_AGE_S:
            why = 'PLAN_STALE(%.3f s)' % max(age, arrival_age)
        else:
            qx, qy = plan_to_current(px, py, max(0.0, age), max(cmd_speed, v_meas or 0.0), cmd_steer)
            traj = plan_trajectory(qx, qy, L['length_m'])
            if traj is None:
                why = 'PLAN_SHORTER_THAN_LENGTH'
            else:
                kw['trajectory'] = traj
                st['path_source'] = 'plan'
                st['plan_age_s'] = round(age, 3)
    if why:
        st['path_source'] = 'arc_fallback:' + why
    return kw, st


def validate_guard_impl(impl):
    """Start-up only: python (default) or cpp; cpp loads the library now (RuntimeError = refuse to start)"""
    i = str(impl)
    if i not in GUARD_IMPLS:
        raise ValueError('guard_impl must be python or cpp, got %r' % (impl,))
    if i == 'cpp':
        load_cpp_guard()
    return i


def arrival_tick_due(now, last, min_s=ARRIVAL_TICK_MIN_S):
    """forward_on_arrival rate limit: a tick on arrival only if the last arrival tick is >= min_s ago"""
    return last is None or now - last >= min_s


def validate_guard_decel(decel, speed_dependent):
    """Start-up only: guard_decel_mps2 finite in [1.0, 5.0]; a value other than the default needs guard_speed_dependent"""
    d = float(decel)
    if not (math.isfinite(d) and GUARD_DECEL_RANGE[0] <= d <= GUARD_DECEL_RANGE[1]):
        raise ValueError('guard_decel_mps2 must be in [%.1f, %.1f], got %r' % (GUARD_DECEL_RANGE[0], GUARD_DECEL_RANGE[1],
                                                                           decel))
    if abs(d - SPEED_TRAVEL_DECEL_MPS2) > 1e-9 and not speed_dependent:
        raise ValueError('guard_decel_mps2 %.2f needs guard_speed_dependent:=true' % d)
    return d


def guard_travel_args(speed_dependent, speed, decel_mps2=SPEED_TRAVEL_DECEL_MPS2):
    """-> keyword arguments of swept_path_guard: {} (default, unchanged) or the speed-dependent travel and zone
    (13 Dec: decel_mps2 = guard_decel_mps2, default 1.0 = unchanged)"""
    if not speed_dependent:
        return {}
    travel = speed_dependent_travel(speed, decel_mps2=decel_mps2)
    return {'lookahead_travel_m': travel,
            'unknown_end_m': max(UNKNOWN_END_M, travel + SPEED_TRAVEL_ZONE_EXTRA_M)}


def evaluate_request(mode, allow_real, allow_auto, deadman, deadman_fresh,
                     cmd, cmd_fresh, scan_ok, odom_fresh, map_fresh,
                     max_speed=MAX_SPEED, max_steer=MAX_STEER,
                     max_steer_left=None, max_steer_right=None):
    """Pure deterministic gate; returns speed, angle, explanation. Steering clamp [-right, +left]; a side
    not given uses max_steer."""
    if not allow_real:
        return 0.0, 0.0, 'REAL_ACTUATION_DISABLED'
    if mode not in ('MANUAL_ACTIVE', 'AUTO_ACTIVE'):
        return 0.0, 0.0, 'DISARMED_OR_READY'
    if mode == 'AUTO_ACTIVE' and not allow_auto:
        return 0.0, 0.0, 'AUTONOMY_LOCKED'
    if not deadman or not deadman_fresh:
        return 0.0, 0.0, 'JOYSTICK_DEADMAN_RELEASED_OR_STALE'
    if cmd is None or not cmd_fresh:
        return 0.0, 0.0, 'DRIVE_REQUEST_STALE'
    speed, steer = cmd
    if not (math.isfinite(speed) and math.isfinite(steer)):
        return 0.0, 0.0, 'NONFINITE_DRIVE_REQUEST'
    if speed < -1e-6:  # no reverse in first physical implementation
        return 0.0, 0.0, 'REVERSE_UNCALIBRATED'
    if not scan_ok:
        return 0.0, 0.0, 'FRONT_SCAN_NOT_CLEAR'
    if mode == 'AUTO_ACTIVE' and (not odom_fresh or not map_fresh):
        return 0.0, 0.0, 'AUTO_LOCALIZATION_OR_MAP_STALE'
    if speed <= 1e-5:
        return 0.0, 0.0, 'ZERO_REQUEST'
    # Clamp all requests to the commissioning speed and steering range (per side, + = left).
    left = max_steer if max_steer_left is None else max_steer_left
    right = max_steer if max_steer_right is None else max_steer_right
    return min(speed, max_speed), max(-right, min(left, steer)), 'PASS'


def validate_caps(max_speed, max_steer, safety_mode='autonomy'):
    """Per-test caps: finite, > 0 and never above the hard ceilings (speed: TELEOP_MAX_SPEED_CEILING only in
    safety_mode teleop, else MAX_SPEED_CEILING)."""
    ceil = TELEOP_MAX_SPEED_CEILING if safety_mode == 'teleop' else MAX_SPEED_CEILING
    if not (math.isfinite(max_speed) and 0. < max_speed <= ceil):
        raise ValueError('max_speed_mps must be in (0, %.2f] (safety_mode %s)' % (ceil, safety_mode))
    if not (math.isfinite(max_steer) and 0. < max_steer <= MAX_STEER_CEILING):
        raise ValueError('max_steer_rad must be in (0, %.2f]' % MAX_STEER_CEILING)
    return max_speed, max_steer


def validate_side_caps(max_steer, left, right):
    """Per-side steering caps: < 0 (default -1) = not set = max_steer; else finite, > 0, <= the ceiling.
    -> (left, right)."""
    out = []
    for name, value in (('max_steer_left_rad', left), ('max_steer_right_rad', right)):
        if math.isfinite(value) and value < 0.:
            out.append(max_steer)
        elif math.isfinite(value) and 0. < value <= MAX_STEER_CEILING:
            out.append(value)
        else:
            raise ValueError('%s must be in (0, %.2f], or -1 for max_steer_rad' % (name, MAX_STEER_CEILING))
    return tuple(out)


def front_evidence(scan, min_fraction=0.75, stop_m=0.80):
    """Finite-only front measurements; no-return never means empty space."""
    if scan is None or len(scan.ranges) < 100:
        return False, 'NO_SCAN', 0.0, None
    inc = float(scan.angle_increment)
    if not math.isfinite(inc) or inc <= 0:
        return False, 'INVALID_SCAN_GEOMETRY', 0.0, None
    samples = []
    for i, raw in enumerate(scan.ranges):
        if abs(float(scan.angle_min) + i * inc) <= math.radians(20.0):
            samples.append(float(raw))
    if len(samples) < 40:
        return False, 'NO_FRONT_SECTOR', 0.0, None
    finite = [
        d for d in samples if (
            math.isfinite(d) and
            float(scan.range_min) < d <= float(scan.range_max)
        )
    ]
    fraction = len(finite)/len(samples)
    nearest = min(finite) if finite else None
    if fraction < min_fraction:
        return False, 'FRONT_UNKNOWN', fraction, nearest
    if nearest is None or nearest < stop_m:
        return False, 'OBSTACLE_NEAR', fraction, nearest
    return True, 'FRONT_MEASURED', fraction, nearest


def validate_safety_mode(mode, allow_auto):
    """Start-up only. 'autonomy' (default, every gate) or 'teleop' (PS4 manual, see SAFETY_MODES above)."""
    m = str(mode).strip().lower()
    if m not in SAFETY_MODES:
        raise ValueError('safety_mode must be one of %s, got %r' % (SAFETY_MODES, mode))
    if m == 'teleop' and allow_auto:
        raise ValueError('safety_mode teleop refuses enable_autonomous_actuation=true')
    return m


def validate_auto_low_visibility_cap(cap):
    """Start-up only: auto_low_visibility_max_speed_mps must be in (0, 2.00] (13 Dec; was 1.50); default 0.30."""
    cap = float(cap)
    if not (math.isfinite(cap) and 0. < cap <= AUTO_LOW_VISIBILITY_MAX_SPEED_CEILING):
        raise ValueError('auto_low_visibility_max_speed_mps must be in (0, %.2f], got %r'
                         % (AUTO_LOW_VISIBILITY_MAX_SPEED_CEILING, cap))
    return cap


def validate_auto_low_visibility(enabled, safety_mode, max_speed, cap=AUTO_LOW_VISIBILITY_MAX_SPEED):
    """Start-up only: auto_low_visibility_test needs safety_mode autonomy and max_speed_mps <= cap (default 0.30,
    never above 2.00, 13 Dec)."""
    cap = validate_auto_low_visibility_cap(cap)
    if not enabled:
        return False
    if safety_mode != 'autonomy':
        raise ValueError('auto_low_visibility_test needs safety_mode autonomy, got %r' % safety_mode)
    if not (math.isfinite(max_speed) and max_speed <= cap):
        raise ValueError('auto_low_visibility_test refuses max_speed_mps %r > %.2f (auto_low_visibility_max_speed_mps)'
                         % (max_speed, cap))
    return True


def auto_path_gate(path, low_visibility):
    """AUTO swept-path verdict fed to evaluate_request -> (ready, waived guard reason or None, effective reason).
    Default (low_visibility False): exactly path['ready']. With auto_low_visibility_test only the two unknown-ray
    reasons are waived, and only when no return was measured in the path and some return was measured on a path ray."""
    reason = path.get('reason')
    if path.get('ready'):
        return True, None, reason
    if not low_visibility or reason not in AUTO_LOW_VISIBILITY_WAIVABLE:
        return False, None, reason
    if path.get('blocking_return_count') != 0:       # the guard reports this first anyway; fail closed if missing
        return False, None, 'MEASURED_OBSTACLE_IN_SWEPT_PATH'
    if path.get('nearest_measured_m') is None:
        return False, None, 'NO_MEASURED_FORWARD_RANGES'
    return True, reason, 'AUTO_LOW_VISIBILITY_WAIVED_' + reason


def manual_scan_gate(safety_mode, scan_ok):
    """MANUAL front gate fed to evaluate_request: autonomy = the LiDAR verdict (unchanged); teleop = never a stop
    (the verdict is published as a warning by front_warnings instead)."""
    return True if safety_mode == 'teleop' else scan_ok


def front_warnings(scan_reason, fraction, nearest, min_fraction, stop_m=.80):
    """teleop: both MANUAL front gates evaluated independently, as warnings only."""
    unknown = (scan_reason in ('NO_SCAN', 'INVALID_SCAN_GEOMETRY', 'NO_FRONT_SECTOR')
               or fraction < min_fraction)
    near = nearest is not None and nearest < stop_m
    warn = '+'.join(w for w, on in (('FRONT_UNKNOWN', unknown), ('OBSTACLE_NEAR', near)) if on)
    return {'front_unknown': unknown, 'obstacle_near': near, 'warn': warn or None}


def ps4_joy_problem(now, arrival, stamp_age, buttons, deadman_index, ttl=TELEOP_JOY_TTL):
    """teleop stale-input check on /ps4/joy: None = fresh. stamp_age = ROS now - header.stamp (None = no stamp)."""
    if arrival is None:
        return 'PS4_JOY_MISSING'
    if not 0 <= now - arrival < ttl:
        return 'PS4_JOY_STALE(%.2f s)' % (now - arrival)
    if stamp_age is None:
        return 'PS4_JOY_NO_STAMP'
    if not -ttl < stamp_age < ttl:
        return 'PS4_JOY_STAMP_OLD(%.2f s)' % stamp_age
    if buttons is None or len(buttons) <= deadman_index:
        return 'PS4_JOY_TOO_FEW_BUTTONS'
    return None


def teleop_mode_request(m, safety_mode, ps4_problem, ps4_deadman_held, ps4_publishers):
    """Mode request pre-check -> (mode to process, rejection or None). autonomy: no change at all
    (TELEOP_MANUAL_REQUEST then falls through to REJECT_INVALID_MODE). teleop: only the PS4 runner's request arms."""
    if safety_mode != 'teleop' or m == 'STOP':
        return m, None
    if m == 'AUTO':
        return m, 'REJECT_AUTO_IN_TELEOP_SAFETY_MODE'
    if m == 'MANUAL':
        return m, 'REJECT_TELEOP_SAFETY_MODE_NEEDS_PS4_RUNNER'
    if m != TELEOP_MANUAL_REQUEST:
        return m, None
    if ps4_publishers != 1:
        return m, 'REJECT_PS4_JOY_PUBLISHERS(%s)' % ps4_publishers
    if ps4_problem:
        return m, 'REJECT_' + ps4_problem
    if ps4_deadman_held:
        return m, 'REJECT_PS4_DEADMAN_HELD'
    return 'MANUAL', None


def self_test_safety_mode():
    assert DEFAULT_SAFETY_MODE == 'autonomy'
    assert validate_safety_mode(DEFAULT_SAFETY_MODE, False) == 'autonomy'
    assert validate_safety_mode(' Teleop ', False) == 'teleop'
    for bad, auto in (('manual', False), ('', False), ('teleop', True)):
        try:
            validate_safety_mode(bad, auto)
        except ValueError:
            continue
        raise AssertionError('safety_mode %r (auto %s) accepted' % (bad, auto))

    class Scan:
        angle_min = -math.pi
        angle_increment = 2*math.pi/1440
        range_min = 0.0
        range_max = 100.0
        ranges = [2.0]*1440
    corridor, near = Scan(), Scan()
    corridor.ranges = [float('inf')]*1440          # far end out of range: FRONT_UNKNOWN
    near.ranges = [0.5]*1440                         # obstacle at 0.5 m: OBSTACLE_NEAR
    for s, why in ((corridor, 'FRONT_UNKNOWN'), (near, 'OBSTACLE_NEAR')):
        ok, reason, frac, nearest = front_evidence(s, .75, .80)
        assert not ok and reason == why
        # autonomy: unchanged gate -> FRONT_SCAN_NOT_CLEAR, which the tick latches (LATCH_STOP_...)
        r = evaluate_request('MANUAL_ACTIVE', True, False, True, True, (.3, 0), True,
                             manual_scan_gate('autonomy', ok), True, True, max_speed=.3, max_steer=.28)
        assert r == (0.0, 0.0, 'FRONT_SCAN_NOT_CLEAR'), r
        # teleop: no stop, the same verdict as a warning
        r = evaluate_request('MANUAL_ACTIVE', True, False, True, True, (.3, .1), True,
                             manual_scan_gate('teleop', ok), True, True, max_speed=.3, max_steer=.28)
        assert r == (.3, .1, 'PASS'), r
        w = front_warnings(reason, frac, nearest, .75)
        assert w['warn'] == why and w['front_unknown'] == (why == 'FRONT_UNKNOWN'), w
    w = front_warnings('FRONT_UNKNOWN', .17, .55, .75)         # both at once (front_evidence reports only one)
    assert w == {'front_unknown': True, 'obstacle_near': True, 'warn': 'FRONT_UNKNOWN+OBSTACLE_NEAR'}, w
    assert front_warnings('NO_SCAN', 0., None, .75)['front_unknown']
    assert front_warnings('FRONT_MEASURED', .9, 2.0, .75)['warn'] is None
    # teleop keeps the deadman, the command TTL and the caps
    assert evaluate_request('MANUAL_ACTIVE', True, False, False, True, (.3, 0), True,
                            manual_scan_gate('teleop', False), True, True)[2] == 'JOYSTICK_DEADMAN_RELEASED_OR_STALE'
    assert evaluate_request('MANUAL_ACTIVE', True, False, True, True, (.3, 0), False,
                            manual_scan_gate('teleop', False), True, True)[2] == 'DRIVE_REQUEST_STALE'
    assert evaluate_request('MANUAL_ACTIVE', True, False, True, True, (2.0, .5), True,
                            manual_scan_gate('teleop', False), True, True,
                            max_speed=1.5, max_steer=.28) == (1.5, .28, 'PASS')
    # stale-input stop on /ps4/joy: no new message, old stamp, no stamp
    b = [0]*5 + [1] + [0]*7
    assert ps4_joy_problem(10.0, 9.80, 0.01, b, 5) is None
    assert ps4_joy_problem(10.0, None, None, None, 5) == 'PS4_JOY_MISSING'
    assert ps4_joy_problem(10.0, 9.75, 0.01, b, 5).startswith('PS4_JOY_STALE')
    assert ps4_joy_problem(10.0, 9.99, 0.25, b, 5).startswith('PS4_JOY_STAMP_OLD')
    assert ps4_joy_problem(10.0, 9.99, -0.30, b, 5).startswith('PS4_JOY_STAMP_OLD')
    assert ps4_joy_problem(10.0, 9.99, None, b, 5) == 'PS4_JOY_NO_STAMP'
    assert ps4_joy_problem(10.0, 9.99, 0.01, [1]*4, 5) == 'PS4_JOY_TOO_FEW_BUTTONS'
    # arming: keyboard runner (plain MANUAL) refused in teleop; autonomy unchanged
    assert teleop_mode_request('MANUAL', 'teleop', None, False, 1) == (
        'MANUAL', 'REJECT_TELEOP_SAFETY_MODE_NEEDS_PS4_RUNNER')
    assert teleop_mode_request('MANUAL_PS4', 'teleop', None, False, 1) == ('MANUAL', None)
    assert teleop_mode_request('MANUAL_PS4', 'teleop', 'PS4_JOY_STALE(0.30 s)', False, 1)[1].startswith(
        'REJECT_PS4_JOY_STALE')
    assert teleop_mode_request('MANUAL_PS4', 'teleop', None, True, 1)[1] == 'REJECT_PS4_DEADMAN_HELD'
    assert teleop_mode_request('MANUAL_PS4', 'teleop', None, False, 2)[1] == 'REJECT_PS4_JOY_PUBLISHERS(2)'
    assert teleop_mode_request('AUTO', 'teleop', None, False, 1)[1] == 'REJECT_AUTO_IN_TELEOP_SAFETY_MODE'
    assert teleop_mode_request('STOP', 'teleop', 'PS4_JOY_MISSING', True, 0) == ('STOP', None)
    for m in ('MANUAL', 'AUTO', 'STOP', 'MANUAL_PS4'):
        assert teleop_mode_request(m, 'autonomy', 'PS4_JOY_MISSING', True, 0) == (m, None)
    print('PASS: safety_mode default autonomy (bad value / teleop + AUTO refused); autonomy still stops on')
    print('      FRONT_UNKNOWN and OBSTACLE_NEAR; teleop does not, publishes both as warnings; teleop keeps')
    print('      deadman, command TTL, caps; /ps4/joy stale / old stamp / no stamp; keyboard MANUAL refused in')
    print('      teleop, PS4 request accepted only fresh + R1 released + 1 publisher; AUTO refused in teleop.')


def self_test_auto_low_visibility():
    # start-up: off always accepted; on only with safety_mode autonomy and max_speed_mps <= 0.30
    assert validate_auto_low_visibility(False, 'teleop', 1.5) is False
    assert validate_auto_low_visibility(True, 'autonomy', .30) is True
    assert validate_auto_low_visibility(True, 'autonomy', .15) is True
    for mode, speed in (('autonomy', .31), ('autonomy', .35), ('autonomy', 1.0), ('autonomy', float('nan')),
                        ('teleop', .30)):
        try:
            validate_auto_low_visibility(True, mode, speed)
        except ValueError:
            continue
        raise AssertionError('auto_low_visibility_test accepted with %s / %r m/s' % (mode, speed))
    # cap parameter (5 Dec): default 0.30 unchanged; 0.5 / 0.7 only when the cap is given; ceiling 1.50 (6 Dec)
    for speed in (.5, .7, .71, 1.0, 1.5):
        try:
            validate_auto_low_visibility(True, 'autonomy', speed)
        except ValueError:
            continue
        raise AssertionError('default cap accepted %r m/s' % speed)
    assert validate_auto_low_visibility(True, 'autonomy', .5, .5) is True
    assert validate_auto_low_visibility(True, 'autonomy', .7, .7) is True
    assert validate_auto_low_visibility(True, 'autonomy', .3, .7) is True
    assert validate_auto_low_visibility(False, 'autonomy', 1.0, .7) is False
    assert validate_auto_low_visibility(True, 'autonomy', 1.0, 1.0) is True           # 6 Dec: up to the 1.50 ceiling
    assert validate_auto_low_visibility(True, 'autonomy', 1.5, 1.5) is True
    assert validate_auto_low_visibility(True, 'autonomy', 2.0, 2.0) is True           # 13 Dec: up to the 2.00 ceiling
    assert validate_auto_low_visibility(True, 'autonomy', 2.5, 2.5) is True           # 17 Dec: up to the 3.00 ceiling
    assert validate_auto_low_visibility(True, 'autonomy', 3.0, 3.0) is True
    for speed, cap in ((.71, .7), (.7, .5), (.51, .5), (1.01, 1.0), (1.5, 1.0), (.3, 3.01), (3.1, 3.1), (2.0, 1.5),
                       (.3, 0.),
                       (.3, -.3), (.3, float('nan')), (.3, float('inf'))):
        try:
            validate_auto_low_visibility(True, 'autonomy', speed, cap)
        except ValueError:
            continue
        raise AssertionError('accepted max_speed %r with cap %r' % (speed, cap))
    for cap in (3.01, 0., float('nan')):                 # a bad cap is refused even with the mode off
        try:
            validate_auto_low_visibility(False, 'autonomy', .3, cap)
        except ValueError:
            continue
        raise AssertionError('mode off accepted cap %r' % cap)
    try:
        validate_auto_low_visibility(True, 'teleop', .5, .7)
    except ValueError:
        pass
    else:
        raise AssertionError('teleop accepted with cap 0.7')

    class Scan:
        angle_min = -math.pi
        angle_increment = 2*math.pi/1440
        range_min = 0.05
        range_max = 30.0

        def __init__(self, ranges):
            self.ranges = ranges

    def deg(i):
        return math.degrees(Scan.angle_min + i*Scan.angle_increment)
    inf = float('inf')
    hall = [3.0]*1440                                    # returns 3 m all round (outside the 0.8 m swept path)
    gap = [inf if -20. <= deg(i) <= -14. else r for i, r in enumerate(hall)]          # 171417 start mark: 6 deg
    dark = [inf if abs(deg(i)) <= 40. else (1.2 if abs(deg(i)) <= 110. else inf)      # front no return, walls
            for i in range(1440)]                                                     # 1.2 m at the sides
    obstacle = [.5 if 0. <= deg(i) <= 3. else r for i, r in enumerate(gap)]           # + a box 0.5 m ahead
    nothing = [inf]*1440                                 # no return anywhere ahead
    want = {'gap': 'SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE', 'dark': 'SWEEP_INSUFFICIENT_MEASURED_COVERAGE',
            'obstacle': 'MEASURED_OBSTACLE_IN_SWEPT_PATH', 'nothing': 'SWEEP_INSUFFICIENT_MEASURED_COVERAGE',
            'hall': 'SWEEP_PRECONDITION_PASS_NOT_SAFETY_CERTIFIED'}
    scenes = dict(gap=gap, dark=dark, obstacle=obstacle, nothing=nothing, hall=hall)
    paths = {k: swept_path_guard(Scan(v), .3, 0.) for k, v in scenes.items()}
    for k, p in paths.items():
        assert p['reason'] == want[k], (k, p['reason'])
    assert paths['nothing']['nearest_measured_m'] is None and paths['dark']['nearest_measured_m'] is not None

    def auto(path, lowvis, hold=True, hold_fresh=True, cmd=(.3, .5), cmd_fresh=True, odom=True, map_=True):
        ready = auto_path_gate(path, lowvis)[0]
        return evaluate_request('AUTO_ACTIVE', True, True, hold, hold_fresh, cmd, cmd_fresh, ready, odom, map_,
                                max_speed=.30, max_steer=.28, max_steer_left=.349, max_steer_right=.315)
    # default (off): every unknown verdict stops exactly as before; on: the two unknown-ray verdicts pass
    for k in ('gap', 'dark'):
        assert auto(paths[k], False) == (0., 0., 'FRONT_SCAN_NOT_CLEAR'), k
        assert auto_path_gate(paths[k], True) == (True, want[k], 'AUTO_LOW_VISIBILITY_WAIVED_' + want[k]), k
        assert auto(paths[k], True) == (.3, .349, 'PASS'), k                 # caps still clamp (left 0.349)
        assert auto(paths[k], True, cmd=(1.0, -.5)) == (.3, -.315, 'PASS'), k
    # still stops with the mode on: measured obstacle, nothing measured, bad scan, deadline, no fresh scan
    assert auto_path_gate(paths['obstacle'], True) == (False, None, 'MEASURED_OBSTACLE_IN_SWEPT_PATH')
    assert auto_path_gate(paths['nothing'], True) == (False, None, 'NO_MEASURED_FORWARD_RANGES')
    # 6 Dec guard_speed_dependent: off = the default call; on = longer travel only above ~1 m/s; a wall at 1.1 m
    # ahead of the rear axle at 1.5 m (the default swept body reaches 1.185 m) passes the default guard at 1.5 m/s
    # but stops the speed-dependent one (1.43 m travel)
    assert guard_travel_args(False, 1.5) == {}
    g07 = guard_travel_args(True, 0.7)
    assert g07['lookahead_travel_m'] == LOOKAHEAD_TRAVEL_M and abs(g07['unknown_end_m'] - UNKNOWN_END_M) < 1e-9, g07
    g15 = guard_travel_args(True, 1.5)
    assert abs(g15['lookahead_travel_m'] - (1.5 * .1 + 1.5 ** 2 / 2. + .15)) < 1e-9, g15
    assert abs(g15['unknown_end_m'] - g15['lookahead_travel_m'] - .4) < 1e-9
    assert abs(speed_dependent_travel(1.0) - LOOKAHEAD_TRAVEL_M) < 1e-9
    wall = [3.0] * 1440
    for i in range(1440):
        a = -math.pi + 2*math.pi/1440*i
        if abs(a) < math.radians(60):
            wall[i] = (1.5 - .215) / math.cos(a)
    d = swept_path_guard(Scan(wall), 1.5, 0.)
    sd = swept_path_guard(Scan(wall), 1.5, 0., **g15)
    assert d['ready'], d['reason']
    assert sd['reason'] == 'MEASURED_OBSTACLE_IN_SWEPT_PATH', sd['reason']
    a3, b3 = swept_path_guard(Scan(wall), .3, 0., **guard_travel_args(True, .3)), swept_path_guard(Scan(wall), .3, 0.)
    assert (a3['ready'], a3['reason'], a3['nearest_obstacle_m']) == (b3['ready'], b3['reason'], b3['nearest_obstacle_m'])
    bad = swept_path_guard(Scan([3.0]*500), .3, 0.)
    assert bad['reason'] == 'BAD_SCAN_GEOMETRY' and auto_path_gate(bad, True)[0] is False
    for p in (paths['obstacle'], paths['nothing'], bad,
              {'ready': False, 'reason': 'SWEEP_COMPUTE_DEADLINE_EXCEEDED'},
              {'ready': False, 'reason': 'NO_FRESH_SCAN_OR_AUTO_PROPOSAL'},
              {'ready': False, 'reason': 'SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE'}):       # fields missing: fail closed
        assert auto(p, True) == (0., 0., 'FRONT_SCAN_NOT_CLEAR'), p.get('reason')
    # measured obstacle under any steering the driver could pick
    for st in (-.315, -.1, 0., .1, .349):
        p = swept_path_guard(Scan(obstacle), .3, st)
        if p['reason'] == 'MEASURED_OBSTACLE_IN_SWEPT_PATH':
            assert auto_path_gate(p, True)[0] is False
    # the mode changes nothing else: hold released / stale, stale command, odom / map stale, no AUTO at launch
    g = paths['gap']
    assert auto(g, True, hold=False)[2] == 'JOYSTICK_DEADMAN_RELEASED_OR_STALE'
    assert auto(g, True, hold_fresh=False)[2] == 'JOYSTICK_DEADMAN_RELEASED_OR_STALE'
    assert auto(g, True, cmd_fresh=False)[2] == 'DRIVE_REQUEST_STALE'
    assert auto(g, True, odom=False)[2] == 'AUTO_LOCALIZATION_OR_MAP_STALE'
    assert auto(g, True, map_=False)[2] == 'AUTO_LOCALIZATION_OR_MAP_STALE'
    assert evaluate_request('AUTO_ACTIVE', True, False, True, True, (.3, 0), True,
                            auto_path_gate(g, True)[0], True, True)[2] == 'AUTONOMY_LOCKED'
    assert evaluate_request('STOP', True, True, True, True, (.3, 0), True,
                            auto_path_gate(g, True)[0], True, True)[2] == 'DISARMED_OR_READY'
    assert auto_path_gate(paths['hall'], True) == auto_path_gate(paths['hall'], False) == (
        True, None, 'SWEEP_PRECONDITION_PASS_NOT_SAFETY_CERTIFIED')
    print('PASS: auto_low_visibility_test default off (unknown gap / low coverage still FRONT_SCAN_NOT_CLEAR); on:')
    print('      only SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE / SWEEP_INSUFFICIENT_MEASURED_COVERAGE pass (caps clamp); a')
    print('      measured obstacle, nothing measured, bad scan, deadline, no fresh scan, hold released / stale, stale')
    print('      command / odom / map, AUTO locked, STOP still stop; refused with teleop or max_speed_mps > 0.30.')
    print('PASS: auto_low_visibility_max_speed_mps default 0.30 (0.5 / 0.7 refused); 0.5 / 0.7 accepted only with')
    print('      the cap given (0.7 at cap 0.7, 1.0 / 1.5 / 2.0 / 2.5 / 3.0 at their cap); above the cap refused; cap outside (0, 3.00]')
    print('      refused, also with the mode off (17 Dec ceiling 3.00; 2.00 13 Dec; 1.50 on 6 Dec, 0.70 on 5 Dec).')
    print('PASS: guard_speed_dependent (6 Dec, default off = the 0.80 m guard): travel max(0.80, v 0.1 + v^2/2 + 0.15),')
    print('      identical result <= 1.0 m/s, a wall 1.5 m ahead stops it at 1.5 m/s and passes the default guard.')
    # 13 Dec guard_decel_mps2: default 1.0 = the same arguments as before; 2.2 -> 1.26 m at 2.0 m/s (2.35 at 1.0)
    for v in (.3, .7, 1.0, 1.5, 2.0):
        assert guard_travel_args(True, v) == guard_travel_args(True, v, 1.0) == guard_travel_args(True, v, SPEED_TRAVEL_DECEL_MPS2)
    assert abs(guard_travel_args(True, 2.0)['lookahead_travel_m'] - 2.35) < 1e-9
    g22 = guard_travel_args(True, 2.0, 2.2)
    assert abs(g22['lookahead_travel_m'] - (0.2 + 4.0 / 4.4 + 0.15)) < 1e-9, g22
    assert abs(g22['unknown_end_m'] - (g22['lookahead_travel_m'] + .4)) < 1e-9
    assert guard_travel_args(True, 1.0, 2.2)['lookahead_travel_m'] == LOOKAHEAD_TRAVEL_M      # floor 0.80 kept
    assert guard_travel_args(False, 2.0, 2.2) == {}
    assert validate_guard_decel(1.0, False) == 1.0 and validate_guard_decel(2.2, True) == 2.2
    for bad in ((2.2, False), (0.9, True), (5.1, True), (float('nan'), True), (float('inf'), True)):
        try:
            validate_guard_decel(*bad)
            raise AssertionError('guard_decel_mps2 accepted %r' % (bad,))
        except ValueError:
            pass
    # a wall 1.9 m ahead of the rear axle: the swept body reaches 0.385 + travel = 2.735 m with decel 1.0 (blocks at
    # 2.0 m/s) and 1.644 m with 2.2 (passes)
    wall2 = [3.0] * 1440
    for i in range(1440):
        a = -math.pi + 2*math.pi/1440*i
        if abs(a) < math.radians(60):
            wall2[i] = (1.9 - .215) / math.cos(a)
    assert swept_path_guard(Scan(wall2), 2.0, 0., **guard_travel_args(True, 2.0))['reason'] == \
        'MEASURED_OBSTACLE_IN_SWEPT_PATH'
    assert swept_path_guard(Scan(wall2), 2.0, 0., **g22)['reason'] != 'MEASURED_OBSTACLE_IN_SWEPT_PATH'
    print('PASS: guard_decel_mps2 (13 Dec, default 1.0 = identical arguments at 0.3-2.0 m/s): 2.2 -> travel 1.26 m at')
    print('      2.0 m/s (2.35 m with 1.0), floor 0.80 kept; a wall 1.9 m ahead blocks at 2.0 m/s with 1.0, passes with')
    print('      2.2; outside [1.0, 5.0] / nan / not 1.0 without guard_speed_dependent refused.')


def self_test_guard_impl():
    """14 Dec: guard_impl / forward_on_arrival start-up checks; python vs cpp identical on the self-test scenes at
    every steer / speed (when the library is built; reported otherwise)"""
    assert validate_guard_impl('python') == 'python'
    for bad in ('', 'CPP', 'numpy', None):
        try:
            validate_guard_impl(bad)
        except ValueError:
            continue
        raise AssertionError('guard_impl accepted %r' % (bad,))
    assert arrival_tick_due(1.0, None) and not arrival_tick_due(1.019, 1.0) and arrival_tick_due(1.02, 1.0)
    try:
        validate_guard_impl('cpp')
        have = True
    except RuntimeError as exc:
        have, why = False, str(exc)
    if not have:
        print('PASS: guard_impl python / cpp validated, forward_on_arrival 50/s limit; cpp library NOT built here '
              '(%s): guard_impl:=cpp would refuse to start (as required)' % why[:120])
        return
    inf, n = float('inf'), 1440
    deg = lambda i: math.degrees(-math.pi + i*2*math.pi/n)

    class Scan:
        angle_min, angle_increment, range_min, range_max = -math.pi, 2*math.pi/n, 0.0, 100.0

        def __init__(self, r):
            self.ranges = r
    hall = [3.0 if abs(deg(i)) <= 60. else 1.0 for i in range(n)]
    scenes = dict(hall=hall, wall=[1.1]*n, nothing=[inf]*n, near=[.3 if abs(deg(i)) < 5 else 2.0 for i in range(n)],
                  gap=[inf if 5. <= deg(i) <= 9. else 2.0 for i in range(n)],
                  mixed=[(float('nan') if i % 17 == 0 else (0.0 if i % 23 == 0 else 1.0 + (i % 7) * .3))
                         for i in range(n)])
    cases = 0
    for name, r in scenes.items():
        for st in (-.49, -.315, -.1, 0., .1, .349, .49):
            for v in (0., 1.0, 2.0, 3.0):
                kw = guard_travel_args(v > 0, v, 2.2 if v > 0 else 1.0) if v > 0 else {}
                a = swept_path_guard(Scan(r), v, st, **kw)
                b = swept_path_guard(Scan(r), v, st, impl='cpp', **kw)
                assert a == b, (name, st, v, a.get('reason'), b.get('reason'))
                cases += 1
    print('PASS: guard_impl (14 Dec, default python): cpp == python (whole result dict) on %d scene / steer / speed '
          'cases; bad impl refused; forward_on_arrival at most one arrival tick per 20 ms.' % cases)


def self_test_guard_length():
    """17 Dec G1-G3 / G5: guard_length_mode / guard_path_source start-up checks, fixed = today's arguments, brake-table
    lengths, the plan fallback rules, plan vs arc, and the 0.50 m gap rule (S3 corridors)"""
    import os
    import tempfile
    from types import SimpleNamespace
    # 17 Dec: the v x 0.10 + d_brake + 0.15 rule on its own table (the 16 Dec rows, = brake_table.yaml d_brake_rows);
    # length_is_total on the repo brake_table.yaml (installed copy: a self-contained table with the same rows)
    table_yaml = os.path.join(tempfile.mkdtemp(), 'brake_table.yaml')
    with open(table_yaml, 'w') as f:
        f.write('rows:\n' + ''.join('  - {current_a: %g, speed_mps: %g, d_brake_m: %g}\n' % r for r in (
            (5, 1.5, 0.45), (5, 1.5, 0.58), (15, 2.0, 0.42), (15, 2.0, 0.55), (15, 2.5, 0.57), (15, 2.5, 0.70))))
    total_yaml = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'config', 'real_car',
                              'brake_table.yaml')
    if not os.path.isfile(total_yaml):
        total_yaml = os.path.join(os.path.dirname(table_yaml), 'brake_table_total.yaml')
        with open(total_yaml, 'w') as f:
            f.write('length_is_total: true\nrows:\n' + ''.join(
                '  - {current_a: %g, speed_mps: %g, length_m: %g}\n' % r for r in (
                    (5, 1.0, 0.5), (5, 1.5, 0.5), (15, 1.0, 0.5), (15, 1.5, 0.5), (15, 2.0, 0.85), (15, 2.5, 1.1),
                    (15, 3.0, 1.5))))
    assert validate_guard_length('fixed', 'arc', '', 5.0) == ('fixed', 'arc', None)
    for bad in (('fast', 'arc', '', 5), ('fixed', 'map', '', 5), ('fixed', 'plan', table_yaml, 5),
                ('brake_table', 'arc', '', 5), ('brake_table', 'arc', '/nonexistent.yaml', 5),
                ('brake_table', 'arc', table_yaml, 8.0)):
        try:
            validate_guard_length(*bad)
        except (ValueError, OSError):
            continue
        raise AssertionError('guard length accepted %r' % (bad,))
    _, _, tab = validate_guard_length('brake_table', 'plan', table_yaml, 15.0)
    # fixed: exactly today's arguments, no extra status, whatever the plan / measured speed
    for sd, dec in ((False, 1.0), (True, 1.0), (True, 2.2)):
        for v in (0.0, 0.3, 1.0, 1.5, 2.0):
            kw, st = guard_call('fixed', 'arc', None, 5.0, v, 0.1, 2.5, ([0, 1], [0, 0], 0.0, 0.0, 'base_link'), sd, dec)
            assert kw == guard_travel_args(sd, v, dec) and st == {}
    # lengths (G5): 5 A {1.5: 0.58}, 15 A {2.0: 0.55, 2.5: 0.70}
    want = {}
    for a in (5.0, 15.0):
        for v in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
            kw, st = guard_call('brake_table', 'arc', tab, a, v, 0.0, None, None, True, 2.2)
            want[(a, v)] = (st['length_m'], st['length_extrapolated'])
            rows = tab[a]
            if v <= rows[0][0]:
                d = rows[0][1] * (v / rows[0][0]) ** 2
            elif v > rows[-1][0]:
                d = rows[-1][1] * (v / rows[-1][0]) ** 2
            else:
                d = 0.55 + (0.70 - 0.55) * (v - 2.0) / 0.5 if a == 15.0 else rows[0][1]
            assert abs(st['length_m'] - max(0.2, 0.1 * v + d + 0.15)) < 1e-4, (a, v, st)
            assert st['length_extrapolated'] == (v > rows[-1][0] + 1e-9)
            assert kw['unknown_end_m'] == max(UNKNOWN_END_M, kw['lookahead_travel_m'] + SPEED_TRAVEL_ZONE_EXTRA_M)
    # 17 Dec length_is_total: the row value is the total length (no v x 0.10, no 0.15 m), >= 0.20 m, v^2 outside
    _, _, tt = validate_guard_length('brake_table', 'plan', total_yaml, 15.0)
    assert tt.length_is_total and not tab.length_is_total
    total_want = {}
    for a, v, L, ext in ((5.0, 0.5, 0.20, False), (5.0, 1.0, 0.50, False), (5.0, 1.5, 0.50, False),
                         (5.0, 2.0, 0.50 * (2.0 / 1.5) ** 2, True), (15.0, 0.5, 0.20, False), (15.0, 0.7, 0.245, False),
                         (15.0, 1.0, 0.50, False), (15.0, 1.5, 0.50, False), (15.0, 1.75, 0.675, False),
                         (15.0, 2.0, 0.85, False), (15.0, 2.5, 1.10, False), (15.0, 3.0, 1.50, False)):   # 23 Dec 17:10 = 22 Dec
        kw, st = guard_call('brake_table', 'arc', tt, a, v, 0.0, None, None, True, 2.2)
        assert abs(st['length_m'] - L) < 1e-4 and st['length_extrapolated'] == ext, (a, v, st)
        assert abs(kw['lookahead_travel_m'] - L) < 1e-9, (a, v, kw)
        total_want[(a, v)] = (st['length_m'], ext)
    assert guard_call('brake_table', 'arc', tt, 15.0, 0.0, 0.0, None, None, False, 1.0)[1]['length_m'] == 0.2   # G3
    bad_yaml = os.path.join(os.path.dirname(table_yaml), 'bad.yaml')
    for txt in ('length_is_total: true\nrows:\n  - {current_a: 5, speed_mps: 1.0, d_brake_m: 0.5}\n',
                'length_is_total: yes please\nrows:\n  - {current_a: 5, speed_mps: 1.0, length_m: 0.5}\n'):
        with open(bad_yaml, 'w') as f:
            f.write(txt)
        try:
            validate_guard_length('brake_table', 'arc', bad_yaml, 5.0)
            raise AssertionError('brake table accepted: %r' % txt)
        except ValueError:
            pass
    # G3 start / re-arm: standing (commanded 0, measured 0 / none) = the 0.5 m/s length; measured speed counts
    assert guard_call('brake_table', 'arc', tab, 5.0, 0.0, 0.0, None, None, False, 1.0)[1]['length_m'] == want[(5.0, 0.5)][0]
    assert guard_call('brake_table', 'arc', tab, 15.0, 1.0, 0.0, 2.0, None, False, 1.0)[1]['length_m'] == want[(15.0, 2.0)][0]
    # plan fallback rules
    px = [0.02 * i for i in range(150)]
    py = [0.05] * 150
    for plan, why in ((None, 'NO_PLAN'), ((px, py, 0.20, 0.01, 'base_link'), 'PLAN_STALE'),
                      ((px, py, 0.05, 0.20, 'base_link'), 'PLAN_STALE'), ((px, py, 0.05, 0.01, 'map'), 'PLAN_FRAME_map'),
                      (([0.0], [0.0], 0.05, 0.01, 'base_link'), 'PLAN_EMPTY'),
                      ((px[:20], py[:20], 0.05, 0.01, 'base_link'), 'PLAN_SHORTER_THAN_LENGTH')):
        kw, st = guard_call('brake_table', 'plan', tab, 5.0, 1.0, 0.0, 1.0, plan, False, 1.0)
        assert 'trajectory' not in kw and st['path_source'].startswith('arc_fallback:' + why), (why, st)
    kw, st = guard_call('brake_table', 'plan', tab, 5.0, 1.0, 0.0, 1.0, (px, py, 0.05, 0.01, 'base_link'), False, 1.0)
    assert st['path_source'] == 'plan' and kw['trajectory'][0].tolist() == [0.0, 0.0, 0.0]
    assert abs(kw['trajectory'][1][0] - (0.0 - 1.0 * 0.05)) < 1e-9 and abs(kw['trajectory'][1][1] - 0.05) < 1e-9
    kw2, st2 = guard_call('brake_table', 'arc', tab, 5.0, 1.0, 0.0, 1.0, (px, py, 0.05, 0.01, 'base_link'), False, 1.0)
    assert 'trajectory' not in kw2 and st2['path_source'] == 'arc'

    class Scan:
        def __init__(self, ranges):
            self.angle_min, self.angle_increment, self.range_min, self.range_max = -math.pi, 2 * math.pi / 1440, .05, 25.
            self.ranges = ranges

    def scene(segs):
        out = []
        for i in range(1440):
            a = -math.pi + i * 2 * math.pi / 1440
            dx, dy, best = math.cos(a), math.sin(a), float('inf')
            for (x0, y0, x1, y1) in segs:
                ex, ey = x1 - x0, y1 - y0
                den = dx * ey - dy * ex
                if abs(den) < 1e-12:
                    continue
                t = (x0 * ey - y0 * ex) / den
                u = (x0 * dy - y0 * dx) / den
                if t > 0 and 0 <= u <= 1:
                    best = min(best, t)
            out.append(best)
        return Scan(out)
    lx = 0.215
    # plan vs arc: an obstacle straight ahead 0.9 m from the lidar, the plan bends left away from it: the arc (steer 0)
    # stops, the plan passes; an obstacle on the plan's left bend and a straight arc: the plan stops
    obst = scene([(0.6, -0.15, 0.6, 0.0)])
    bend = [(1.0 * math.sin(t), 1.0 - 1.0 * math.cos(t)) for t in [i * 0.02 for i in range(150)]]
    plan = ([q[0] for q in bend], [q[1] for q in bend], 0.0, 0.0, 'base_link')
    kw, st = guard_call('brake_table', 'arc', tab, 5.0, 1.0, 0.0, 1.0, None, False, 1.0)
    assert swept_path_guard(obst, 1.0, 0.0, **kw)['reason'] == 'MEASURED_OBSTACLE_IN_SWEPT_PATH'
    kw, st = guard_call('brake_table', 'plan', tab, 5.0, 1.0, 0.0, 1.0, plan, False, 1.0)
    assert st['path_source'] == 'plan' and swept_path_guard(obst, 1.0, 0.0, **kw)['blocking_return_count'] == 0
    side = scene([(0.5 - lx, 0.35, 0.8 - lx, 0.35)])
    assert swept_path_guard(side, 1.0, 0.0, **kw)['reason'] == 'MEASURED_OBSTACLE_IN_SWEPT_PATH'
    assert swept_path_guard(side, 1.0, 0.0, **guard_call('brake_table', 'arc', tab, 5.0, 1.0, 0.0, 1.0, None, False,
                                                          1.0)[0])['blocking_return_count'] == 0
    # S3 gap rule: 0.50 m wide straight / R 1.0 m corridor / box-wall gap, car centred: no stop at 0.5 / 1.0 / 2.0 m/s
    # (brake_table, arc and plan); 0.30 m: stop
    for width, must_stop in ((0.50, False), (0.30, True)):
        h = width / 2.0
        straight = scene([(-1 - lx, h, 8 - lx, h), (-1 - lx, -h, 8 - lx, -h)])
        arcs = []
        for r in (1.0 - h, 1.0 + h):
            pts = [(-1 - lx, -r + 1.0)] + [(r * math.sin(t) - lx, 1.0 - r * math.cos(t)) for t in
                                            [i * math.pi / 180 for i in range(181)]]
            arcs += [(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]) for k in range(len(pts) - 1)]
        curved = scene(arcs)
        x0 = 0.305 + 1.5 - lx
        gap = scene([(x0, h, x0 + .3, h), (x0 + .3, h, x0 + .3, h + .3), (x0 + .3, h + .3, x0, h + .3), (x0, h + .3, x0, h),
                     (-1 - lx, -h, 8 - lx, -h)])
        line = ([0.02 * i for i in range(300)], [0.0] * 300, 0.0, 0.0, 'base_link')
        circ = ([1.0 * math.sin(0.02 * i) for i in range(150)], [1.0 - 1.0 * math.cos(0.02 * i) for i in range(150)],
                0.0, 0.0, 'base_link')
        for sc, steer, pl in ((straight, 0.0, line), (curved, math.atan(WHEELBASE_M_MUX), circ), (gap, 0.0, line)):
            for v, a in ((0.5, 5.0), (1.0, 5.0), (2.0, 15.0), (2.5, 15.0), (3.0, 15.0)):
                for src in ('arc', 'plan'):
                    for tb in (tab, tt):                       # 17 Dec: both length rules
                        kw, st = guard_call('brake_table', src, tb, a, v, steer, v, pl, False, 1.0)
                        r = swept_path_guard(sc, v, steer, **kw)
                        stop, _, _ = auto_path_gate(r, True)
                        assert (not stop) == must_stop, (width, v, src, r['reason'], st)
    print('PASS: 17 Dec guard_length_mode / guard_path_source (defaults fixed / arc): fixed = guard_travel_args exactly '
          '(3 configs x 5 speeds, no extra status); bad mode / source, plan without brake_table, missing table, a '
          'current without rows refused; brake_table lengths m (extrapolated *): %s; standing = the 0.5 m/s length (G3), '
          'v = max(commanded, measured); plan fallback NO_PLAN / STALE (stamp or arrival > 0.15 s) / FRAME / EMPTY / '
          'SHORTER -> arc, a fresh plan moved by v x age; plan vs arc on two scenes; 0.50 m straight / R 1.0 m / '
          'box-wall gap pass and 0.30 m stop at 0.5 / 1.0 / 2.0 / 2.5 / 3.0 m/s, arc and plan, both length rules. '
          '17 Dec length_is_total (brake_table.yaml): total lengths m %s; a d_brake_m row or a non-bool key refused.'
          % (', '.join('%gA %.1f: %.3f%s' % (a, v, L, '*' if e else '') for (a, v), (L, e) in sorted(want.items())),
             ', '.join('%gA %.2f: %.3f%s' % (a, v, L, '*' if e else '') for (a, v), (L, e) in sorted(total_want.items()))))


def self_test():
    ok = evaluate_request('MANUAL_ACTIVE', True, False,
                          True, True, (.12, -.07), True, True, True, True)
    assert ok == (.12, -.07, 'PASS'), ok
    assert evaluate_request('MANUAL_ACTIVE', False, False,
                            True, True, (.12, 0), True, True, True, True)[0] == 0
    assert evaluate_request('MANUAL_ACTIVE', True, False,
                            False, True, (.12, 0), True, True, True, True)[0] == 0
    assert evaluate_request('MANUAL_ACTIVE', True, False,
                            True, True, (.12, 0), False, True, True, True)[0] == 0
    assert evaluate_request('MANUAL_ACTIVE', True, False,
                            True, True, (.12, 0), True, False, True, True)[0] == 0
    assert evaluate_request('AUTO_ACTIVE', True, False,
                            True, True, (.12, 0), True, True, True, True)[0] == 0
    # AUTO may use a fresh supervisor hold rather than a joystick: the pure
    # gate accepts any independently validated held input, not button 5.
    assert evaluate_request('AUTO_ACTIVE', True, True,
                            True, True, (.12, .04), True, True, True, True) == (
                                .12, .04, 'PASS')
    assert evaluate_request('AUTO_ACTIVE', True, True,
                            True, True, (.12, 0), True, True, False, True)[0] == 0
    assert evaluate_request('MANUAL_ACTIVE', True, False,
                            True, True, (.5, .4), True, True, True, True) == (
                                .35, .10, 'PASS')
    # Per-test caps clamp the same way; defaults above are unchanged.
    assert evaluate_request('MANUAL_ACTIVE', True, False,
                            True, True, (2.0, -.5), True, True, True, True,
                            max_speed=1.0, max_steer=.30) == (1.0, -.30, 'PASS')
    assert evaluate_request('MANUAL_ACTIVE', False, False,
                            True, True, (1.0, 0), True, True, True, True,
                            max_speed=1.5, max_steer=.40)[0] == 0
    assert validate_caps(MAX_SPEED, MAX_STEER) == (MAX_SPEED, MAX_STEER)
    # 6 Dec: teleop ceiling 2.5; 13 Dec: autonomy (and the default) 2.0 (was 1.5); 17 Dec: both 3.0
    assert validate_caps(2.5, .28, 'teleop') == (2.5, .28) and validate_caps(2.0, .28, 'teleop') == (2.0, .28)
    assert validate_caps(3.0, .28, 'teleop') == (3.0, .28)
    assert validate_caps(1.5, .28, 'autonomy') == (1.5, .28) and validate_caps(2.0, .28, 'autonomy') == (2.0, .28)
    assert validate_caps(2.5, .28, 'autonomy') == (2.5, .28) and validate_caps(3.0, .28, 'autonomy') == (3.0, .28)
    assert validate_caps(3.0, .28) == (3.0, .28) and MAX_SPEED_CEILING == 3.0 and TELEOP_MAX_SPEED_CEILING == 3.0
    assert AUTO_LOW_VISIBILITY_MAX_SPEED_CEILING == 3.00
    for bad in ((3.01, .28, 'autonomy'), (3.5, .28, 'autonomy'), (3.01, .28), (3.01, .28, 'teleop'),
                (float('inf'), .28, 'teleop'), (2.0, .41, 'teleop')):
        try:
            validate_caps(*bad)
        except ValueError:
            continue
        raise AssertionError('caps accepted: %r' % (bad,))
    # Per-side caps (2 Dec): left .349 / right .315 clamp each side; not given = symmetric max_steer
    for cmd_, want in (((1.0, .5), .349), ((1.0, -.5), -.315), ((1.0, .30), .30), ((1.0, -.30), -.30)):
        assert evaluate_request('MANUAL_ACTIVE', True, False, True, True, cmd_, True, True, True, True,
                                max_speed=1.0, max_steer=.28, max_steer_left=.349,
                                max_steer_right=.315) == (1.0, want, 'PASS'), (cmd_, want)
    assert evaluate_request('MANUAL_ACTIVE', True, False, True, True, (1.0, -.5), True, True, True, True,
                            max_speed=1.0, max_steer=.28, max_steer_left=.349)[1] == -.28    # right not given
    assert validate_side_caps(.28, -1., -1.) == (.28, .28)
    assert validate_side_caps(.28, .349, .315) == (.349, .315)
    assert validate_side_caps(.28, -1., .315) == (.28, .315)
    for bad in ((0., -1.), (-1., .41), (float('nan'), -1.), (-1., float('inf')), (-1., 0.)):
        try:
            validate_side_caps(.28, *bad)
        except ValueError:
            continue
        raise AssertionError('side cap accepted: %r' % (bad,))
    for bad in ((3.1, .1), (.35, .41), (0., .1), (.35, 0.), (float('nan'), .1)):   # 17 Dec: 3.1 (ceiling 3.0)
        try:
            validate_caps(*bad)
        except ValueError:
            continue
        raise AssertionError('cap accepted: %r' % (bad,))
    assert evaluate_request('MANUAL_ACTIVE', True, False,
                            True, True, (-.1, 0), True, True, True, True)[0] == 0
    assert evaluate_request('MANUAL_ACTIVE', True, False,
                            True, True, (float('nan'), 0), True, True, True, True)[0] == 0

    class Scan:
        angle_min = -math.pi
        angle_increment = 2*math.pi/1440
        range_min = 0.0
        range_max = 100.0
        ranges = [2.0]*1440

    s = Scan()
    assert front_evidence(s)[0]
    s.ranges = [float('inf')]*1440
    assert not front_evidence(s)[0]
    s.ranges = [0.4]*1440
    assert not front_evidence(s)[0]
    print('PASS: disarm, deadman, command TTL, LiDAR gate, auto lock,')
    print('      missing map/odom, reverse denial, bounded manual request.')
    self_test_safety_mode()
    self_test_auto_low_visibility()
    self_test_guard_impl()
    self_test_guard_length()
    print('No ROS imported and no real actuator commands emitted.')


def run_ros():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Joy, LaserScan
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as PathMsg
    from ackermann_msgs.msg import AckermannDriveStamped
    from std_msgs.msg import String, Bool

    class PhysicalMux(Node):
        def __init__(self):
            super().__init__('physical_drive_mux')
            self.declare_parameter('enable_real_actuation', False)
            self.declare_parameter('enable_autonomous_actuation', False)
            self.declare_parameter('manual_min_front_valid', .75)
            # Explicit, supervised manual-only low-visibility mode. Does not
            # affect AUTO, 0.80m obstacle stop, actuator ownership or deadman.
            self.declare_parameter('manual_allow_reduced_visibility', False)
            self.declare_parameter('auto_min_front_valid', .90)
            # Per-test caps, set only by the real-car test launch; defaults unchanged.
            self.declare_parameter('max_speed_mps', MAX_SPEED)
            self.declare_parameter('max_steer_rad', MAX_STEER)
            self.declare_parameter('max_steer_left_rad', -1.0)     # per side (2 Dec); -1 = max_steer_rad
            self.declare_parameter('max_steer_right_rad', -1.0)
            # Start-up only (no parameter callback): which safety set is active. See SAFETY_MODES.
            self.declare_parameter('safety_mode', DEFAULT_SAFETY_MODE)
            self.declare_parameter('teleop_ps4_topic', '/ps4/joy')
            self.declare_parameter('teleop_ps4_deadman_button', 5)
            # Start-up only: AUTO low-visibility test (see AUTO_LOW_VISIBILITY_WAIVABLE). Default false = unchanged.
            self.declare_parameter('auto_low_visibility_test', False)
            # Start-up only (5 Dec): its speed cap, default 0.30 = unchanged, refused above 1.50 (6 Dec, was 0.70).
            self.declare_parameter('auto_low_visibility_max_speed_mps', AUTO_LOW_VISIBILITY_MAX_SPEED)
            # Start-up only (6 Dec): speed-dependent swept-path travel, default false = unchanged (0.80 m).
            self.declare_parameter('guard_speed_dependent', False)
            self.guard_speed_dependent = bool(self.get_parameter('guard_speed_dependent').value)
            # Start-up only (13 Dec): deceleration of the speed-dependent travel, default 1.0 = unchanged.
            self.declare_parameter('guard_decel_mps2', SPEED_TRAVEL_DECEL_MPS2)
            self.guard_decel = validate_guard_decel(self.get_parameter('guard_decel_mps2').value,
                                                    self.guard_speed_dependent)
            # Start-up only (14 Dec): guard core python (default) | cpp; refuses to start if cpp cannot load.
            self.declare_parameter('guard_impl', 'python')
            self.guard_impl = validate_guard_impl(self.get_parameter('guard_impl').value)
            if self.guard_impl == 'cpp':
                self.get_logger().warn('GUARD IMPL CPP (14 Dec test option): swept-path matrix from %s '
                                       '(bit-identical to numpy; verdicts unchanged)' % load_cpp_guard().path)
            # Start-up only (17 Dec G1 / G2): guard length (fixed | brake_table) and path (arc | plan); defaults =
            # today. Refuses to start on a bad combination or a table without rows for the brake current.
            self.declare_parameter('guard_length_mode', 'fixed')
            self.declare_parameter('guard_path_source', 'arc')
            self.declare_parameter('guard_brake_table', '')
            self.declare_parameter('guard_brake_current_a', 5.0)
            self.declare_parameter('guard_speed_topic', '/odom_vesc_observe')
            self.guard_length_mode, self.guard_path_source, self.brake_table = validate_guard_length(
                self.get_parameter('guard_length_mode').value, self.get_parameter('guard_path_source').value,
                self.get_parameter('guard_brake_table').value, self.get_parameter('guard_brake_current_a').value)
            self.guard_brake_current = float(self.get_parameter('guard_brake_current_a').value)
            self.guard_v_meas, self.guard_v_at, self.plan = None, None, None
            if self.guard_length_mode == 'brake_table':
                self.get_logger().warn(
                    'GUARD LENGTH BRAKE_TABLE (17 Dec test option): travel = %s (>= 0.20, '
                    'never below the 0.5 m/s length), v = max(commanded, %s), table %s at %.1f A: %s; path source %s.%s'
                    % ('the table length_m (length_is_total)' if self.brake_table.length_is_total
                       else 'v x 0.10 + d_brake(v) + 0.15 m',
                       self.get_parameter('guard_speed_topic').value, self.get_parameter('guard_brake_table').value,
                       self.guard_brake_current,
                       ', '.join('%.1f m/s -> %.2f m%s' % (v, brake_table_length(self.brake_table, self.guard_brake_current,
                                                                                 v, None)['length_m'],
                                                       ' (extrapolated)' if brake_table_length(
                                                           self.brake_table, self.guard_brake_current, v, None)['extrapolated']
                                                       else '') for v in (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)),
                       self.guard_path_source,
                       ' guard_speed_dependent / guard_decel_mps2 unused.' if self.guard_speed_dependent else ''))
            # Start-up only (14 Dec): tick on /exploration/drive arrival, default false = 20 Hz timer only.
            self.declare_parameter('forward_on_arrival', False)
            self.forward_on_arrival = bool(self.get_parameter('forward_on_arrival').value)
            self.last_arrival_tick = None
            if self.forward_on_arrival:
                self.get_logger().warn('FORWARD ON ARRIVAL (14 Dec test option): /exploration/drive runs tick() at '
                                       'once, at most %.0f per second; the 20 Hz timer is kept'
                                       % (1.0 / ARRIVAL_TICK_MIN_S))
            if self.guard_speed_dependent:
                self.get_logger().warn('GUARD SPEED-DEPENDENT (6 Dec test option): swept travel max(%.2f, v x 0.10 + '
                                       'v^2 / (2 x %.2f) + 0.15) m: %.2f m at 1.0 m/s, %.2f m at 1.5 m/s, %.2f m at '
                                       '2.0 m/s (guard_decel_mps2 %.2f)'
                                       % (LOOKAHEAD_TRAVEL_M, self.guard_decel,
                                          speed_dependent_travel(1.0, decel_mps2=self.guard_decel),
                                          speed_dependent_travel(1.5, decel_mps2=self.guard_decel),
                                          speed_dependent_travel(2.0, decel_mps2=self.guard_decel), self.guard_decel))
            self.allow_real = bool(self.get_parameter('enable_real_actuation').value)
            self.allow_auto = bool(self.get_parameter('enable_autonomous_actuation').value)
            self.safety_mode = validate_safety_mode(
                self.get_parameter('safety_mode').value, self.allow_auto)
            self.ps4_topic = str(self.get_parameter('teleop_ps4_topic').value)
            self.ps4_deadman = int(self.get_parameter('teleop_ps4_deadman_button').value)
            if self.safety_mode == 'teleop' and (self.ps4_topic in ('/joy', '') or self.ps4_deadman < 0):
                raise ValueError('safety_mode teleop needs teleop_ps4_topic != /joy and a deadman index >= 0')
            self.manual_fraction = float(self.get_parameter('manual_min_front_valid').value)
            self.manual_low_visibility = bool(self.get_parameter('manual_allow_reduced_visibility').value)
            self.auto_fraction = float(self.get_parameter('auto_min_front_valid').value)
            self.max_speed, self.max_steer = validate_caps(
                float(self.get_parameter('max_speed_mps').value),
                float(self.get_parameter('max_steer_rad').value), self.safety_mode)
            self.max_steer_left, self.max_steer_right = validate_side_caps(
                self.max_steer, float(self.get_parameter('max_steer_left_rad').value),
                float(self.get_parameter('max_steer_right_rad').value))
            self.auto_low_visibility_cap = validate_auto_low_visibility_cap(
                self.get_parameter('auto_low_visibility_max_speed_mps').value)
            self.auto_low_visibility = validate_auto_low_visibility(
                bool(self.get_parameter('auto_low_visibility_test').value), self.safety_mode, self.max_speed,
                self.auto_low_visibility_cap)
            self.last_auto_waived = None
            if self.auto_low_visibility:
                self.get_logger().warn(
                    'AUTO_LOW_VISIBILITY_TEST: AUTO swept-path verdicts %s (no-return rays only) do NOT stop; WARN '
                    'once per change + /control/status auto_low_visibility_waived. Unchanged: measured obstacle in '
                    'the swept path, no measured forward ranges, bad / stale scan, auto_hold deadman, freshness, '
                    'caps (max_speed_mps %.2f <= %.2f), ownership, STOP.' % (
                        ' / '.join(AUTO_LOW_VISIBILITY_WAIVABLE), self.max_speed, self.auto_low_visibility_cap))
            if (self.max_speed, self.max_steer, self.max_steer_left, self.max_steer_right) != (
                    MAX_SPEED, MAX_STEER, MAX_STEER, MAX_STEER):
                self.get_logger().warn('TEST CAPS: max_speed_mps=%.2f max_steer_rad=%.2f, steering left %.3f / right '
                                       '%.3f (defaults %.2f / %.2f)' % (
                                           self.max_speed, self.max_steer, self.max_steer_left,
                                           self.max_steer_right, MAX_SPEED, MAX_STEER))
            # Reduced-visibility floor 0.10 (was 0.35; approved by Moatasem 23 Nov for corridor teleop at <= 0.3 m/s,
            # where the far end is out of range: front finite fraction 0.175). Only with
            # manual_allow_reduced_visibility:=true; the parameter defaults (0.75, reduced mode off), the standard
            # MANUAL floor 0.75, AUTO 0.90 and the 0.80 m obstacle stop (needs a finite return) are unchanged.
            manual_floor = MANUAL_LOW_VISIBILITY_FLOOR if self.manual_low_visibility else .75
            if not manual_floor <= self.manual_fraction <= 1.0:
                raise ValueError('manual_min_front_valid must be >=%.2f' % manual_floor)
            if self.manual_low_visibility:
                self.get_logger().warn('EXPERIMENTAL MANUAL LINE-OF-SIGHT LOW-VISIBILITY MODE: front finite fraction >= %.2f; independent cutoff required; AUTO unchanged' % self.manual_fraction)
            if not .90 <= self.auto_fraction <= 1.0:
                raise ValueError('auto_min_front_valid must be >=0.90')
            self.mode = 'STOP'
            self.manual_cmd = None
            self.manual_at = None
            self.auto_cmd = None
            self.auto_at = None
            self.joy_at = None
            self.deadman = False
            self.auto_hold = False
            self.auto_hold_at = None
            self.first_lap_completed = False
            self.scan = None
            self.scan_at = None
            self.odom_at = None
            self.map_at = None
            self.last_reason = None
            self.last_stop_reason = 'NOT_YET_ACTIVE'
            self.last_stop_at = None
            self.last_stop_snapshot = None
            self.last_stop_persisted_at = None
            self.last_mode_request = None
            self.last_mode_request_at = None
            self.mode_request_result = 'NO_MODE_REQUEST_RECEIVED'
            self.ps4_at = None
            self.ps4_stamp_ns = None
            self.ps4_buttons = None
            self.last_teleop_warn = None
            self.drive_pub = self.create_publisher(
                AckermannDriveStamped, '/drive', 10)
            self.status_pub = self.create_publisher(
                String, '/control/status', 10)
            self.subs = [
                self.create_subscription(
                    AckermannDriveStamped, '/manual/drive',
                    self.manual_cb, 10),
                self.create_subscription(
                    AckermannDriveStamped, '/exploration/drive',
                    self.auto_cb, 10),
                self.create_subscription(
                    Joy, '/joy', self.joy_cb, qos_profile_sensor_data),
                self.create_subscription(
                    String, '/control/request_mode', self.mode_cb, 10),
                self.create_subscription(
                    Bool, '/control/auto_hold', self.auto_hold_cb, 10),
                self.create_subscription(
                    Bool, '/mission/first_lap_complete',
                    self.lap_cb, QoSProfile(depth=1,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)),
                self.create_subscription(
                    LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data),
                self.create_subscription(
                    Odometry, '/odom_rf2o', self.odom_cb, qos_profile_sensor_data),
                self.create_subscription(
                    OccupancyGrid, '/map', self.map_cb,
                    QoSProfile(depth=1,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)),
            ]
            if self.guard_length_mode == 'brake_table':
                # 17 Dec G1: measured speed for the brake-table length (max with the commanded speed)
                self.subs.append(self.create_subscription(
                    Odometry, str(self.get_parameter('guard_speed_topic').value), self.guard_speed_cb,
                    qos_profile_sensor_data))
            if self.guard_path_source == 'plan':
                # 17 Dec G2: the Pure Pursuit plan (only PP publishes it)
                self.subs.append(self.create_subscription(PathMsg, '/pure_pursuit/plan', self.plan_cb, 10))
            if self.safety_mode == 'teleop':
                # Only in teleop: the raw controller stream, for the mux-side stale-input check.
                self.subs.append(self.create_subscription(
                    Joy, self.ps4_topic, self.ps4_cb, qos_profile_sensor_data))
            self.create_timer(.05, self.tick)
            self.get_logger().warn(
                'REAL /drive connected. Starts STOP. '
                'This ROS mux is NOT a physical emergency stop. '
                'enable_real_actuation=%s enable_autonomous_actuation=%s safety_mode=%s '
                'auto_low_visibility_test=%s auto_low_visibility_max_speed_mps=%.2f' %
                (self.allow_real, self.allow_auto, self.safety_mode, self.auto_low_visibility,
                 self.auto_low_visibility_cap)
            )
            if self.safety_mode == 'teleop':
                self.get_logger().warn(
                    'SAFETY_MODE TELEOP: MANUAL front-visibility and 0.80 m obstacle gates only WARN (no stop). '
                    'Kept: arming, ownership check, caps, /joy deadman, %s fresh < %.2f s (arrival + stamp) with '
                    'R1 (button %d) held and 1 publisher. Arms only on %s; AUTO refused.' % (
                        self.ps4_topic, TELEOP_JOY_TTL, self.ps4_deadman, TELEOP_MANUAL_REQUEST))

        def manual_cb(self, msg):
            self.manual_cmd = (float(msg.drive.speed),
                               float(msg.drive.steering_angle))
            self.manual_at = time.monotonic()

        def auto_cb(self, msg):
            self.auto_cmd = (float(msg.drive.speed),
                             float(msg.drive.steering_angle))
            self.auto_at = time.monotonic()
            if self.forward_on_arrival and arrival_tick_due(self.auto_at, self.last_arrival_tick):
                self.last_arrival_tick = self.auto_at
                self.tick()

        def guard_speed_cb(self, msg):
            self.guard_v_meas, self.guard_v_at = abs(float(msg.twist.twist.linear.x)), time.monotonic()

        def plan_cb(self, msg):
            st = msg.header.stamp
            self.plan = ([float(p.pose.position.x) for p in msg.poses], [float(p.pose.position.y) for p in msg.poses],
                         int(st.sec) * 1000000000 + int(st.nanosec), time.monotonic(), msg.header.frame_id)

        def joy_cb(self, msg):
            self.joy_at = time.monotonic()
            self.deadman = len(msg.buttons) > 5 and msg.buttons[5] == 1

        def ps4_cb(self, msg):
            self.ps4_at = time.monotonic()
            stamp = msg.header.stamp
            ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
            self.ps4_stamp_ns = ns if ns > 0 else None
            self.ps4_buttons = list(msg.buttons)

        def ps4_state(self, now):
            """teleop only: (problem or None, raw R1 held, publisher count, arrival age, stamp age)."""
            pubs = len(self.get_publishers_info_by_topic(self.ps4_topic))
            stamp_age = (None if self.ps4_stamp_ns is None else
                         (self.get_clock().now().nanoseconds - self.ps4_stamp_ns) / 1e9)
            problem = ps4_joy_problem(now, self.ps4_at, stamp_age, self.ps4_buttons, self.ps4_deadman)
            if problem is None and pubs != 1:
                problem = 'PS4_JOY_PUBLISHERS(%d)' % pubs
            held = problem is None and self.ps4_buttons[self.ps4_deadman] == 1
            age = None if self.ps4_at is None else now - self.ps4_at
            return problem, held, pubs, age, stamp_age

        def auto_hold_cb(self, msg):
            self.auto_hold = bool(msg.data)
            self.auto_hold_at = time.monotonic()

        def lap_cb(self, msg):
            if msg.data:
                self.first_lap_completed = True
                self.mode = 'STOP'
                self.last_stop_reason = 'FIRST_LAP_COMPLETE'
                self.last_stop_at = time.monotonic()
                self.get_logger().warn(
                    'Physical first lap completed: STOP latched for map saving.')

        def scan_cb(self, msg):
            self.scan = msg
            self.scan_at = time.monotonic()

        def odom_cb(self, msg):
            self.odom_at = time.monotonic()

        def map_cb(self, msg):
            if msg.info.width and msg.info.height and msg.data:
                self.map_at = time.monotonic()

        def mode_cb(self, msg):
            m = msg.data.strip().upper()
            self.last_mode_request = m
            self.last_mode_request_at = time.monotonic()
            if self.safety_mode == 'teleop':
                problem, held, pubs, _, _ = self.ps4_state(time.monotonic())
                m, reject = teleop_mode_request(m, self.safety_mode, problem, held, pubs)
                if reject:
                    self.mode_request_result = reject
                    self.get_logger().warn('safety_mode teleop: %s' % reject)
                    return
            if m == 'STOP':
                if self.mode != 'STOP':
                    self.last_stop_reason = 'OPERATOR_STOP_REQUESTED'
                    self.last_stop_at = time.monotonic()
                self.mode = 'STOP'
                self.mode_request_result = 'STOP_ACCEPTED'
                self.get_logger().warn('Operator STOP requested; reselect mode to re-arm')
                return
            if m not in ('MANUAL', 'AUTO'):
                self.mode_request_result = 'REJECT_INVALID_MODE'
                self.get_logger().warn('Invalid mode; use STOP, MANUAL or AUTO')
                return
            if self.first_lap_completed:
                self.mode_request_result = 'REJECT_FIRST_LAP_COMPLETED'
                self.get_logger().warn('Mission complete: restart after map handoff')
                return
            # Never allow selecting while the respective hold is asserted;
            # an explicit received release event is required. A short-lived
            # "ros2 topic pub --once false" may be lost to ROS discovery.
            if m == 'MANUAL' and self.deadman:
                self.mode_request_result = 'REJECT_JOYSTICK_DEADMAN_HELD'
                self.get_logger().warn('Release joystick deadman before MANUAL selection')
                return
            if m == 'AUTO' and self.auto_hold:
                self.mode_request_result = 'REJECT_AUTO_HOLD_HELD'
                self.get_logger().warn('Release /control/auto_hold before AUTO selection')
                return
            if m == 'AUTO' and not self.allow_auto:
                self.mode_request_result = 'REJECT_AUTO_DISABLED_AT_LAUNCH'
                self.get_logger().warn('AUTO is locked at launch; no automatic actuation')
                return
            self.mode = m + '_READY'
            self.manual_cmd = None
            self.auto_cmd = None
            self.manual_at = None
            self.auto_at = None
            self.mode_request_result = m + '_READY_ACCEPTED'
            if m == 'AUTO':
                self.get_logger().warn('AUTO_READY: request accepted; assert fresh auto hold to enter AUTO_ACTIVE')
            else:
                self.get_logger().warn('MANUAL_READY: request accepted; hold joystick button 5 to engage')

        def fresh(self, timestamp, seconds, now):
            return timestamp is not None and 0 <= now-timestamp < seconds

        def tick(self):
            now = time.monotonic()
            mode_before_tick = self.mode
            joy_fresh = self.fresh(self.joy_at, JOY_TTL, now)
            joy_held = joy_fresh and self.deadman
            ps4_problem = ps4_held = ps4_pubs = ps4_age = ps4_stamp_age = None
            if self.safety_mode == 'teleop':
                # Stale-input stop kept in teleop: the /joy deadman AND a fresh /ps4/joy with R1 held.
                ps4_problem, ps4_held, ps4_pubs, ps4_age, ps4_stamp_age = self.ps4_state(now)
                joy_held = joy_held and ps4_held
            auto_hold_fresh = self.fresh(self.auto_hold_at, AUTO_HOLD_TTL, now)
            auto_hold_held = auto_hold_fresh and self.auto_hold
            active_hold = (joy_held if self.mode.startswith('MANUAL')
                           else auto_hold_held)
            # AUTO uses a live supervised ROS hold signal, NOT a joystick.
            if self.mode in ('MANUAL_READY', 'AUTO_READY') and active_hold:
                self.mode = self.mode.replace('READY', 'ACTIVE')
            if self.mode in ('MANUAL_ACTIVE', 'AUTO_ACTIVE') and not active_hold:
                self.last_stop_reason = (
                    'AUTO_HOLD_RELEASED_OR_STALE' if self.mode == 'AUTO_ACTIVE'
                    else 'JOYSTICK_DEADMAN_RELEASED_OR_STALE')
                if ps4_problem and self.mode == 'MANUAL_ACTIVE':
                    self.last_stop_reason += '(TELEOP_%s)' % ps4_problem
                self.last_stop_at = now
                self.get_logger().warn('STOP LATCHED: %s' % self.last_stop_reason)
                self.mode = 'STOP'

            if self.mode.startswith('MANUAL'):
                cmd, received = self.manual_cmd, self.manual_at
                fraction_req = self.manual_fraction
            else:
                cmd, received = self.auto_cmd, self.auto_at
                fraction_req = self.auto_fraction

            scan_fresh = self.fresh(self.scan_at, SCAN_TTL, now)
            scan_ok, scan_reason, fraction, nearest = front_evidence(
                self.scan if scan_fresh else None,
                min_fraction=fraction_req, stop_m=.80)
            # Independently evaluate the requested AUTO trajectory against
            # the full physical car footprint, even while the motor is
            # disarmed, so commissioning gets actionable path evidence.
            # Never infer free distance from +inf.
            if self.auto_cmd is not None and scan_fresh:
                guard_started = time.perf_counter()
                guard_cpu = time.thread_time()
                v_meas = (self.guard_v_meas if self.guard_v_at is not None and now - self.guard_v_at < GUARD_SPEED_TTL
                          else None)
                plan = None
                if self.plan is not None:
                    px, py, stamp_ns, arrived, frame = self.plan
                    plan = (px, py, (self.get_clock().now().nanoseconds - stamp_ns) / 1e9, now - arrived, frame)
                kw, guard_st = guard_call(self.guard_length_mode, self.guard_path_source, self.brake_table,
                                          self.guard_brake_current, max(0.0, self.auto_cmd[0]), self.auto_cmd[1],
                                          v_meas, plan, self.guard_speed_dependent, self.guard_decel)
                path = swept_path_guard(
                    self.scan, max(0.0, self.auto_cmd[0]), self.auto_cmd[1], **kw, impl=self.guard_impl)
                path.update(guard_st)
                guard_ms = (time.perf_counter()-guard_started)*1000.
                path['compute_ms'] = round(guard_ms,2)
                path['cpu_ms'] = round((time.thread_time()-guard_cpu)*1000.,2)   # 14 Dec: report only
                if guard_ms >= GUARD_DEADLINE_MS:
                    # No stale positive clearance on a starved control loop.
                    path['ready'] = False
                    path['reason'] = 'SWEEP_COMPUTE_DEADLINE_EXCEEDED'
            else:
                path = {
                    'ready': False,
                    'reason': 'NO_FRESH_SCAN_OR_AUTO_PROPOSAL',
                    'nearest_obstacle_m': None,
                    'swept_known_fraction': 0.0,
                    'compute_ms': None,
                }
            # MANUAL retains the original conservative front LiDAR gate.
            # AUTO uses the swept-vehicle geometry and bounded unknown-run
            # policy, NOT the blanket 90% of the +/-20deg sector rule.
            # safety_mode teleop: the MANUAL front gates never stop; computed anyway, published as WARN fields.
            # auto_low_visibility_test: only the two unknown-ray verdicts are waived (auto_path_gate).
            path_ready, auto_waived, auto_gate_reason = auto_path_gate(path, self.auto_low_visibility)
            if self.auto_low_visibility and auto_waived != self.last_auto_waived:
                self.last_auto_waived = auto_waived
                if auto_waived:
                    self.get_logger().warn(
                        'AUTO_LOW_VISIBILITY_TEST WAIVED (no stop): %s; known fraction %s, max unknown width %s m, '
                        'nearest measured %s m, mode %s' % (
                            auto_waived, path.get('swept_known_fraction'), path.get('max_unknown_path_width_m'),
                            path.get('nearest_measured_m'), self.mode))
                else:
                    self.get_logger().warn('AUTO_LOW_VISIBILITY_TEST: nothing waived now (%s)' % auto_gate_reason)
            request_scan_ok = (
                manual_scan_gate(self.safety_mode, scan_ok) if self.mode.startswith('MANUAL')
                else path_ready)
            teleop_warn = (front_warnings(scan_reason, fraction, nearest, self.manual_fraction)
                           if self.safety_mode == 'teleop' else None)
            if teleop_warn is not None and teleop_warn['warn'] != self.last_teleop_warn:
                self.last_teleop_warn = teleop_warn['warn']
                if teleop_warn['warn']:
                    self.get_logger().warn('TELEOP WARN (no stop): %s; front valid %.2f (< %.2f warns), nearest %s'
                                           % (teleop_warn['warn'], fraction, self.manual_fraction,
                                              '%.2f m' % nearest if nearest is not None else 'none'))
            odom_fresh = self.fresh(self.odom_at, ODOM_TTL, now)
            map_fresh = self.fresh(self.map_at, MAP_TTL, now)

            speed, steer, reason = evaluate_request(
                self.mode, self.allow_real, self.allow_auto,
                active_hold, (joy_fresh if self.mode.startswith('MANUAL')
                              else auto_hold_fresh), cmd,
                self.fresh(received, COMMAND_TTL, now),
                request_scan_ok, odom_fresh, map_fresh,
                max_speed=self.max_speed, max_steer=self.max_steer,
                max_steer_left=self.max_steer_left, max_steer_right=self.max_steer_right)

            if self.first_lap_completed:
                self.mode = 'STOP'
                speed, steer = 0.0, 0.0
                reason = 'FIRST_LAP_COMPLETE'

            # If an active mode loses a required input, latch STOP rather
            # than resuming motion uncommanded when the data reappears.
            if self.mode.endswith('ACTIVE') and reason not in (
                    'PASS', 'ZERO_REQUEST', 'REAL_ACTUATION_DISABLED'):
                self.mode = 'STOP'
                speed, steer = 0.0, 0.0
                reason = 'LATCH_STOP_' + reason
                self.last_stop_reason = reason
                self.last_stop_at = now
                self.get_logger().warn('STOP LATCHED: %s' % reason)

            # Check *both* ends of the real hardware chain. On 2026-11-05
            # three stale Ackermann converter nodes each subscribed to /drive
            # and published /commands/motor/speed. A single /drive publisher
            # is insufficient to establish a single converter or command path.
            # This software only suppresses its own output; rogue publishers
            # must be removed and a physical independent cutoff remains vital.
            drive_publishers = len(self.get_publishers_info_by_topic('/drive'))
            drive_subscribers = len(self.get_subscriptions_info_by_topic('/drive'))
            motor_publishers = len(
                self.get_publishers_info_by_topic('/commands/motor/speed'))
            motor_subscribers = len(
                self.get_subscriptions_info_by_topic('/commands/motor/speed'))
            rf2o_publishers = len(
                self.get_publishers_info_by_topic('/odom_rf2o'))
            if self.mode == 'AUTO_ACTIVE' and rf2o_publishers != 1:
                speed, steer = 0.0, 0.0
                self.mode = 'STOP'
                reason = 'AUTO_DUPLICATE_OR_MISSING_RF2O_ODOMETRY'
                self.last_stop_reason = reason
                self.last_stop_at = now
                self.get_logger().warn('STOP LATCHED: %s' % reason)
            if (drive_publishers != 1 or drive_subscribers != 1
                    or motor_publishers != 1 or motor_subscribers != 1):
                speed, steer = 0.0, 0.0
                self.mode = 'STOP'
                reason = 'ACTUATOR_GRAPH_OWNERSHIP_FAULT'
                self.last_stop_reason = reason
                self.last_stop_at = now
                self.get_logger().warn('STOP LATCHED: %s' % reason)

            cmd_out = AckermannDriveStamped()
            cmd_out.header.stamp = self.get_clock().now().to_msg()
            cmd_out.drive.speed = float(speed)
            cmd_out.drive.steering_angle = float(steer)
            self.drive_pub.publish(cmd_out)

            # Snapshot a stop exactly once at its first STOP control tick,
            # not from a later scan after the obstacle may have disappeared.
            # Always publish the zero-speed command BEFORE any file I/O.
            if (self.mode == 'STOP' and self.last_stop_at is not None
                    and self.last_stop_at != self.last_stop_persisted_at):
                self.last_stop_persisted_at = self.last_stop_at
                self.last_stop_snapshot = make_snapshot(
                    self.last_stop_reason, mode_before_tick, cmd, path,
                    scan_reason=scan_reason, nearest_front_m=nearest,
                    scan_fresh=scan_fresh, odom_fresh=odom_fresh,
                    map_fresh=map_fresh,
                    hold_age_s=(now-self.auto_hold_at if self.auto_hold_at is not None else None),
                    drive_publishers=drive_publishers, drive_subscribers=drive_subscribers,
                    motor_publishers=motor_publishers, motor_subscribers=motor_subscribers,
                    rf2o_publishers=rf2o_publishers)
                try:
                    filename = save_snapshot(self.last_stop_snapshot)
                    self.get_logger().warn('STOP EVIDENCE: %s' % filename)
                except OSError as exc:
                    self.get_logger().error('Could not persist STOP snapshot: %s' % exc)

            status = {
                'mode': self.mode,
                'reason': reason,
                'last_stop_reason': self.last_stop_reason,
                'last_stop_snapshot': self.last_stop_snapshot,
                'last_stop_age_s': (round(now-self.last_stop_at, 3)
                                    if self.last_stop_at is not None else None),
                'auto_hold_age_s': (round(now-self.auto_hold_at, 3)
                                    if self.auto_hold_at is not None else None),
                'real_actuation_enabled': self.allow_real,
                'autonomous_actuation_enabled': self.allow_auto,
                'max_speed_mps': self.max_speed,
                'max_steer_rad': self.max_steer,
                'max_steer_left_rad': self.max_steer_left,
                'max_steer_right_rad': self.max_steer_right,
                'manual_min_front_valid_fraction': self.manual_fraction,
                'manual_low_visibility_enabled': self.manual_low_visibility,
                'deadman_button_5_held': joy_held,
                'auto_hold_held_and_fresh': auto_hold_held,
                'auto_hold_raw_value': self.auto_hold,
                'last_mode_request': self.last_mode_request,
                'mode_request_result': self.mode_request_result,
                'mode_request_age_s': (
                    round(now-self.last_mode_request_at, 3)
                    if self.last_mode_request_at is not None else None),
                'first_lap_completed': self.first_lap_completed,
                'scan_fresh': scan_fresh,
                'scan_reason': scan_reason,
                'front_valid_fraction': round(fraction, 4),
                'nearest_front_m': round(nearest, 3) if nearest is not None else None,
                'swept_path': path,
                'odom_fresh': odom_fresh,
                'map_fresh': map_fresh,
                'map_age_s': (round(now-self.map_at, 3)
                              if self.map_at is not None else None),
                'speed_mps': round(speed, 4),
                'steer_rad': round(steer, 4),
                'drive_publisher_count': drive_publishers,
                'drive_subscriber_count': drive_subscribers,
                'motor_publisher_count': motor_publishers,
                'motor_subscriber_count': motor_subscribers,
                'rf2o_publisher_count': rf2o_publishers,
                'safety_mode': self.safety_mode,
                'auto_low_visibility_test': self.auto_low_visibility,
                'auto_low_visibility_max_speed_mps': self.auto_low_visibility_cap,
                'auto_low_visibility_waived': auto_waived,
                'auto_path_gate': auto_gate_reason,
                'teleop_warn': teleop_warn['warn'] if teleop_warn else None,
                'teleop_warn_front_unknown': teleop_warn['front_unknown'] if teleop_warn else None,
                'teleop_warn_obstacle_near': teleop_warn['obstacle_near'] if teleop_warn else None,
                'ps4_joy_problem': ps4_problem,
                'ps4_deadman_held': ps4_held,
                'ps4_joy_publisher_count': ps4_pubs,
                'ps4_joy_age_s': round(ps4_age, 3) if ps4_age is not None else None,
                'ps4_joy_stamp_age_s': round(ps4_stamp_age, 3) if ps4_stamp_age is not None else None,
            }
            self.status_pub.publish(String(data=json.dumps(status, separators=(',', ':'))))
            if reason != self.last_reason:
                self.get_logger().info('%s: %s; speed=%.3f, steer=%.3f' %
                                       (self.mode, reason, speed, steer))
                self.last_reason = reason

    rclpy.init()
    node = PhysicalMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            # Best-effort only; NOT a safe stop after a process crash.
            stop = AckermannDriveStamped()
            for _ in range(5):
                node.drive_pub.publish(stop)
                rclpy.spin_once(node, timeout_sec=.01)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test', action='store_true')
    args, unknown = parser.parse_known_args()
    if args.self_test:
        self_test()
    else:
        # ROS 2 remapping/parameter arguments pass through to rclpy.init.
        run_ros()


if __name__ == '__main__':
    main()
