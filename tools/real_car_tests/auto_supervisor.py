#!/usr/bin/env python3
"""AUTO supervisor (Moatasem, 2 Dec): the PS4 controller is the AUTO deadman for physical_drive_mux.
Publishes ONLY /control/auto_hold (Bool, 50 Hz) and /control/request_mode (String). Never /drive, /manual/drive,
/exploration/drive or /commands/*. The driving commands come from reactive_driver.py; the mux gates everything.

PS4 (joy_node on /ps4/joy + the hidraw heartbeat, the same checks and layout as run_test.py teleop_ps4):
  options (R1 released)  = request AUTO (mux -> AUTO_READY)
  R1 HELD                = auto_hold true -> mux AUTO_ACTIVE -> the driver's /exploration/drive passes the gates
  R1 released           = auto_hold false -> the mux latches STOP -> /drive zero -> t1b converter brakes 5 A.
                           Segment end: options again to re-arm.
  controller lost / stale (/ps4/joy, header stamp, hidraw heartbeat) = auto_hold false + STOP request (brake)
  circle (cross, square) = KILL: STOP request + hold false, latched until options
  triangle               = readout (mux reason, swept path, driver steer)
Laptop keys: q = finish (idle only); while armed ANY key = KILL. Ctrl-C = hold false + STOP, then the bag stops.
If this program dies, /control/auto_hold goes stale -> the mux latches STOP after 0.2 s (AUTO_HOLD_TTL).

Refuses to start unless: mux safety_mode autonomy with enable_autonomous_actuation true; converter t1b, stop method
brake; exactly one /exploration/drive publisher (reactive_driver) with a fresh /reactive_driver/status; the driver's
speed = the mux max_speed_mps and its per-side steering limits = the mux per-side caps, each within the converter
table end; vesc_driver speed_max covers the speed; VESC timeout verified (vesc_timeout_check); above 0.30 m/s (5 Dec,
armed only) >= 3 floor L1 stops from that speed with brake command -> rest <= 0.50 m (teleop_onset.json under the
evidence root; 11 Dec: the distance is gate_stop_m = wheels + time to rest when they agree, else the max of every
measure, flagged; runs analysed before 11 Dec: brake_stop_m; 6 Dec: above 0.70 m/s the distance must be <= the speed-dependent guard travel at that speed - 0.15 m
(physical_path_guard.speed_dependent_travel: 0.65 m at 1.0 m/s, 1.28 m at 1.5 m/s); run the mux with
guard_speed_dependent:=true above 1.0 m/s, where that travel exceeds the fixed 0.80 m); one /ps4/joy publisher
with the teleop joy_node parameters + the controller check. enable_real_actuation false = a DISARMED rehearsal (the
mux runs AUTO with zero output). Evidence: <stamp>_auto_reactive_v<speed>_<stop>_erpmmax<N>_<armed|disarmed>/.

6 Dec: --driver pure_pursuit (default reactive = everything above unchanged): the driver is pure_pursuit_driver.py;
its /pure_pursuit/status carries the same speed_param / limits, so the same checks apply (speed_param = speed_mps, or
v_max_mps with speed_profile). Evidence folder <stamp>_auto_pp_v<speed>_...; the bag adds /pure_pursuit/status,
/pure_pursuit/xte and /amcl_shadow/pose.
  python3 auto_supervisor.py [--out-root DIR] [--note TEXT] [--driver reactive|pure_pursuit]
  python3 auto_supervisor.py --self-test
"""
import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import params as vp  # noqa: E402
import run_test as rt  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))),
                                'src', 'f1tenth_bringup', 'scripts'))
from physical_path_guard import speed_dependent_travel  # noqa: E402  (the mux guard's own travel)

HOLD_HZ = 50.0
REQUEST_TIMEOUT_S = 2.0
KILL_STOP_S = 0.5
DRIVER_STATUS_TTL_S = 1.0
EXTRA_BAG_TOPICS = ['/exploration/drive', '/control/auto_hold', '/reactive_driver/status', '/ekf/odom']
# 6 Dec: --driver pure_pursuit (default reactive): status topic, ROS node, evidence tag, extra bag topics
DRIVERS = dict(reactive=dict(status='/reactive_driver/status', node='reactive_driver', module='reactive_driver',
                             tag='auto_reactive', script='reactive_driver.py', bag=[]),
               pure_pursuit=dict(status='/pure_pursuit/status', node='pure_pursuit_driver',
                                 module='pure_pursuit_driver', tag='auto_pp', script='pure_pursuit_driver.py',
                                 bag=['/pure_pursuit/status', '/pure_pursuit/xte', '/amcl_shadow/pose']))


class AutoHold:
    """Pure state machine (time injected). step() -> (hold, request or None). States IDLE, REQUESTED, ARMED,
    KILLED, DONE. mux = latest /control/status dict (or None)."""

    def __init__(self):
        self.state, self.message = 'IDLE', 'options = arm AUTO (R1 released)'
        self.events, self.t_req, self.t_kill, self.was_held, self.active_seen = [], None, None, False, False

    def log(self, now, event, detail=''):
        self.events.append(dict(wall=time.time(), mono=now, state=self.state, event=event, detail=detail))

    def _to(self, now, state, event, detail, msg):
        self.log(now, event, detail)
        self.state, self.message = state, msg

    def kill(self, now, why):
        self._to(now, 'KILLED', 'KILL', why, '*** KILL *** (%s): STOP latched. options = re-arm' % why)
        self.t_kill, self.was_held, self.active_seen = now, False, False

    def step(self, now, problem, r1, key, mux):
        mode = (mux or {}).get('mode')
        req = None
        if key == 'q' and self.state == 'IDLE':
            self._to(now, 'DONE', 'QUIT', '', 'finished')
            return False, 'STOP'
        if key in ('PS4_KILL',) or (key not in (None, 'n', 'm', 'q') and self.state != 'IDLE') or \
                (key == 'q' and self.state not in ('IDLE', 'DONE')):
            if self.state != 'KILLED':
                self.kill(now, key)
        if self.state == 'KILLED':
            if key == 'n' and not r1 and not problem:
                self._to(now, 'IDLE', 'KILL_CLEARED', '', 'KILL cleared')
            else:
                return False, ('STOP' if now - self.t_kill < KILL_STOP_S else None)
        if self.state == 'IDLE':
            if key == 'n':
                if problem:
                    self.message = 'not armed: controller %s' % problem
                elif r1:
                    self.message = 'not armed: release R1 first, then options'
                else:
                    self._to(now, 'REQUESTED', 'AUTO_REQUEST', '', 'AUTO requested, waiting for AUTO_READY')
                    self.t_req = now
                    return False, 'AUTO'
            return False, None
        if self.state == 'REQUESTED':
            res = str((mux or {}).get('mode_request_result') or '')
            if mode == 'AUTO_READY':
                self._to(now, 'ARMED', 'AUTO_READY', '', 'ARMED: hold R1 = drive (release = brake)')
                self.was_held = self.active_seen = False
            elif res.startswith('REJECT'):
                self._to(now, 'IDLE', 'AUTO_REJECTED', res, 'mux refused AUTO: %s' % res)
            elif now - self.t_req > REQUEST_TIMEOUT_S:
                self._to(now, 'IDLE', 'AUTO_TIMEOUT', str(mode), 'no AUTO_READY in %.0f s (mux %s)'
                         % (REQUEST_TIMEOUT_S, mode))
            return False, None
        # ARMED
        if problem:
            self._to(now, 'IDLE', 'CONTROLLER_LOST', problem, 'CONTROLLER LOST (%s): hold off, STOP. options = '
                     're-arm' % problem)
            return False, 'STOP'
        if mode == 'AUTO_ACTIVE':
            self.active_seen = True
        if self.was_held and not r1:
            self._to(now, 'IDLE', 'DEADMAN_RELEASED', '', 'R1 released: brake. options = re-arm')
            return False, None
        if mode not in ('AUTO_READY', 'AUTO_ACTIVE'):          # mux left AUTO (latched STOP, status lost, ...)
            why = (mux or {}).get('last_stop_reason')
            self._to(now, 'IDLE', 'MUX_STOP', str(why), 'MUX STOP: %s. Release R1, options = re-arm' % why)
            return False, None
        if r1:
            self.was_held = True
        return bool(r1), req


AUTO_BRAKE_GATE_FREE_MPS = 0.30     # 3 Dec AUTO speed: no floor brake test needed (stops measured in AUTO)
AUTO_BRAKE_GATE_M = 0.50            # Moatasem 5 Dec: brake command -> rest <= 0.50 m (teleop_onset.py brake_stop_m)
AUTO_BRAKE_GATE_N = 3               # L1 stops from at least the AUTO speed (- 0.05 m/s)
AUTO_BRAKE_GATE_TOL_MPS = 0.05
AUTO_BRAKE_GATE_FIXED_UP_TO_MPS = 0.70   # 6 Dec: the 0.50 m rule up to here (unchanged); above: guard travel - margin
AUTO_BRAKE_GATE_GUARD_MARGIN_M = 0.15


def brake_gate_limit_m(speed):
    """stop distance allowed for AUTO at speed: 0.50 m up to 0.70 m/s (5 Dec rule, unchanged); above, the
    speed-dependent guard travel at that speed - 0.15 m (the stop must end inside what the guard checks)"""
    if speed <= AUTO_BRAKE_GATE_FIXED_UP_TO_MPS + 1e-9:
        return AUTO_BRAKE_GATE_M
    return speed_dependent_travel(speed) - AUTO_BRAKE_GATE_GUARD_MARGIN_M


def stop_measure(r):
    """11 Dec: the distance the gate judges for one teleop_onset.json row -> (m, source, disagreement text or None):
    gate_stop_m (teleop_onset.py 11 Dec: wheels + time to rest when they agree, else the max of every measure,
    flagged) when present, else brake_stop_m (the larger of LiDAR / RF2O; runs analysed before 11 Dec)."""
    if r.get('gate_stop_m') is not None:
        return float(r['gate_stop_m']), str(r.get('gate_source') or 'gate_stop_m'), \
            (str(r.get('gate_detail') or 'disagree') if r.get('disagree') else None)
    if r.get('brake_stop_m') is not None:
        return float(r['brake_stop_m']), 'brake_stop_m (LiDAR/RF2O max)', None
    return None, None, None


def auto_brake_gate(root, speed):
    """5 Dec: AUTO above 0.30 m/s only after the floor brake test at that speed: >= 3 L1 stops (teleop_onset.json
    of armed teleop_ps4 runs under root) from >= speed - 0.05 m/s, measured brake command -> rest.
    6 Dec: EACH stop is judged against the gate for ITS OWN braking speed, brake_gate_limit_m(v_stop) (0.50 m for
    v_stop <= 0.70 m/s, as before), not the gate of the AUTO speed: a 1.40 m/s stop of 0.69 m passes its 1.12 m
    gate and counts for 1.0 m/s. One counted stop over its own gate = refused. -> (ok, reason).
    11 Dec: the distance is stop_measure(row): gate_stop_m when present, else brake_stop_m (old runs). The reason
    names the source of each counted stop and every flagged wheels / time-to-rest disagreement."""
    if speed <= AUTO_BRAKE_GATE_FREE_MPS + 1e-9:
        return True, '%.2f m/s <= %.2f m/s: no floor brake gate' % (speed, AUTO_BRAKE_GATE_FREE_MPS)
    stops = []
    for f in sorted(Path(root).expanduser().glob('*_teleop_ps4_v*_armed/teleop_onset.json')):
        try:
            rows = json.loads(f.read_text())
        except (OSError, ValueError):
            continue
        for r in rows if isinstance(rows, list) else []:
            if not isinstance(r, dict) or r.get('event') != 'BRAKE_BUTTON':
                continue
            d, src, dis = stop_measure(r)
            if d is not None and (r.get('speed_mps') or 0.0) >= speed - AUTO_BRAKE_GATE_TOL_MPS:
                stops.append((f.parent.name[:15], float(r['speed_mps']), d, src, dis))
    srcs = sorted(set(x[3] for x in stops))
    flags = ['%s %.2f m/s: %s' % (x[0], x[1], x[4]) for x in stops if x[4]]
    tail = ''
    if stops:
        tail = '; source %s' % ', '.join('%s x%d' % (k, sum(1 for x in stops if x[3] == k)) for k in srcs)
    if flags:
        tail += '; DISAGREE (max of all measures used) %d: %s' % (len(flags), ' | '.join(flags))
    bad = [x for x in stops if x[2] > brake_gate_limit_m(x[1])]
    if bad:
        return False, ('floor brake test FAILED for %.2f m/s: %s stopped in %.2f m from %.2f m/s (gate %.2f m at '
                       'its own %.2f m/s; %s)' % (speed, bad[0][0], bad[0][2], bad[0][1], brake_gate_limit_m(bad[0][1]),
                                                  bad[0][1], bad[0][3])) + tail
    if len(stops) < AUTO_BRAKE_GATE_N:
        return False, ('floor brake test missing for %.2f m/s: %d of %d L1 stops from >= %.2f m/s analysed '
                       '(run_test.py teleop_ps4 --speed %.1f, L1 at the tape mark, then teleop_onset.py <run>)'
                       % (speed, len(stops), AUTO_BRAKE_GATE_N, speed - AUTO_BRAKE_GATE_TOL_MPS, speed)) + tail
    w = min(stops, key=lambda x: brake_gate_limit_m(x[1]) - x[2])          # least margin to its own gate
    return True, ('%d L1 stops from >= %.2f m/s, each within the gate of its own speed; worst %.2f m <= %.2f m '
                  '(%s, %.2f m/s, %s)' % (len(stops), speed - AUTO_BRAKE_GATE_TOL_MPS, w[2],
                                          brake_gate_limit_m(w[1]), w[0], w[1], w[3])) + tail


def auto_problems(st, drv, n_exploration, conv, steer_issue, timeout_ok, speed_max, gain, brake_gate=(True, ''),
                  driver='reactive'):
    """Refusals before anything can arm (list of texts; empty = OK). st = mux status, drv = driver status."""
    out = []
    if st is None:
        return ['no /control/status: start the AUTO stack (real_car_test.launch.py) first']
    if st.get('safety_mode') != 'autonomy':
        out.append('mux safety_mode %s: AUTO needs safety_mode:=autonomy (every gate)' % st.get('safety_mode'))
    if not st.get('autonomous_actuation_enabled'):
        out.append('mux enable_autonomous_actuation false: launch enable_autonomous_actuation:=true')
    if n_exploration != 1:
        out.append('%d publishers on /exploration/drive (need exactly 1: %s)' % (n_exploration,
                                                                                 DRIVERS[driver]['script']))
    if drv is None:
        out.append('no fresh %s: start %s' % (DRIVERS[driver]['status'], DRIVERS[driver]['script']))
    else:
        v, cap = float(drv.get('speed_param', -1)), float(st.get('max_speed_mps', -1))
        if abs(v - cap) > 1e-6:
            out.append('driver speed_mps %.2f != mux max_speed_mps %.2f (launch max_speed_mps:=%.2f)' % (v, cap, v))
        lim = drv.get('limits') or [None, None]
        caps = (float(st.get('max_steer_left_rad', -1)), float(st.get('max_steer_right_rad', -1)))
        if lim[0] is None or abs(lim[0] - caps[0]) > 1e-6 or abs(-lim[1] - caps[1]) > 1e-6:
            out.append('driver steering limits %s != mux caps left %.3f / right %.3f (launch max_steer_left_rad:=%s '
                       'max_steer_right_rad:=%s)' % (lim, caps[0], caps[1], lim[0], None if lim[1] is None
                                                     else -lim[1]))
        if speed_max is not None and v * gain > speed_max + 1e-6:
            out.append('speed %.2f m/s needs %.0f ERPM, vesc_driver speed_max %.0f' % (v, v * gain, speed_max))
    if not conv or conv.get('method') != 'brake':
        out.append('t1b converter with stop_method brake needed (converter:=t1b stop_method:=brake '
                   'brake_current_a:=5.0); got %s' % (conv or {}).get('method'))
    if steer_issue:
        out.append(steer_issue)
    if not timeout_ok:
        out.append('VESC firmware timeout not verified (vesc_timeout_check)')
    if not brake_gate[0]:
        out.append(brake_gate[1])
    return out


def self_test():
    m = AutoHold()
    mux = dict(mode='STOP')
    assert m.step(0.0, None, False, None, mux) == (False, None) and m.state == 'IDLE'
    assert m.step(0.1, None, True, 'n', mux) == (False, None) and 'release R1' in m.message
    assert m.step(0.2, 'PS4_STALE(x)', False, 'n', mux) == (False, None) and 'controller' in m.message
    assert m.step(0.3, None, False, 'n', mux) == (False, 'AUTO') and m.state == 'REQUESTED'
    assert m.step(0.35, None, False, None, dict(mode='STOP')) == (False, None)
    assert m.step(0.4, None, False, None, dict(mode='AUTO_READY')) == (False, None) and m.state == 'ARMED'
    assert m.step(0.5, None, False, None, dict(mode='AUTO_READY')) == (False, None)        # not held yet
    assert m.step(0.6, None, True, None, dict(mode='AUTO_READY')) == (True, None)          # R1 -> hold
    assert m.step(0.7, None, True, None, dict(mode='AUTO_ACTIVE')) == (True, None)
    assert m.step(0.8, None, False, None, dict(mode='AUTO_ACTIVE')) == (False, None)       # release
    assert m.state == 'IDLE' and m.events[-1]['event'] == 'DEADMAN_RELEASED'
    # re-arm, drive, controller lost
    m.step(1.0, None, False, 'n', dict(mode='STOP'))
    m.step(1.1, None, False, None, dict(mode='AUTO_READY'))
    assert m.step(1.2, None, True, None, dict(mode='AUTO_ACTIVE')) == (True, None)
    assert m.step(1.3, 'PS4_LINK_LOST(no report for 0.21 s)', True, None, dict(mode='AUTO_ACTIVE')) == (False, 'STOP')
    assert m.state == 'IDLE' and m.events[-1]['event'] == 'CONTROLLER_LOST'
    # mux latches STOP by itself (e.g. swept path) while R1 is still held: hold off, re-arm needed
    m.step(2.0, None, False, 'n', dict(mode='STOP'))
    m.step(2.1, None, False, None, dict(mode='AUTO_READY'))
    m.step(2.2, None, True, None, dict(mode='AUTO_ACTIVE'))
    o = m.step(2.3, None, True, None, dict(mode='STOP', last_stop_reason='LATCH_STOP_FRONT_SCAN_NOT_CLEAR'))
    assert o == (False, None) and m.events[-1]['event'] == 'MUX_STOP' and 'FRONT_SCAN' in m.events[-1]['detail']
    assert m.step(2.4, None, True, None, dict(mode='STOP')) == (False, None)                # still held: no re-arm
    m.step(2.5, None, False, 'n', dict(mode='STOP'))
    m.step(2.6, None, False, None, dict(mode='AUTO_READY'))
    assert m.step(2.7, None, False, None, None) == (False, None) and m.events[-1]['event'] == 'MUX_STOP'  # no status
    # KILL by circle and by a laptop key while armed; latched until options
    m.step(3.0, None, False, 'n', dict(mode='STOP'))
    m.step(3.1, None, False, None, dict(mode='AUTO_READY'))
    m.step(3.2, None, True, None, dict(mode='AUTO_ACTIVE'))
    assert m.step(3.3, None, True, 'PS4_KILL', dict(mode='AUTO_ACTIVE')) == (False, 'STOP') and m.state == 'KILLED'
    assert m.step(3.5, None, True, None, dict(mode='STOP')) == (False, 'STOP')             # STOP for 0.5 s
    assert m.step(3.9, None, True, None, dict(mode='STOP')) == (False, None)
    assert m.step(4.0, None, True, 'n', dict(mode='STOP')) == (False, None) and m.state == 'KILLED'  # R1 still down
    assert m.step(4.1, None, False, 'n', dict(mode='STOP')) == (False, 'AUTO') and m.state == 'REQUESTED'  # = re-arm
    assert [e['event'] for e in m.events[-2:]] == ['KILL_CLEARED', 'AUTO_REQUEST']
    m.step(4.3, None, False, None, dict(mode='AUTO_READY'))
    assert m.step(4.4, None, True, 'KEY_n', dict(mode='AUTO_ACTIVE')) == (False, 'STOP') and m.state == 'KILLED'
    m.step(5.0, None, False, 'n', dict(mode='STOP'))
    # rejected / timed out request
    m2 = AutoHold()
    m2.step(0.0, None, False, 'n', dict(mode='STOP'))
    m2.step(0.1, None, False, None, dict(mode='STOP', mode_request_result='REJECT_AUTO_DISABLED_AT_LAUNCH'))
    assert m2.state == 'IDLE' and 'REJECT_AUTO_DISABLED' in m2.message
    m2.step(1.0, None, False, 'n', dict(mode='STOP'))
    m2.step(3.5, None, False, None, dict(mode='STOP'))
    assert m2.state == 'IDLE' and m2.events[-1]['event'] == 'AUTO_TIMEOUT'
    assert m2.step(4.0, None, False, 'q', dict(mode='STOP')) == (False, 'STOP') and m2.state == 'DONE'
    # pre-checks
    st = dict(safety_mode='autonomy', autonomous_actuation_enabled=True, max_speed_mps=0.3,
              max_steer_left_rad=0.349, max_steer_right_rad=0.315)
    drv = dict(speed_param=0.3, limits=[0.349, -0.315])
    ok = dict(method='brake')
    assert auto_problems(st, drv, 1, ok, None, True, 12620.0, 8414.0) == []
    assert auto_problems(st, drv, 1, ok, None, True, 12620.0, 8414.0, driver='pure_pursuit') == []   # 6 Dec
    assert 'start pure_pursuit_driver.py' in auto_problems(st, None, 1, ok, None, True, 12620.0, 8414.0,
                                                           driver='pure_pursuit')[0]
    assert 'start reactive_driver.py' in auto_problems(st, None, 1, ok, None, True, 12620.0, 8414.0)[0]
    assert DRIVERS['reactive']['bag'] == [] and DRIVERS['reactive']['tag'] == 'auto_reactive'
    assert 'start the AUTO stack' in auto_problems(None, drv, 1, ok, None, True, None, 8414.0)[0]
    bad = auto_problems(dict(st, safety_mode='teleop', autonomous_actuation_enabled=False, max_speed_mps=0.5,
                             max_steer_left_rad=0.28), None, 2, dict(method='speed0'), 'cap issue', False, 2000.0,
                        8414.0)
    for k in ('safety_mode teleop', 'enable_autonomous_actuation', '2 publishers', 'reactive_driver/status',
              'stop_method brake', 'cap issue', 'timeout not verified'):
        assert any(k in b for b in bad), (k, bad)
    b2 = auto_problems(dict(st, max_speed_mps=0.5, max_steer_left_rad=0.28), drv, 1, ok, None, True, 2000.0, 8414.0)
    assert any('max_speed_mps:=0.30' in b for b in b2) and any('max_steer_left_rad:=0.349' in b for b in b2) and \
        any('speed_max 2000' in b for b in b2), b2
    # 5 Dec brake gate above 0.30 m/s
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        assert auto_brake_gate(td, 0.30)[0] and not auto_brake_gate(td, 0.5)[0]
        assert 'missing' in auto_brake_gate(td, 0.7)[1]
        run = Path(td) / '20261205_150000_teleop_ps4_v0.70_brake5A_erpmmax12620_armed'
        run.mkdir()
        l1 = dict(event='BRAKE_BUTTON', speed_mps=0.69, brake_stop_m=0.31)
        (run / 'teleop_onset.json').write_text(json.dumps([l1, l1, dict(l1, event='KILL')]))
        assert 'missing' in auto_brake_gate(td, 0.7)[1]                       # 2 of 3
        (run / 'teleop_onset.json').write_text(json.dumps([l1, l1, dict(l1, brake_stop_m=0.44)]))
        ok7, why = auto_brake_gate(td, 0.7)
        assert ok7 and 'worst 0.44' in why, why
        assert auto_brake_gate(td, 0.5)[0]                                     # 0.7 stops cover 0.5
        (run / 'teleop_onset.json').write_text(json.dumps([l1, l1, l1, dict(l1, brake_stop_m=0.52)]))
        assert 'FAILED' in auto_brake_gate(td, 0.7)[1]
        slow = Path(td) / '20261205_140000_teleop_ps4_v0.50_brake5A_erpmmax12620_armed'
        slow.mkdir()
        (slow / 'teleop_onset.json').write_text(json.dumps([dict(l1, speed_mps=0.5, brake_stop_m=0.15)] * 3))
        (run / 'teleop_onset.json').write_text(json.dumps([dict(l1, brake_stop_m=None)] * 3))   # not measured
        assert auto_brake_gate(td, 0.5)[0] and not auto_brake_gate(td, 0.7)[0]  # 0.5 stops do not cover 0.7
        dis = Path(td) / '20261205_160000_teleop_ps4_v0.70_brake5A_erpmmax12620_disarmed'
        dis.mkdir()
        (dis / 'teleop_onset.json').write_text(json.dumps([l1] * 3))
        assert not auto_brake_gate(td, 0.7)[0]                                  # disarmed runs never count
    # 6 Dec: above 0.70 m/s the limit is the speed-dependent guard travel - 0.15 (0.65 m at 1.0, 1.275 m at 1.5)
    assert brake_gate_limit_m(0.7) == 0.50 and abs(brake_gate_limit_m(1.0) - 0.65) < 1e-9
    assert abs(brake_gate_limit_m(1.5) - (1.5 * 0.1 + 1.5 ** 2 / 2.0 + 0.15 - 0.15)) < 1e-9
    with tempfile.TemporaryDirectory() as td:
        r1 = Path(td) / '20261206_150000_teleop_ps4_v1.00_brake5A_erpmmax13880_armed'
        r1.mkdir()
        s1 = dict(event='BRAKE_BUTTON', speed_mps=0.97, brake_stop_m=0.45)
        (r1 / 'teleop_onset.json').write_text(json.dumps([s1, dict(s1, speed_mps=1.0), dict(s1, speed_mps=1.04)]))
        ok1, why1 = auto_brake_gate(td, 1.0)
        assert ok1 and '<= 0.65 m' in why1, why1                              # 5 Dec 1.0 m/s stops (0.44-0.45 m)
        assert 'missing' in auto_brake_gate(td, 1.5)[1]
        (r1 / 'teleop_onset.json').write_text(json.dumps([s1, s1, dict(s1, brake_stop_m=0.66)]))
        assert 'FAILED' in auto_brake_gate(td, 1.0)[1]
        assert 'FAILED' in auto_brake_gate(td, 0.7)[1]                           # 0.66 > 0.50 at 0.7 (unchanged)
    # 6 Dec 145249: each stop against the gate of ITS OWN speed (1.40 -> 1.12 m, 1.24 -> 0.89 m, 1.30 -> 0.975 m)
    with tempfile.TemporaryDirectory() as td:
        r2 = Path(td) / '20261206_145249_teleop_ps4_v1.50_brake5A_erpmmax13880_armed'
        r2.mkdir()
        s2 = dict(event='BRAKE_BUTTON')
        (r2 / 'teleop_onset.json').write_text(json.dumps([dict(s2, speed_mps=1.40, brake_stop_m=0.69),
                                                          dict(s2, speed_mps=1.24, brake_stop_m=0.56),
                                                          dict(s2, speed_mps=1.30, brake_stop_m=0.61)]))
        ok2, why2 = auto_brake_gate(td, 1.0)
        assert ok2 and '3 L1 stops' in why2 and 'own speed' in why2, why2
        assert auto_brake_gate(td, 0.7)[0] and auto_brake_gate(td, 1.2)[0]      # same three stops, own gates
        assert 'missing' in auto_brake_gate(td, 1.5)[1]                           # none from >= 1.45 m/s
        r3 = Path(td) / '20261206_150000_teleop_ps4_v1.00_brake5A_erpmmax13880_armed'
        r3.mkdir()
        (r3 / 'teleop_onset.json').write_text(json.dumps([dict(s2, speed_mps=1.0, brake_stop_m=0.70)]))
        bad1 = auto_brake_gate(td, 1.0)
        assert not bad1[0] and '0.70 m from 1.00 m/s (gate 0.65 m' in bad1[1], bad1    # 1.0 m/s stop of 0.70 m
        (r3 / 'teleop_onset.json').write_text(json.dumps([dict(s2, speed_mps=0.69, brake_stop_m=0.52)]))
        assert 'FAILED' in auto_brake_gate(td, 0.7)[1] and auto_brake_gate(td, 1.0)[0]   # <= 0.70: 0.50 m kept
    # 11 Dec: gate_stop_m (teleop_onset.py) decides when present; old rows fall back to brake_stop_m
    with tempfile.TemporaryDirectory() as td:
        r4 = Path(td) / '20261210_162531_teleop_ps4_v1.50_brake5A_erpmmax13880_armed'
        r4.mkdir()
        g = dict(event='BRAKE_BUTTON', speed_mps=1.50)
        jump = dict(g, brake_stop_m=1.304, gate_stop_m=0.63, gate_source='wheels+ttr', disagree=False)  # LiDAR 1.30
        (r4 / 'teleop_onset.json').write_text(json.dumps([jump, dict(jump, gate_stop_m=0.61), dict(jump,
                                                                                                   brake_stop_m=0.77)]))
        ok4, why4 = auto_brake_gate(td, 1.5)
        assert ok4 and 'wheels+ttr x3' in why4 and 'DISAGREE' not in why4, why4
        assert not auto_brake_gate(td, 1.5)[1].startswith('floor brake test FAILED')
        dis = dict(g, brake_stop_m=0.77, gate_stop_m=0.80, gate_source='max (disagree)', disagree=True,
                   gate_detail='wheels 0.400 / ttr 0.630 m differ 37 % > 15 %; max = rf2o 0.800 m')
        (r4 / 'teleop_onset.json').write_text(json.dumps([jump, jump, dis]))
        ok5, why5 = auto_brake_gate(td, 1.5)
        assert ok5 and 'DISAGREE (max of all measures used) 1' in why5 and 'differ 37 %' in why5, why5
        assert 'max (disagree) x1' in why5 and 'wheels+ttr x2' in why5, why5
        (r4 / 'teleop_onset.json').write_text(json.dumps([jump, jump, dict(dis, gate_stop_m=1.40)]))
        bad5 = auto_brake_gate(td, 1.5)
        assert not bad5[0] and '1.40 m from 1.50 m/s' in bad5[1] and 'max (disagree)' in bad5[1], bad5
        old = [dict(g, brake_stop_m=0.75)] * 3                                 # analysed before 11 Dec
        (r4 / 'teleop_onset.json').write_text(json.dumps(old))
        ok6, why6 = auto_brake_gate(td, 1.5)
        assert ok6 and 'brake_stop_m (LiDAR/RF2O max) x3' in why6, why6
        (r4 / 'teleop_onset.json').write_text(json.dumps([dict(g, brake_stop_m=1.304)] + old[:2]))
        assert not auto_brake_gate(td, 1.5)[0]                                 # old run with the jump: refused as before
    assert stop_measure(dict(brake_stop_m=None)) == (None, None, None)
    b3 = auto_problems(dict(st, max_speed_mps=0.7), dict(drv, speed_param=0.7), 1, ok, None, True, 6480.0, 8414.0,
                       (False, 'floor brake test missing for 0.70 m/s'))
    assert b3 == ['floor brake test missing for 0.70 m/s'], b3
    print('PASS: brake gate above 0.30 m/s: >= 3 armed teleop_ps4 L1 stops from >= v - 0.05 m/s, brake command ->')
    print('      rest <= 0.50 m (one over = refused; slower stops, unmeasured stops and disarmed runs do not count).')
    print('      6 Dec: each stop against the gate of ITS OWN speed (0.50 m <= 0.70 m/s, else guard travel - 0.15):')
    print('      145249 (1.40/0.69, 1.24/0.56, 1.30/0.61) passes 1.0 m/s; a 1.0 m/s stop of 0.70 m fails.')
    print('PASS: above 0.70 m/s (6 Dec): limit = speed-dependent guard travel - 0.15 m (0.65 m at 1.0, 1.28 m at 1.5).')
    print('PASS: 11 Dec: gate_stop_m decides when present (a 1.30 m LiDAR jump with wheels+ttr 0.63 m passes 1.5 m/s);')
    print('      reason names the source per stop and every flagged disagreement; old rows use brake_stop_m.')
    print('PASS: arm only with R1 released and a healthy controller; AUTO_READY -> armed; R1 = hold; release ->')
    print('      DEADMAN_RELEASED (re-arm needed); controller lost -> hold off + STOP; mux STOP while held -> hold off,')
    print('      re-arm needed; circle / laptop key -> KILL (STOP 0.5 s, latched until options with R1 released);')
    print('      rejected / timed-out AUTO request; q only when idle. Pre-checks: safety_mode, autonomy flag, one')
    print('      /exploration/drive publisher, driver status, speed = mux cap, per-side limits = mux caps, ERPM,')
    print('      t1b brake, steering table, VESC timeout. No ROS node started.')


def main_run(args):
    p = vp.load()
    cfg = vp.load_ps4()
    from std_msgs.msg import Bool, String

    def factory():
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Joy

        class Sup(Node):
            def __init__(self):
                super().__init__('auto_supervisor')
                self.lock = threading.Lock()
                self.status = self.status_at = self.drv = self.drv_at = None
                self.status_log = []
                self.pad = rt.Ps4Pad(cfg)
                self.hold_pub = self.create_publisher(Bool, '/control/auto_hold', 10)
                self.req_pub = self.create_publisher(String, '/control/request_mode', 10)
                self.create_subscription(String, '/control/status', self.on_status, 10)
                self.create_subscription(String, DRIVERS[args.driver]['status'], self.on_drv, 10)
                self.create_subscription(Joy, cfg['topic'], self.on_ps4, qos_profile_sensor_data)

            def on_status(self, msg):
                try:
                    d = json.loads(msg.data)
                except ValueError:
                    return
                with self.lock:
                    self.status, self.status_at = d, time.monotonic()
                    self.status_log.append((time.time(), msg.data))

            def on_drv(self, msg):
                try:
                    d = json.loads(msg.data)
                except ValueError:
                    return
                with self.lock:
                    self.drv, self.drv_at = d, time.monotonic()

            def on_ps4(self, msg):
                ns = int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec)
                lag = (self.get_clock().now().nanoseconds - ns) / 1e9 if ns > 0 else None
                self.pad.update(time.monotonic(), msg.buttons, msg.axes, lag, time.time())

            def get_params(self, name, keys):
                return rt.get_node_params(self, name, keys)

        return Sup()

    with rt.RosSession(factory) as node:
        t_end = time.monotonic() + 3.0
        while time.monotonic() < t_end and (node.status is None or node.drv is None):
            time.sleep(0.05)
        st = dict(node.status) if node.status else None
        drv = dict(node.drv) if node.drv and time.monotonic() - node.drv_at < DRIVER_STATUS_TTL_S else None
        n_exp = len(node.get_publishers_info_by_topic('/exploration/drive'))
        conv = node.get_params('t1b_stop_converter', rt.T1B_PARAMS_REQUIRED + rt.T1B_PARAMS_OPTIONAL)
        base_off = float(vp.get(p, 'steering.servo_offset'))
        steer_issue = None
        try:
            steering = rt.converter_steering(conv, base_off) if conv else None
            if st:
                steer_issue = rt.steer_cap_problem(steering, rt.mux_steer_caps(st, vp.get(
                    p, 'caps.mux_default_max_steer_rad')))
        except SystemExit as exc:
            steer_issue = str(exc)
        root = Path(args.out_root).expanduser() if args.out_root else vp.evidence_root()
        timeout_ok, timeout_why = rt.timeout_verified(root)
        vparams = node.get_params('vesc_driver', ['speed_max'])
        speed_max = vparams.get('speed_max')
        gain = float(vp.get(p, 'drivetrain.speed_to_erpm_gain'))
        real = bool(st.get('real_actuation_enabled')) if st else False
        gate = auto_brake_gate(root, float(drv['speed_param'])) if (drv and real) else (True, 'disarmed')
        rt.say('floor brake gate: %s' % gate[1])
        bad = auto_problems(st, drv, n_exp, conv, steer_issue, timeout_ok, speed_max, gain, gate, args.driver)
        if bad:
            raise SystemExit('auto_supervisor REFUSED:\n  ' + '\n  '.join(bad))
        hold_pubs = node.get_publishers_info_by_topic('/control/auto_hold')
        if [i.node_name for i in hold_pubs] != ['auto_supervisor']:
            raise SystemExit('/control/auto_hold publishers %s: only this supervisor may hold AUTO'
                             % [i.node_name for i in hold_pubs])
        jp = node.get_publishers_info_by_topic(cfg['topic'])
        if len(jp) != 1:
            raise SystemExit('%d publishers on %s (need exactly 1 joy_node): see SESSION_HANDOFF PS4' %
                             (len(jp), cfg['topic']))
        link = rt.ps4_link_setup(node.pad, cfg, False)
        rt.say('PS4 link: %s (controller %s, bus %s)' % (link['link'], link['gamepad'], link['bus']))
        check = rt.ps4_controller_check(node.pad, cfg, time.monotonic, time.sleep, rt.say)
        real = bool(st.get('real_actuation_enabled'))
        method = 'brake%gA' % float(conv['brake_current_a'])
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        out = root / ('%s_%s_v%.2f_%s_erpmmax%s_%s' % (stamp, DRIVERS[args.driver]['tag'], float(drv['speed_param']),
                                                       method,
                                                                  int(speed_max) if speed_max else 'NA',
                                                                  'armed' if real else 'disarmed'))
        out.mkdir(parents=True, exist_ok=False)
        commit = subprocess.run(['git', '-C', str(vp.REPO), 'rev-parse', '--short', 'HEAD'], capture_output=True,
                                text=True).stdout.strip()
        dv = DRIVERS[args.driver]
        drv_params = node.get_params(dv['node'], list(__import__(dv['module']).DEFAULTS))
        info = dict(test=dv['tag'], driver=args.driver, started=stamp, git_commit=commit, note=args.note, real=real,
                    mux_status_at_start=st, driver_status_at_start=drv, driver_params=drv_params,
                    converter_params=conv, vesc_speed_max_erpm=speed_max, timeout=timeout_why, brake_gate=gate[1],
                    ps4=dict(check, link=link),
                    bag_topics=rt.BAG_TOPICS + EXTRA_BAG_TOPICS + dv['bag'])
        (out / 'run_info.json').write_text(json.dumps(info, indent=2, default=str))
        (out / 'README.md').write_text('# ' + dv['tag'] + ' (%s)\n\n- %s, driver %s %.2f m/s, caps left %.3f / right '
                                       '%.3f rad, %s, git %s\n- Note: %s\n\n## Operator notes\n\n(fill in)\n' % (
                                           stamp, 'ARMED' if real else 'DISARMED rehearsal', drv.get('mode'),
                                           float(drv['speed_param']), float(st['max_steer_left_rad']),
                                           float(st['max_steer_right_rad']), method, commit, args.note or '-'))
        bag_log = open(out / 'bag.log', 'w')
        bag = subprocess.Popen(rt.bag_command(out / 'bag', rt.BAG_TOPICS + EXTRA_BAG_TOPICS + dv['bag']), stdin=subprocess.DEVNULL,
                               stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True)
        kb = rt.Keyboard(rt.Deadman(1.0, 1.0), {})
        m = AutoHold()

        def on_signal(signum, _frame):
            raise SystemExit('signal %d' % signum)
        signal.signal(signal.SIGTERM, on_signal)
        signal.signal(signal.SIGHUP, on_signal)
        period = 1.0 / HOLD_HZ
        try:
            t_bag = time.monotonic() + 2.0
            while time.monotonic() < t_bag:
                node.hold_pub.publish(Bool(data=False))
                time.sleep(period)
            if bag.poll() is not None:
                raise SystemExit('ros2 bag record exited; see %s' % (out / 'bag.log'))
            rt.say('\nAUTO %s -> %s\n%s\nPS4: options = arm (R1 released) | HOLD R1 = drive | release R1 = brake | '
                   'circle = KILL | triangle = readout. Laptop: q = finish (idle); while armed ANY key = KILL.'
                   % ('ARMED (real actuation)' if real else 'DISARMED rehearsal', out, m.message))
            last = None
            next_t = time.monotonic()
            while m.state != 'DONE':
                next_t += period
                delay = next_t - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.monotonic()
                now = time.monotonic()
                with node.lock:
                    mux = dict(node.status) if node.status and now - node.status_at < 0.5 else None
                    dst = dict(node.drv) if node.drv else {}
                kkey = kb.get_key()
                key = ('KEY_%s' % kkey) if kkey and kkey != 'q' and m.state != 'IDLE' else kkey or node.pad.get_key()
                if kb.eof and m.state != 'IDLE':
                    key = 'KEYBOARD_LOST'
                if key == 'm':
                    rt.say('readout: mux %s / %s, swept %s, driver steer %s sel %s stop %s' % (
                        (mux or {}).get('mode'), (mux or {}).get('reason'),
                        ((mux or {}).get('swept_path') or {}).get('reason'), dst.get('steer'), dst.get('selection'),
                        dst.get('stop')))
                hold, req = m.step(now, node.pad.problem(now), node.pad.held(now), key, mux)
                node.hold_pub.publish(Bool(data=bool(hold)))
                if req:
                    node.req_pub.publish(String(data=req))
                if m.message != last:
                    last = m.message
                    rt.say('[%s] %s | mux %s %s | driver %s' % (m.state, m.message, (mux or {}).get('mode'),
                                                                 (mux or {}).get('reason'), dst.get('stop') or
                                                                 dst.get('selection')))
        finally:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            t_zero = time.monotonic() + 1.0
            while time.monotonic() < t_zero:
                try:
                    node.hold_pub.publish(Bool(data=False))
                    node.req_pub.publish(String(data='STOP'))
                except Exception:  # noqa: BLE001
                    break
                time.sleep(period)
            try:
                kb.restore()
            except Exception:  # noqa: BLE001
                pass
            time.sleep(1.0)
            rc = rt.stop_process_group(bag)
            bag_log.close()
            with open(out / 'supervisor_events.csv', 'w', newline='') as fp:
                w = csv.DictWriter(fp, ['wall', 'mono', 'state', 'event', 'detail'])
                w.writeheader()
                w.writerows(m.events)
            with open(out / 'status.jsonl', 'w') as fp:
                for wall, data in node.status_log:
                    fp.write('{"wall": %.6f, "status": %s}\n' % (wall, data))
            (out / 'supervisor_summary.json').write_text(json.dumps(dict(
                events=len(m.events), bag_returncode=rc, ps4_link=node.pad.link.stats() if node.pad.link else None),
                indent=1, default=str))
            rt.say('Results: %s\nNext: python3 %s --replay %s' % (out, Path(__file__).with_name('reactive_driver.py'),
                                                                   out))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out-root')
    ap.add_argument('--note', default='')
    ap.add_argument('--driver', choices=sorted(DRIVERS), default='reactive',
                    help='6 Dec: pure_pursuit = pure_pursuit_driver.py (/pure_pursuit/status); default reactive')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    main_run(a)
    return 0


if __name__ == '__main__':
    sys.exit(main())
