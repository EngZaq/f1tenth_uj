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
Laptop keys: q = finish (idle; 13 Dec also KILLED, and ARMED with R1 released and the mux not AUTO_ACTIVE); while
armed any other key = KILL, and q with R1 held / AUTO_ACTIVE = KILL. Ctrl-C = hold false + STOP, then the bag stops.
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

13 Dec (12 Dec: the EKF stuck at 4-5 Hz twice, 123035 / 132246, and never recovered; bags cut short):
  EKF watchdog, only when the run's odom source is ekf (/ekf/odom or /ekf_shadow/in/* published at start): the
  /ekf/odom arrival rate over 1 s. Options (arm) refused below 25 Hz (rate printed). While ARMED (AUTO_READY /
  AUTO_ACTIVE): below 20 Hz for more than 0.5 s, or no /ekf/odom for 0.3 s -> the same latched stop as KILL, event
  EKF_RATE_LOW with the measured rate; the stack must be restarted (q, session.sh stop, then the same phase again).
  The bag also records /ekf_shadow/in/{vesc,vesc_dw,imu,rf2o} when they exist (odom_source ekf).
  After q the recorder gets up to 60 s to close, then zstd -t: BAG CHECK PASS / FAIL printed and written to
  run_info.json bag_check; the same for <run>/ekf_inputs and <run>/ftg_shadow when present (still recording ->
  RECORDING: session.sh stop runs --check-bags <run> once they are closed).
  python3 auto_supervisor.py [--out-root DIR] [--note TEXT] [--driver reactive|pure_pursuit]
  python3 auto_supervisor.py --check-bags RUN_DIR      (bag check of a finished run, no ROS)
  python3 auto_supervisor.py --self-test
"""
import argparse
import collections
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
# 13 Dec: the EKF inputs (ekf_shadow_inputs.py, odom_source ekf only), recorded when they exist at start
EKF_INPUT_TOPICS = ['/ekf_shadow/in/vesc', '/ekf_shadow/in/vesc_dw', '/ekf_shadow/in/imu', '/ekf_shadow/in/rf2o']
# 13 Dec EKF watchdog (odom_source ekf only): /ekf/odom arrival rate over EKF_WINDOW_S
EKF_TOPIC = '/ekf/odom'
EKF_WINDOW_S = 1.0
EKF_ARM_MIN_HZ = 25.0       # options refused below
EKF_AUTO_MIN_HZ = 20.0      # while ARMED: below this for more than EKF_LOW_FOR_S -> latched stop
EKF_LOW_FOR_S = 0.5
EKF_GAP_S = 0.3             # while ARMED: no /ekf/odom for this long -> latched stop
EKF_RESTART_TEXT = 'restart the stack: q here, session.sh stop, then the same session.sh phase again'


class EkfRate:
    """13 Dec: /ekf/odom arrival times (monotonic, injected) -> rate over the last EKF_WINDOW_S and the age of the
    newest message. -> sample(now) = (rate_hz, age_s) for AutoHold.step(ekf=...)"""

    def __init__(self, window=EKF_WINDOW_S):
        self.window, self.t = window, collections.deque()

    def add(self, t):
        self.t.append(t)
        self._prune(t)

    def _prune(self, now):
        while self.t and self.t[0] <= now - self.window:
            self.t.popleft()

    def sample(self, now):
        age = (now - self.t[-1]) if self.t else float('inf')
        self._prune(now)
        return len(self.t) / self.window, age
# 6 Dec: --driver pure_pursuit (default reactive): status topic, ROS node, evidence tag, extra bag topics
DRIVERS = dict(reactive=dict(status='/reactive_driver/status', node='reactive_driver', module='reactive_driver',
                             tag='auto_reactive', script='reactive_driver.py', bag=[]),
               pure_pursuit=dict(status='/pure_pursuit/status', node='pure_pursuit_driver',
                                 module='pure_pursuit_driver', tag='auto_pp', script='pure_pursuit_driver.py',
                                 bag=['/pure_pursuit/status', '/pure_pursuit/xte', '/amcl_shadow/pose']))


class ClockWatch:
    """14 Dec (F1): wall clock step detector. offset = wall - monotonic; a change of more than STEP_S between two
    supervisor ticks = a step of the wall clock (13 Dec 150706: +0.433 s, timesyncd) -> CLOCK_STEP event, no stop."""
    STEP_S = 0.1

    def __init__(self):
        self.off = None

    def step(self, wall, mono):
        """-> step size in s (wall jumped by it) or None"""
        off = wall - mono
        prev, self.off = self.off, off
        if prev is not None and abs(off - prev) > self.STEP_S:
            return off - prev
        return None


class AutoHold:
    """Pure state machine (time injected). step() -> (hold, request or None). States IDLE, REQUESTED, ARMED,
    KILLED, DONE. mux = latest /control/status dict (or None)."""

    def __init__(self):
        self.state, self.message = 'IDLE', 'options = arm AUTO (R1 released)'
        self.events, self.t_req, self.t_kill, self.was_held, self.active_seen = [], None, None, False, False
        self.t_ekf_low = None

    def log(self, now, event, detail=''):
        self.events.append(dict(wall=time.time(), mono=now, state=self.state, event=event, detail=detail))

    def _to(self, now, state, event, detail, msg):
        self.log(now, event, detail)
        self.state, self.message = state, msg

    def kill(self, now, why, event='KILL', msg=None):
        self._to(now, 'KILLED', event, why, msg or '*** KILL *** (%s): STOP latched. options = re-arm' % why)
        self.t_kill, self.was_held, self.active_seen = now, False, False

    def ekf_trip(self, now, ekf):
        """13 Dec, while ARMED: ekf = (rate_hz, age_s) -> trip text or None (rate < 20 Hz for > 0.5 s, or no
        message for 0.3 s)"""
        rate, age = ekf
        if age >= EKF_GAP_S:
            return 'no %s for %.2f s (rate %.1f Hz)' % (EKF_TOPIC, age, rate)
        if rate < EKF_AUTO_MIN_HZ:
            if self.t_ekf_low is None:
                self.t_ekf_low = now
            elif now - self.t_ekf_low > EKF_LOW_FOR_S:
                return '%s %.1f Hz < %.0f Hz for %.2f s' % (EKF_TOPIC, rate, EKF_AUTO_MIN_HZ, now - self.t_ekf_low)
        else:
            self.t_ekf_low = None
        return None

    def step(self, now, problem, r1, key, mux, ekf=None):
        """ekf (13 Dec) = (rate_hz, age_s) of /ekf/odom when the run's odom source is ekf, else None (no watchdog)"""
        mode = (mux or {}).get('mode')
        req = None
        if self.state != 'ARMED':
            self.t_ekf_low = None
        # 13 Dec: q also quits from KILLED, and from ARMED with R1 released while the mux is not AUTO_ACTIVE
        if key == 'q' and (self.state in ('IDLE', 'KILLED') or
                           (self.state == 'ARMED' and not r1 and mode != 'AUTO_ACTIVE')):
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
                elif ekf is not None and ekf[0] < EKF_ARM_MIN_HZ:
                    self.log(now, 'ARM_REFUSED_EKF', '%.1f Hz' % ekf[0])
                    self.message = ('not armed: %s %.1f Hz < %.0f Hz (EKF overloaded or down: %s)'
                                    % (EKF_TOPIC, ekf[0], EKF_ARM_MIN_HZ, EKF_RESTART_TEXT))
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
        if ekf is not None:
            why = self.ekf_trip(now, ekf)
            if why:
                self.kill(now, why, 'EKF_RATE_LOW', '*** EKF_RATE_LOW *** %s: STOP latched (as KILL). The EKF does not '
                          'recover by itself: %s' % (why, EKF_RESTART_TEXT))
                return False, 'STOP'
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


AUTO_BRAKE_GATE_CURRENTS = (5.0, 15.0)   # 13 Dec: 5 A (every AUTO speed up to 1.5), 15 A (race 2.0 --profile only;
                                         # 17 Dec: race 2.5 / 3.0 --profile too, same rule: >= 3 L1 stops at 15 A
                                         # from >= v - 0.05 m/s, each within brake_gate_limit_m of its own speed)


def auto_brake_current(conv):
    """13 Dec: the AUTO brake current of this run from the t1b converter parameters -> (amps or None, problem or None).
    brake_table unset / empty = brake_current_a at every stop; a table = its current when every row has the same one
    (t1b_converter_teleop_t3_2dec_brake15A.yaml: [0, 15]); a speed-dependent table has no single gate current."""
    conv = conv or {}
    tab = conv.get('brake_table')
    if tab:
        amps = sorted(set(round(float(a), 3) for a in list(tab)[1::2]))
        if len(amps) != 1:
            return None, 'converter brake_table %s has more than one current: no floor brake gate for it' % (list(tab),)
        return amps[0], None
    try:
        return float(conv['brake_current_a']), None
    except (KeyError, TypeError, ValueError):
        return None, 'converter brake_current_a unknown'


def gate_files(root, brake_a):
    """13 Dec: the teleop_onset.json files a gate at brake_a counts: 5 A = the armed teleop_ps4 run folders under root
    (as before); 15 A = brake_table_<date>/<armed run>_15A/ in root AND root.parent: the supervisor's root is
    params.evidence_root() = ~/f1tenth_hw_evidence/real_car_tests, while session.sh judge writes the brake tables to
    $EVID/brake_table_<date>/ = ~/f1tenth_hw_evidence/brake_table_<date>/, one level up (each file counted once)."""
    root = Path(root).expanduser()
    if abs(brake_a - 5.0) < 1e-6:
        return sorted(root.glob('*_teleop_ps4_v*_armed/teleop_onset.json')), 5.0
    if abs(brake_a - 15.0) < 1e-6:
        found = {}
        for base in (root, root.parent):
            for f in base.glob('brake_table_*/*_teleop_ps4_v*_armed_15A/teleop_onset.json'):
                found.setdefault(f.resolve(), f)
        return sorted(found.values()), 15.0
    return None, brake_a


def auto_brake_gate(root, speed, brake_a=5.0):
    """5 Dec: AUTO above 0.30 m/s only after the floor brake test at that speed: >= 3 L1 stops (teleop_onset.json
    of armed teleop_ps4 runs under root) from >= speed - 0.05 m/s, measured brake command -> rest.
    6 Dec: EACH stop is judged against the gate for ITS OWN braking speed, brake_gate_limit_m(v_stop) (0.50 m for
    v_stop <= 0.70 m/s, as before), not the gate of the AUTO speed: a 1.40 m/s stop of 0.69 m passes its 1.12 m
    gate and counts for 1.0 m/s. One counted stop over its own gate = refused. -> (ok, reason).
    11 Dec: the distance is stop_measure(row): gate_stop_m when present, else brake_stop_m (old runs). The reason
    names the source of each counted stop and every flagged wheels / time-to-rest disagreement.
    13 Dec: brake_a = the run's AUTO brake current (auto_brake_current): only stops made at that current count, never
    mixed. 5 A: the run folders as before (rows without brake_a = 5 A, the 5 A judge path; a row with another brake_a
    is skipped); 15 A: brake_table_*/*_armed_15A/teleop_onset.json (rows with a brake_a other than 15 skipped).
    Same limits (brake_gate_limit_m) and measure rule (stop_measure). Any other current: refused."""
    if speed <= AUTO_BRAKE_GATE_FREE_MPS + 1e-9:
        return True, '%.2f m/s <= %.2f m/s: no floor brake gate' % (speed, AUTO_BRAKE_GATE_FREE_MPS)
    files, cur = gate_files(root, float(brake_a))
    if files is None:
        return False, ('no floor brake gate for an AUTO brake current of %g A (only %s A)'
                       % (brake_a, ' / '.join('%g' % a for a in AUTO_BRAKE_GATE_CURRENTS)))
    stops = []
    for f in files:
        try:
            rows = json.loads(f.read_text())
        except (OSError, ValueError):
            continue
        for r in rows if isinstance(rows, list) else []:
            if not isinstance(r, dict) or r.get('event') != 'BRAKE_BUTTON':
                continue
            if r.get('brake_a') is not None and abs(float(r['brake_a']) - cur) > 0.05:
                continue                                                   # 13 Dec: another current, never mixed
            d, src, dis = stop_measure(r)
            if d is not None and (r.get('speed_mps') or 0.0) >= speed - AUTO_BRAKE_GATE_TOL_MPS:
                stops.append((f.parent.name[:15], float(r['speed_mps']), d, src, dis))
    head = '%g A: ' % cur
    srcs = sorted(set(x[3] for x in stops))
    flags = ['%s %.2f m/s: %s' % (x[0], x[1], x[4]) for x in stops if x[4]]
    tail = ''
    if stops:
        tail = '; source %s' % ', '.join('%s x%d' % (k, sum(1 for x in stops if x[3] == k)) for k in srcs)
    if flags:
        tail += '; DISAGREE (max of all measures used) %d: %s' % (len(flags), ' | '.join(flags))
    bad = [x for x in stops if x[2] > brake_gate_limit_m(x[1])]
    if bad:
        return False, head + ('floor brake test FAILED for %.2f m/s: %s stopped in %.2f m from %.2f m/s (gate %.2f m at '
                       'its own %.2f m/s; %s)' % (speed, bad[0][0], bad[0][2], bad[0][1], brake_gate_limit_m(bad[0][1]),
                                                  bad[0][1], bad[0][3])) + tail
    if len(stops) < AUTO_BRAKE_GATE_N:
        return False, head + ('floor brake test missing for %.2f m/s: %d of %d L1 stops from >= %.2f m/s analysed '
                              '(run_test.py teleop_ps4 --speed %.1f, L1 at the tape mark, then teleop_onset.py <run>%s)'
                              % (speed, len(stops), AUTO_BRAKE_GATE_N, speed - AUTO_BRAKE_GATE_TOL_MPS, speed,
                                 '' if cur == 5.0 else '; %g A: session.sh brake <v> %g, judge' % (cur, cur))) + tail
    w = min(stops, key=lambda x: brake_gate_limit_m(x[1]) - x[2])          # least margin to its own gate
    return True, head + ('%d L1 stops from >= %.2f m/s, each within the gate of its own speed; worst %.2f m <= %.2f m '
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
        assert 'FAILED' not in auto_brake_gate(td, 1.5)[1] and auto_brake_gate(td, 1.5)[1].startswith('5 A: ')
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
    # 13 Dec: gate per AUTO brake current, never mixed
    assert auto_brake_current(dict(brake_current_a=5.0, brake_table=None)) == (5.0, None)
    assert auto_brake_current(dict(brake_current_a=5.0, brake_table=[0.0, 15.0])) == (15.0, None)
    assert auto_brake_current(dict(brake_current_a=5.0, brake_table=[0.0, 15.0, 1.0, 15.0])) == (15.0, None)
    assert auto_brake_current(dict(brake_current_a=5.0, brake_table=[0.0, 5.0, 1.5, 15.0]))[0] is None
    assert auto_brake_current({})[0] is None
    with tempfile.TemporaryDirectory() as td:
        t5 = Path(td) / '20261212_113039_teleop_ps4_v1.50_brake5A_erpmmax13880_armed'
        t5.mkdir()
        g5 = dict(event='BRAKE_BUTTON', gate_stop_m=0.9, gate_source='wheels+ttr', disagree=False)
        (t5 / 'teleop_onset.json').write_text(json.dumps([dict(g5, speed_mps=1.5)] * 3))      # no brake_a: 5 A
        bt = Path(td) / 'brake_table_20261212'
        r15 = bt / '20261212_120345_teleop_ps4_v2.00_brake5A_erpmmax18510_armed_15A'
        r15.mkdir(parents=True)
        s15 = dict(event='BRAKE_BUTTON', speed_mps=2.03, gate_stop_m=0.85, gate_source='max (disagree)',
                   disagree=True, gate_detail='x', brake_a=15.0)
        (r15 / 'teleop_onset.json').write_text(json.dumps([s15, dict(s15, gate_stop_m=0.96)]))
        gok, why = auto_brake_gate(td, 2.0, 15.0)
        assert not gok and why.startswith('15 A: floor brake test missing') and '2 of 3' in why, why
        (r15 / 'teleop_onset.json').write_text(json.dumps([s15, s15, dict(s15, gate_stop_m=0.96)]))
        gok, why = auto_brake_gate(td, 2.0, 15.0)
        assert gok and why.startswith('15 A: 3 L1 stops') and 'worst 0.96' in why, why
        assert not auto_brake_gate(td, 2.0, 5.0)[0]                 # 15 A stops never count for a 5 A run
        ok15, why15 = auto_brake_gate(td, 1.5, 15.0)                # the 2.0 m/s 15 A stops cover 1.5 at 15 A
        assert ok15 and '15 A' in why15
        dis15 = bt / '20261212_130000_teleop_ps4_v2.00_brake5A_erpmmax18510_disarmed_15A'
        dis15.mkdir()
        (dis15 / 'teleop_onset.json').write_text(json.dumps([dict(s15, gate_stop_m=9.0)] * 3))   # disarmed: ignored
        assert auto_brake_gate(td, 2.0, 15.0)[0]
        r12 = bt / '20261212_131000_teleop_ps4_v2.00_brake5A_erpmmax18510_armed_12A'
        r12.mkdir()
        (r12 / 'teleop_onset.json').write_text(json.dumps([dict(s15, brake_a=12.0, gate_stop_m=9.0)] * 3))
        assert auto_brake_gate(td, 2.0, 15.0)[0]                    # 12 A folder not read
        (r15 / 'teleop_onset.json').write_text(json.dumps([s15, s15, dict(s15, brake_a=5.0, gate_stop_m=9.0)]))
        gok, why = auto_brake_gate(td, 2.0, 15.0)
        assert not gok and '2 of 3' in why, why                      # a 5 A row in a 15 A folder: skipped
        (t5 / 'teleop_onset.json').write_text(json.dumps([dict(g5, speed_mps=1.5, brake_a=15.0, gate_stop_m=9.0)]
                                                          + [dict(g5, speed_mps=1.5, brake_a=5.0)] * 3))
        gok, why = auto_brake_gate(td, 1.5, 5.0)
        assert gok and why.startswith('5 A: 3 L1 stops'), why       # the 15 A row in a run folder: skipped
        bad = auto_brake_gate(td, 2.0, 10.0)
        assert not bad[0] and 'no floor brake gate for an AUTO brake current of 10 A' in bad[1], bad
        assert auto_brake_gate(td, 0.3, 15.0)[0]                    # <= 0.30: no gate, as before
        # 17 Dec V4: race 2.5 / 3.0 at 15 A, the same rule (limit = speed-dependent travel - 0.15: 3.375 / 4.80 m)
        assert abs(brake_gate_limit_m(2.5) - 3.375) < 1e-9 and abs(brake_gate_limit_m(3.0) - 4.80) < 1e-9
        gok, why = auto_brake_gate(td, 2.5, 15.0)
        assert not gok and '0 of 3' in why and 'from >= 2.45 m/s' in why, why  # the 2.03 m/s stops do not cover 2.5
        r25 = bt / '20261212_121109_teleop_ps4_v2.50_brake5A_erpmmax23140_armed_15A'
        r25.mkdir()
        s25 = dict(s15, speed_mps=2.54, gate_stop_m=1.37)
        (r25 / 'teleop_onset.json').write_text(json.dumps([s25, dict(s25, speed_mps=2.57), dict(s25, gate_stop_m=2.06)]))
        gok, why = auto_brake_gate(td, 2.5, 15.0)
        assert gok and why.startswith('15 A: 3 L1 stops from >= 2.45') and 'worst 2.06' in why, why
        assert not auto_brake_gate(td, 2.5, 5.0)[0]                 # 15 A stops never count for 5 A
        gok, why = auto_brake_gate(td, 3.0, 15.0)
        assert not gok and 'missing for 3.00 m/s: 0 of 3' in why and 'session.sh brake <v> 15' in why, why
        r30 = bt / '20261217_100000_teleop_ps4_v3.00_brake5A_erpmmax27750_armed_15A'
        r30.mkdir()
        s30 = dict(s15, speed_mps=3.02, gate_stop_m=1.9)
        (r30 / 'teleop_onset.json').write_text(json.dumps([s30] * 3))
        gok, why = auto_brake_gate(td, 3.0, 15.0)
        assert gok and 'worst 1.90 m <= 4.86 m' in why, why          # limit of its own 3.02 m/s
        (r30 / 'teleop_onset.json').write_text(json.dumps([s30, s30, dict(s30, gate_stop_m=4.9)]))
        gok, why = auto_brake_gate(td, 3.0, 15.0)
        assert not gok and 'FAILED for 3.00 m/s' in why, why          # one stop over its gate: refused
        assert not auto_brake_gate(td, 2.5, 15.0)[0]                  # ... and it counts for 2.5 too
    # 13 Dec (F): the Jetson layout. root = <evid>/real_car_tests (params.evidence_root(), the 5 A run folders);
    # session.sh judge writes <evid>/brake_table_<date>/<run>_15A/ one level up -> found for 15 A; 5 A stays root only
    with tempfile.TemporaryDirectory() as td:
        evid = Path(td) / 'f1tenth_hw_evidence'
        rct = evid / 'real_car_tests'
        r5 = rct / '20261212_113039_teleop_ps4_v1.50_brake5A_erpmmax13880_armed'
        r5.mkdir(parents=True)
        g5 = dict(event='BRAKE_BUTTON', speed_mps=1.5, gate_stop_m=0.7, gate_source='wheels+ttr', disagree=False)
        (r5 / 'teleop_onset.json').write_text(json.dumps([g5] * 3))
        b15 = evid / 'brake_table_20261212' / '20261212_120345_teleop_ps4_v2.00_brake5A_erpmmax18510_armed_15A'
        b15.mkdir(parents=True)
        s15 = dict(event='BRAKE_BUTTON', speed_mps=2.03, gate_stop_m=0.9, gate_source='max (disagree)', disagree=True,
                   gate_detail='x', brake_a=15.0)
        (b15 / 'teleop_onset.json').write_text(json.dumps([s15] * 3))
        assert gate_files(rct, 15.0)[0] == [b15 / 'teleop_onset.json'], gate_files(rct, 15.0)
        gok, why = auto_brake_gate(str(rct), 2.0, 15.0)
        assert gok and why.startswith('15 A: 3 L1 stops'), why
        assert gate_files(evid, 15.0)[0] == [b15 / 'teleop_onset.json']        # root = evid: found once
        b5up = evid / '20261212_130000_teleop_ps4_v1.50_brake5A_erpmmax13880_armed'
        b5up.mkdir()
        (b5up / 'teleop_onset.json').write_text(json.dumps([dict(g5, gate_stop_m=9.0)] * 3))
        assert gate_files(rct, 5.0)[0] == [r5 / 'teleop_onset.json']           # 5 A: root only, unchanged
        gok, why = auto_brake_gate(str(rct), 1.5, 5.0)
        assert gok and why.startswith('5 A: 3 L1 stops'), why
        assert not auto_brake_gate(str(rct), 2.0, 5.0)[0]                       # 15 A tables never count for 5 A
        bt_in = rct / 'brake_table_20261213' / '20261213_100000_teleop_ps4_v2.00_brake5A_erpmmax18510_armed_15A'
        bt_in.mkdir(parents=True)
        (bt_in / 'teleop_onset.json').write_text(json.dumps([s15]))
        assert len(gate_files(rct, 15.0)[0]) == 2                               # root and root.parent both searched
    self_test_13dec()
    self_test_14dec_link()
    b3 = auto_problems(dict(st, max_speed_mps=0.7), dict(drv, speed_param=0.7), 1, ok, None, True, 6480.0, 8414.0,
                       (False, 'floor brake test missing for 0.70 m/s'))
    assert b3 == ['floor brake test missing for 0.70 m/s'], b3
    print('PASS: brake gate above 0.30 m/s: >= 3 armed teleop_ps4 L1 stops from >= v - 0.05 m/s, brake command ->')
    print('      rest <= 0.50 m (one over = refused; slower stops, unmeasured stops and disarmed runs do not count).')
    print('      6 Dec: each stop against the gate of ITS OWN speed (0.50 m <= 0.70 m/s, else guard travel - 0.15):')
    print('      145249 (1.40/0.69, 1.24/0.56, 1.30/0.61) passes 1.0 m/s; a 1.0 m/s stop of 0.70 m fails.')
    print('PASS: above 0.70 m/s (6 Dec): limit = speed-dependent guard travel - 0.15 m (0.65 m at 1.0, 1.28 m at 1.5).')
    print('PASS: 17 Dec V4: race 2.5 / 3.0 at 15 A under the same rule (limits 3.375 / 4.80 m): 2.0 m/s stops do not cover')
    print('      2.5, three 2.5 m/s stops pass it, 3.0 missing without 3.0 m/s stops, one 3.0 stop over its gate refuses')
    print('      3.0 and 2.5; 15 A never counts for 5 A. --gate <v> [A] prints the verdict on the evidence (no ROS).')
    print('PASS: 13 Dec: brake gate per AUTO brake current (converter brake_table [0, 15] -> 15 A, else brake_current_a;')
    print('      a multi-current table refused): 5 A = run folders, 15 A = brake_table_*/*_armed_15A; rows with another')
    print('      brake_a skipped, disarmed / 12 A folders not read; 15 A stops never count for 5 A and back; 10 A refused.')
    print('      13 Dec F: 15 A tables found in root and root.parent (root = <evid>/real_car_tests, session.sh judge writes')
    print('      <evid>/brake_table_<date>/), each once; 5 A stays root only.')
    print('PASS: 11 Dec: gate_stop_m decides when present (a 1.30 m LiDAR jump with wheels+ttr 0.63 m passes 1.5 m/s);')
    print('      reason names the source per stop and every flagged disagreement; old rows use brake_stop_m.')
    print('PASS: arm only with R1 released and a healthy controller; AUTO_READY -> armed; R1 = hold; release ->')
    print('      DEADMAN_RELEASED (re-arm needed); controller lost -> hold off + STOP; mux STOP while held -> hold off,')
    print('      re-arm needed; circle / laptop key -> KILL (STOP 0.5 s, latched until options with R1 released);')
    print('      rejected / timed-out AUTO request; q when idle (13 Dec: also killed / armed released). Pre-checks: safety_mode, autonomy flag, one')
    print('      /exploration/drive publisher, driver status, speed = mux cap, per-side limits = mux caps, ERPM,')
    print('      t1b brake, steering table, VESC timeout. No ROS node started.')


def side_bags(run_dir, wait_s=rt.BAG_EXIT_WAIT_S):
    """13 Dec: check <run>/ekf_inputs and <run>/ftg_shadow when present (rt.side_bags_check), print each"""
    out = rt.side_bags_check(run_dir, wait_s=wait_s)
    for k, v in out.items():
        rt.say('BAG CHECK %s: %s (%s)' % (k, v['verdict'], v['detail']))
    return out


def check_bags(run_dir, wait_s=rt.BAG_EXIT_WAIT_S):
    """13 Dec, --check-bags (session.sh stop): every bag of a finished run (bag + side bags), each waited for up
    to wait_s, result merged into run_info.json bag_check. -> 0 all PASS, 1 otherwise"""
    run_dir = Path(run_dir)
    checks = rt.side_bags_check(run_dir, wait_s=wait_s, names=('bag',) + rt.SIDE_BAGS)
    for k, v in checks.items():
        rt.say('BAG CHECK %s/%s: %s (%s)' % (run_dir.name, k, v['verdict'], v['detail']))
    if not checks:
        rt.say('BAG CHECK %s: no bag folders' % run_dir)
        return 1
    rt.write_bag_check(run_dir, checks)
    return 0 if all(v['verdict'] == 'PASS' for v in checks.values()) else 1


def self_test_14dec_link():
    """14 Dec (G3): --ps4-link-source cpp gives the supervisor the same CONTROLLER_LOST events as python: AUTO_ACTIVE
    with R1 held and joy_node autorepeating, then the hidraw reports stop (0.12 s) -> CONTROLLER_LOST 'PS4_LINK_LOST(no
    report for 0.10 s)' at the same tick for LinkWatch (python) and RosLinkWatch (cpp, /ps4/hidraw_link messages);
    the C++ node dead (no message) -> CONTROLLER_LOST as well (fail-safe)."""
    cfg = vp.load_ps4()
    ttl = float(cfg['hidraw_ttl_s'])
    btn = [0] * 13
    btn[int(cfg['deadman_button'])] = 1
    rest = [0.0] * 8

    def drive(impl, stop_reports_at, stop_msgs_at=None):
        link = rt.LinkWatch(ttl, 'hidraw', min_rate=50.0) if impl == 'python' else rt.RosLinkWatch(
            ttl, min_rate=50.0, path='/dev/hidraw2')
        pad = rt.Ps4Pad(cfg, link)
        m = AutoHold()
        last, count, t = None, 0, 0.0
        held_at = None
        for k in range(0, 1001):                       # 1 ms simulation steps, 1 s
            t = k * 0.001
            if k % 2 == 0 and t < stop_reports_at:     # reports at 500 Hz
                last, count = t, count + 1
                if impl == 'python':
                    link.event(t, data=bytes([1] + [0] * 9))
            if impl == 'cpp' and k % 10 == 0 and (stop_msgs_at is None or t < stop_msgs_at):
                link.on_msg(json.dumps(dict(path='/dev/hidraw2', open=True, count=count,
                                            last_report_mono_ns=None if last is None else int(round(last * 1e9)),
                                            max_gap_ms=2.0, reports={'10:1': count}, error=None)), t)
            if k % 20 == 0:                            # joy_node autorepeat 50 Hz (fresh, R1 held)
                pad.update(t, btn, rest, 0.002)
            if k % 20 == 0:                            # supervisor tick 50 Hz
                key = 'n' if k == 20 else None
                mux = dict(mode='AUTO_ACTIVE' if held_at is not None else ('AUTO_READY' if k >= 40 else 'STOP'))
                held = pad.held(t) if k >= 60 else False
                if k >= 60 and held_at is None:
                    held_at = t
                m.step(t, pad.problem(t), held, key, mux)
        lost = [e for e in m.events if e['event'] == 'CONTROLLER_LOST']
        return [(round(e['mono'], 3), e['detail']) for e in lost]
    py = drive('python', 0.5)
    cpp = drive('cpp', 0.5)
    assert py and cpp and py[0] == cpp[0] and py[0][1] == 'PS4_LINK_LOST(no report for 0.10 s)', (py, cpp)
    assert abs(py[0][0] - (0.498 + ttl)) <= 0.021, py                  # within one 50 Hz supervisor tick
    dead = drive('cpp', 2.0, stop_msgs_at=0.5)                          # ps4_link_node dead, reports would go on
    assert dead and dead[0][1].startswith('PS4_LINK_LOST(no /ps4/hidraw_link message for 0.1'), dead
    cw = ClockWatch()
    assert cw.step(1000.0, 5.0) is None and cw.step(1000.02, 5.02) is None and cw.step(1000.09, 5.04) is None
    j = cw.step(1000.543, 5.06)                                      # 13 Dec 150706: +0.433 s step
    assert j is not None and abs(j - 0.433) < 1e-9, j
    assert cw.step(1000.553, 5.08) is None and abs(cw.step(1000.4, 5.10) + 0.173) < 1e-9   # back step too
    print('PASS: 14 Dec CLOCK_STEP: wall - monotonic change > 0.1 s between ticks -> event with the size (+0.433 s,'
          ' -0.173 s), 0.05 s drift ignored; run_info.json clock (rt.clock_info).')
    print('PASS: 14 Dec --ps4-link-source cpp: report gap -> CONTROLLER_LOST %r at %.3f s, the same event and tick as'
          % (cpp[0][1], cpp[0][0]))
    print('      python (LinkWatch); ps4_link_node silent -> CONTROLLER_LOST %r (fail-safe).' % dead[0][1])


def self_test_13dec():
    """13 Dec: q quits from KILLED / ARMED-released; EKF watchdog on synthetic /ekf/odom arrival times"""
    rd, act = dict(mode='AUTO_READY'), dict(mode='AUTO_ACTIVE')

    def armed(m, t):
        m.step(t, None, False, 'n', dict(mode='STOP'))
        m.step(t + 0.05, None, False, None, rd)
        assert m.state == 'ARMED', m.state
    # 1g: q in KILLED quits (12 Dec: it only re-killed, Ctrl-C needed)
    m = AutoHold()
    armed(m, 0.0)
    m.step(0.2, None, True, None, act)
    assert m.step(0.3, None, True, 'PS4_KILL', act) == (False, 'STOP') and m.state == 'KILLED'
    assert m.step(0.5, None, True, 'q', dict(mode='STOP')) == (False, 'STOP') and m.state == 'DONE'
    assert [e['event'] for e in m.events[-2:]] == ['KILL', 'QUIT'] and m.events[-1]['state'] == 'KILLED'
    # ARMED, R1 released, mux AUTO_READY: q quits
    m = AutoHold()
    armed(m, 0.0)
    assert m.step(0.2, None, False, 'q', rd) == (False, 'STOP') and m.state == 'DONE'
    # ARMED with R1 held: q = KILL; R1 released but the mux still AUTO_ACTIVE: q = KILL; REQUESTED: q = KILL
    m = AutoHold()
    armed(m, 0.0)
    assert m.step(0.2, None, True, 'q', rd) == (False, 'STOP') and m.state == 'KILLED'
    m = AutoHold()
    armed(m, 0.0)
    assert m.step(0.2, None, False, 'q', act) == (False, 'STOP') and m.state == 'KILLED'
    m = AutoHold()
    m.step(0.0, None, False, 'n', dict(mode='STOP'))
    assert m.step(0.1, None, False, 'q', dict(mode='STOP')) == (False, 'STOP') and m.state == 'KILLED'
    # 1e: EkfRate on synthetic arrival times
    r = EkfRate()
    for i in range(60):                                     # 30 Hz for 2 s
        r.add(i / 30.0)
    rate, age = r.sample(59 / 30.0)
    assert 29.0 <= rate <= 31.0 and age == 0.0, (rate, age)
    # start-up: 0.5 s of messages (15 at 30 Hz) -> 15 Hz < 25 -> options refused, rate printed
    r0 = EkfRate()
    for i in range(15):
        r0.add(i / 30.0)
    m = AutoHold()
    assert m.step(0.5, None, False, 'n', dict(mode='STOP'), r0.sample(0.5)) == (False, None) and m.state == 'IDLE'
    assert '15.0 Hz < 25 Hz' in m.message and 'session.sh stop' in m.message, m.message
    assert m.events[-1]['event'] == 'ARM_REFUSED_EKF'
    # 30 Hz: arms; drives with the watchdog quiet for 3 s
    r = EkfRate()
    t = 0.0
    while t < 2.0:
        r.add(t)
        t += 1 / 30.0
    m = AutoHold()
    assert m.step(2.0, None, False, 'n', dict(mode='STOP'), r.sample(2.0)) == (False, 'AUTO')
    m.step(2.05, None, False, None, rd, r.sample(2.05))
    assert m.state == 'ARMED'
    tick, msg_t = 2.1, t
    while tick < 5.0:
        while msg_t <= tick:
            r.add(msg_t)
            msg_t += 1 / 30.0
        assert m.step(tick, None, True, None, act, r.sample(tick)) == (True, None), (tick, r.sample(tick))
        tick += 0.02
    # then 4.5 Hz (12 Dec 123035 / 132246): trips once the 1 s rate is < 20 Hz for > 0.5 s, latched as KILL
    trip = None
    while tick < 8.0 and trip is None:
        while msg_t <= tick:
            r.add(msg_t)
            msg_t += 1 / 4.5
        out = m.step(tick, None, True, None, act, r.sample(tick))
        if m.state == 'KILLED':
            trip = tick
            assert out == (False, 'STOP')
        tick += 0.02
    assert trip is not None and 5.6 < trip < 6.2, trip
    trip45 = trip - 5.0                                      # s after the drop to 4.5 Hz
    ev = m.events[-1]
    assert ev['event'] == 'EKF_RATE_LOW' and 'Hz < 20 Hz for' in ev['detail'], ev
    assert 'session.sh stop' in m.message and m.message.startswith('*** EKF_RATE_LOW'), m.message
    assert m.step(tick + 0.1, None, True, None, dict(mode='STOP'), r.sample(tick + 0.1)) == (False, 'STOP')
    # re-arm refused while the rate stays low (4.5 Hz)
    while msg_t <= tick + 2.0:
        r.add(msg_t)
        msg_t += 1 / 4.5
    m.step(tick + 2.0, None, False, 'n', dict(mode='STOP'), r.sample(tick + 2.0))
    assert m.state == 'IDLE' and 'not armed' in m.message and '< 25 Hz' in m.message, (m.state, m.message)
    # a 0.4 s gap at 30 Hz: trips at 0.3 s of silence
    r = EkfRate()
    t = 0.0
    while t < 2.0:
        r.add(t)
        t += 1 / 30.0
    last = t - 1 / 30.0
    m = AutoHold()
    m.step(2.0, None, False, 'n', dict(mode='STOP'), r.sample(2.0))
    m.step(2.02, None, False, None, rd, r.sample(2.02))
    tick, trip = 2.04, None
    while tick < last + 0.4 and trip is None:
        m.step(tick, None, True, None, act, r.sample(tick))
        if m.state == 'KILLED':
            trip = tick
        tick += 0.01
    assert trip is not None and abs((trip - last) - EKF_GAP_S) < 0.02, (trip, last)
    assert m.events[-1]['event'] == 'EKF_RATE_LOW' and 'no /ekf/odom for' in m.events[-1]['detail']
    # watchdog off (ekf None, odom_source rf2o): low / missing EKF never matters
    m = AutoHold()
    armed(m, 0.0)
    assert m.step(0.2, None, True, None, act, None) == (True, None)
    # short dips (< 0.5 s below 20 Hz) do not trip
    m = AutoHold()
    m.step(0.0, None, False, 'n', dict(mode='STOP'), (30.0, 0.01))
    m.step(0.05, None, False, None, rd, (30.0, 0.01))
    for k in range(20):                                     # 0.4 s at 15 Hz, then back to 30
        assert m.step(0.1 + 0.02 * k, None, True, None, act, (15.0, 0.05))[0]
    assert m.step(0.6, None, True, None, act, (30.0, 0.01)) == (True, None)
    for k in range(20):
        assert m.step(0.62 + 0.02 * k, None, True, None, act, (15.0, 0.05))[0]
    assert m.state == 'ARMED'
    assert set(EKF_INPUT_TOPICS) == {'/ekf_shadow/in/vesc', '/ekf_shadow/in/vesc_dw', '/ekf_shadow/in/imu',
                                     '/ekf_shadow/in/rf2o'}
    assert not any(rt.is_protected(t_) for t_ in EKF_INPUT_TOPICS + [EKF_TOPIC])
    print('PASS: 13 Dec: q quits (stop, bag closed) from IDLE, KILLED and ARMED with R1 released (mux not '
          'AUTO_ACTIVE); q with R1 held / AUTO_ACTIVE / REQUESTED = KILL as before.')
    print('PASS: 13 Dec EKF watchdog (odom_source ekf only): 30 Hz arms and drives; start-up 15 Hz refuses options '
          '(rate printed); 4.5 Hz trips EKF_RATE_LOW (latched like KILL, %.2f s after the drop) and re-arm stays '
          'refused; a 0.4 s gap trips at 0.30 s; dips < 0.5 s do not trip; off (None) never trips. EKF inputs added '
          'to the bag when published.' % trip45)


def main_run(args):
    p = vp.load()
    cfg = vp.load_ps4()
    from std_msgs.msg import Bool, String

    def factory():
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Joy
        from nav_msgs.msg import Odometry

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
                if args.ps4_link_source == 'cpp':          # 14 Dec: hidraw heartbeat from ps4_link_node (C++)
                    self.create_subscription(String, rt.PS4_LINK_TOPIC, self.on_link, 10)
                self.ekf = EkfRate()                        # 13 Dec EKF watchdog (used with odom_source ekf)
                self.create_subscription(Odometry, EKF_TOPIC, self.on_ekf, 10)

            def on_ekf(self, _msg):
                with self.lock:
                    self.ekf.add(time.monotonic())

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

            def on_link(self, msg):
                link = self.pad.link
                if isinstance(link, rt.RosLinkWatch):
                    link.on_msg(msg.data, time.monotonic(), time.time())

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
        conv = node.get_params('t1b_stop_converter', rt.T1B_PARAMS_REQUIRED + rt.T1B_PARAMS_OPTIONAL +
                               ('brake_table',))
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
        brake_a, brake_a_problem = auto_brake_current(conv)      # 13 Dec: gate per AUTO brake current
        if drv and real:
            gate = (False, brake_a_problem) if brake_a_problem else auto_brake_gate(root, float(drv['speed_param']),
                                                                                     brake_a)
        else:
            gate = (True, 'disarmed')
        rt.say('floor brake gate: %s' % gate[1])
        # 13 Dec: odom source ekf <=> /ekf/odom or the EKF inputs are published -> watchdog on + inputs recorded
        ekf_in = [t for t in EKF_INPUT_TOPICS if node.get_publishers_info_by_topic(t)]
        ekf_run = bool(ekf_in) or bool(node.get_publishers_info_by_topic(EKF_TOPIC))
        with node.lock:
            ekf_now = node.ekf.sample(time.monotonic())
        rt.say('EKF watchdog: %s' % ('ON (odom_source ekf; %s %.1f Hz now): options refused below %.0f Hz; while '
                                     'armed < %.0f Hz for %.1f s or no message for %.1f s = latched stop '
                                     'EKF_RATE_LOW; bag adds %s' % (EKF_TOPIC, ekf_now[0], EKF_ARM_MIN_HZ,
                                                                   EKF_AUTO_MIN_HZ, EKF_LOW_FOR_S, EKF_GAP_S,
                                                                   ', '.join(ekf_in) or 'no EKF inputs (none published)')
                                     if ekf_run else 'off (no /ekf/odom publisher: odom_source rf2o)'))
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
        link = rt.ps4_link_setup(node.pad, cfg, False, source=args.ps4_link_source)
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
                    auto_brake_a=brake_a,
                    ps4=dict(check, link=link),
                    bag_topics=rt.BAG_TOPICS + EXTRA_BAG_TOPICS + dv['bag'] + ekf_in,
                    clock=rt.clock_info(),
                    ekf_watchdog=dict(on=ekf_run, rate_at_start_hz=round(ekf_now[0], 1), arm_min_hz=EKF_ARM_MIN_HZ,
                                      auto_min_hz=EKF_AUTO_MIN_HZ, low_for_s=EKF_LOW_FOR_S, gap_s=EKF_GAP_S))
        (out / 'run_info.json').write_text(json.dumps(info, indent=2, default=str))
        (out / 'README.md').write_text('# ' + dv['tag'] + ' (%s)\n\n- %s, driver %s %.2f m/s, caps left %.3f / right '
                                       '%.3f rad, %s, git %s\n- Note: %s\n\n## Operator notes\n\n(fill in)\n' % (
                                           stamp, 'ARMED' if real else 'DISARMED rehearsal', drv.get('mode'),
                                           float(drv['speed_param']), float(st['max_steer_left_rad']),
                                           float(st['max_steer_right_rad']), method, commit, args.note or '-'))
        bag_log = open(out / 'bag.log', 'w')
        bag = subprocess.Popen(rt.bag_command(out / 'bag', rt.BAG_TOPICS + EXTRA_BAG_TOPICS + dv['bag'] + ekf_in),
                               stdin=subprocess.DEVNULL,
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
                   'circle = KILL | triangle = readout. Laptop: q = finish (idle / killed / armed with R1 released); '
                   'while armed any other key = KILL (q too with R1 held).'
                   % ('ARMED (real actuation)' if real else 'DISARMED rehearsal', out, m.message))
            last = None
            next_t = time.monotonic()
            clock = ClockWatch()                     # 14 Dec (F1): CLOCK_STEP events (no stop)
            while m.state != 'DONE':
                next_t += period
                delay = next_t - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_t = time.monotonic()
                now = time.monotonic()
                jump = clock.step(time.time(), now)
                if jump is not None:
                    m.log(now, 'CLOCK_STEP', 'wall clock stepped %+.3f s (wall - monotonic between two ticks; '
                                             'no stop)' % jump)
                    rt.say('CLOCK_STEP: wall clock stepped %+.3f s (every ROS stamp jumps; event only)' % jump)
                with node.lock:
                    mux = dict(node.status) if node.status and now - node.status_at < 0.5 else None
                    dst = dict(node.drv) if node.drv else {}
                    ekf = node.ekf.sample(now) if ekf_run else None
                kkey = kb.get_key()
                key = ('KEY_%s' % kkey) if kkey and kkey != 'q' and m.state != 'IDLE' else kkey or node.pad.get_key()
                if kb.eof and m.state != 'IDLE':
                    key = 'KEYBOARD_LOST'
                if key == 'm':
                    rt.say('readout: mux %s / %s, swept %s, driver steer %s sel %s stop %s' % (
                        (mux or {}).get('mode'), (mux or {}).get('reason'),
                        ((mux or {}).get('swept_path') or {}).get('reason'), dst.get('steer'), dst.get('selection'),
                        dst.get('stop')))
                hold, req = m.step(now, node.pad.problem(now), node.pad.held(now), key, mux, ekf)
                node.hold_pub.publish(Bool(data=bool(hold)))
                if req:
                    node.req_pub.publish(String(data=req))
                if m.message != last:
                    last = m.message
                    if m.message.startswith('*** '):
                        rt.say('\a\n' + '!' * 72)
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
            rc, bag_chk = None, {}
            try:      # 13 Dec: up to 60 s for the recorder to close, then zstd -t; side bags too
                rc, bag_chk = rt.finish_bag(bag, out / 'bag')
                checks = dict(bag=bag_chk)
                checks.update(side_bags(out))
                rt.write_bag_check(out, checks)
            except Exception as exc:  # noqa: BLE001
                rt.say('BAG CHECK failed to run: %s' % exc)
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
                events=len(m.events), bag_returncode=rc, bag_check=bag_chk.get('verdict', 'NOT RUN'), ps4_link=node.pad.link.stats() if node.pad.link else None),
                indent=1, default=str))
            rt.say('Results: %s\nNext: python3 %s --replay %s' % (out, Path(__file__).with_name('reactive_driver.py'),
                                                                   out))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--out-root')
    ap.add_argument('--note', default='')
    ap.add_argument('--driver', choices=sorted(DRIVERS), default='reactive',
                    help='6 Dec: pure_pursuit = pure_pursuit_driver.py (/pure_pursuit/status); default reactive')
    ap.add_argument('--check-bags', metavar='RUN_DIR', help='13 Dec: bag check of a finished run (no ROS)')
    ap.add_argument('--ps4-link-source', choices=rt.PS4_LINK_SOURCES, default='python',
                    help='14 Dec: hidraw link heartbeat: python (default, LinkWatch reader thread) or cpp '
                         '(ps4_link_node, /ps4/hidraw_link; session.sh SESSION_PS4_LINK); same rules and events')
    ap.add_argument('--gate', nargs='+', type=float, metavar=('SPEED', 'BRAKE_A'),
                    help='17 Dec: print the floor brake gate verdict for SPEED at BRAKE_A (default 15 from 2.0 m/s, '
                         'else 5) on --out-root (default params.evidence_root()); exit 0 pass / 1 refused; no ROS')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if a.gate:
        v = a.gate[0]
        amps = a.gate[1] if len(a.gate) > 1 else (15.0 if v >= 2.0 - 1e-9 else 5.0)
        root = Path(a.out_root).expanduser() if a.out_root else vp.evidence_root()
        ok, why = auto_brake_gate(root, v, amps)
        print('%s: AUTO %.2f m/s at %g A (limit %.3f m at %.2f m/s; root %s): %s'
              % ('PASS' if ok else 'REFUSED', v, amps, brake_gate_limit_m(v), v, root, why))
        return 0 if ok else 1
    if a.check_bags:
        return check_bags(a.check_bags)
    main_run(a)
    return 0


if __name__ == '__main__':
    sys.exit(main())
