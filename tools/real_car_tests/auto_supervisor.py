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
21 Dec (B1; 20 Dec 154911: the car was moved after session.sh race started, AMCL said (2.13, -0.24) while the scan
put it on the start mark (0.08, 0.01); PP steered at the island wall, 3 guard stops): pre-arm localization check,
--driver pure_pursuit only. At every options press (IDLE), before the AUTO request: the newest /scan is fitted to
/map around the current /amcl_shadow/pose (distance-transform score, truncated at ARM_FIT_TRUNC_M; grid along the AMCL
heading +-0.6 m, across +-0.3 m, yaw +-8 deg, then refined) -> arming refused when the best fit is more than
--arm-scan-check-m (default 0.15; 0 = off; env SESSION_ARM_SCAN_CHECK_M) or --arm-scan-check-deg (4; env
SESSION_ARM_SCAN_CHECK_DEG) from AMCL, or when the scan / AMCL pose / map is missing: event LOCALIZATION_MISMATCH
(pass: LOCALIZATION_OK). AMCL pose, fit pose, offset (along / across / yaw) and scores are printed; on a refusal a wider
search (+-2.5 m, +-21 deg) says where the scan puts the car.
21 Dec (G): a mux STOP is printed and logged (supervisor_events.csv MUX_STOP detail) as the latch name + ' | ' + the
mux's own last_stop_snapshot (read-only, /control/status): path_reason, nearest blocking return (distance, angle),
blocking returns, front nearest + scan_reason, proposed speed / steer, swept known fraction; a snapshot of another
latch is not used, one older than 2 s is marked.
23 Dec (Moatasem): --r1-mode toggle (default; env SESSION_R1, hold = the old deadman): while ARMED, one R1 press =
drive, the next press = brake (event R1_STOP, options = re-arm). Unchanged in both modes: arming needs R1 released,
circle / any laptop key = KILL, PS4 link lost / stale = CONTROLLER_LOST stop, EKF watchdog, every mux STOP, this
program dying = the mux stops after 0.2 s (AUTO_HOLD_TTL).
23 Dec: --auto-resume (default off; env SESSION_AUTO_RESUME=1): after a guard stop (LATCH_STOP_FRONT_SCAN_NOT_CLEAR
only, never KILL / link / EKF / other latches) with drive still on, state RESUME_WAIT: hold off; once the car has
stood AUTO_RESUME_MIN_S and the line ahead (/pure_pursuit/plan, the brake-table length at the run's speed and brake
current, the mux's own swept_path_guard + auto_path_gate) is clear for AUTO_RESUME_CLEAR_S, AUTO is requested again
(event AUTO_RESUME) and the car drives on. No plan = never clear = it waits. R1 (toggle: a press; hold: release)
cancels; circle / key = KILL. 26 Dec: the behaviour driver publishes its own path (around a box) on that topic too, only
while the car stands outside AUTO; no way past the box = no path = it waits.
  python3 auto_supervisor.py [--out-root DIR] [--note TEXT] [--driver reactive|pure_pursuit|behavior]
                             [--arm-scan-check-m M] [--arm-scan-check-deg DEG] [--r1-mode toggle|hold]
                             [--auto-resume 0|1]
  python3 auto_supervisor.py --check-bags RUN_DIR      (bag check of a finished run, no ROS)
  python3 auto_supervisor.py --self-test
"""
import argparse
import collections
import csv
import json
import math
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
import physical_path_guard as ppg  # noqa: E402  (23 Dec auto-resume: the mux guard's own functions)
from physical_drive_mux import auto_path_gate  # noqa: E402  (23 Dec auto-resume: the mux's own AUTO verdict)

HOLD_HZ = 50.0
REQUEST_TIMEOUT_S = 2.0
KILL_STOP_S = 0.5
R1_MODES = ('toggle', 'hold')        # 23 Dec: toggle = press drive / press brake (default); hold = deadman
AUTO_RESUME_LATCH = 'LATCH_STOP_FRONT_SCAN_NOT_CLEAR'   # 23 Dec: the only stop auto-resume answers
AUTO_RESUME_MIN_S = 2.5              # 23 Dec: standing time first (the converter's brake hold is 2.0 s)
AUTO_RESUME_CLEAR_S = 1.0            # 23 Dec: the line ahead clear this long, continuously
AUTO_RESUME_SCAN_TTL_S = 0.3
AUTO_RESUME_PLAN_AGE_BEHAVIOR_S = 0.40   # 26 Dec: planner ticks take up to 0.17 s; the car stands, so the plan does not move
# 23 Dec automatic start (--start-locate PATH_CSV): one scan searched along the whole race line. Tuned / checked on
# 1,395 scans of the 22 Dec GA runs (AMCL pose of the same scan stamp as the reference): in the bends every
# accepted scan within 0.30 m of AMCL (7 above 0.20 m, AMCL's own noise at 3 m/s: there the search fits the map
# better than AMCL every time); on the straights the scan cannot fix the place along the lane (the start straight:
# confident answers 0.3-0.6 m from AMCL, even the standing start on the tape fits best 0.25 m ahead) -> refused.
LOCATE_STEP_M, LOCATE_LAT_M, LOCATE_LAT_STEP_M = 0.10, 0.50, 0.10     # coarse grid along / across the line
LOCATE_YAW_DEG, LOCATE_YAW_STEP_DEG, LOCATE_COARSE_BEAMS = 12.0, 3.0, 120
LOCATE_NMS_M, LOCATE_TOP, LOCATE_SEP_M = 0.15, 14, 0.25   # candidates refined; a competitor = a fit >= 0.25 m along away
LOCATE_MIN_MARGIN = 0.005    # the best competitor's fit (mean |signed distance|, m) must be this much worse
LOCATE_MAX_SCORE = 0.035     # the fit itself (22 Dec: median 0.017, p99 0.027)
LOCATE_MAX_LAT_M, LOCATE_MAX_DYAW_DEG = 0.50, 15.0     # the car must stand on the line, pointing along it
LOCATE_BEND_K, LOCATE_BEND_WIN_M = 0.35, 1.0           # accepted only where |curvature| >= 0.35 within +-1.0 m
LOCATE_SEED_STD_M, LOCATE_SEED_STD_DEG = 0.15, 8.0
LOCATE_AGREE_M, LOCATE_AGREE_DEG, LOCATE_SEED_TTL_S = 0.30, 10.0, 120.0   # 2nd options press: AMCL took the seed
LOCATE_SEED_TOPIC, LOCATE_FRAME = '/amcl_shadow/initialpose', 'amcl_map'   # = amcl_shadow.launch.py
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
# 21 Dec (B1) pre-arm localization check (--driver pure_pursuit): scan-to-map fit vs AMCL at every options press
AMCL_TOPIC = '/amcl_shadow/pose'
ARM_SCAN_CHECK_M = 0.15     # refuse when the fit is farther than this from AMCL (0 = check off)
ARM_SCAN_CHECK_DEG = 4.0    # ... or turned more than this
ARM_FIT_ALONG_M = 0.6       # search window around AMCL: along its heading
ARM_FIT_ACROSS_M = 0.3      # across
ARM_FIT_YAW_DEG = 8.0
ARM_FIT_TRUNC_M = 0.30      # distance-transform truncation (beams on unmapped objects / people count at most this)
ARM_FIT_RANGE_M = (0.35, 12.0)   # beams used: beyond the car's self mask (0.30 m), inside the reliable range
ARM_FIT_POINTS = 240        # at most this many beams (evenly sub-sampled)
ARM_FIT_SCAN_TTL_S = 0.5    # newest /scan older than this = no scan
ARM_FIT_WIDE_M = 2.5        # refusal only: wider search (+- this, both axes, +-21 deg) to say where the car is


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
                                 bag=['/pure_pursuit/status', '/pure_pursuit/xte', '/amcl_shadow/pose']),
               # 9 Dec (Ahmad): --driver behavior = behavior_driver.py (planner + FTG fallback + FSM; 16 Dec: moving)
               behavior=dict(status='/behavior_driver/status', node='behavior_driver', module='behavior_driver',
                             tag='auto_behavior', script='behavior_driver.py',
                             bag=['/behavior_driver/status', '/amcl_shadow/pose']))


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


STOP_SNAPSHOT_STALE_S = 2.0     # 21 Dec (G): a snapshot recorded longer ago than this is marked old


def stop_snapshot_text(mux, wall_now=None):
    """21 Dec (G): /control/status dict -> the mux's last_stop_snapshot in one line ('' when there is none, or it
    belongs to another latch than last_stop_reason). Read-only; field names as physical_drive_mux publishes them."""
    mux = mux or {}
    snap = mux.get('last_stop_snapshot') or {}
    why = mux.get('last_stop_reason')
    if not isinstance(snap, dict) or not snap or (why and snap.get('stop_reason') != why):
        return ''
    parts = []
    if snap.get('path_reason'):
        parts.append('path %s' % snap['path_reason'])
    blk = [b for b in snap.get('closest_blocking_returns') or [] if isinstance(b, dict) and b.get('distance_m') is not None]
    if blk:
        b = min(blk, key=lambda q: float(q['distance_m']))
        parts.append('nearest obstacle %.2f m at %+.1f deg' % (float(b['distance_m']), float(b.get('angle_deg') or 0.0)))
    elif snap.get('nearest_path_obstacle_m') is not None:
        parts.append('nearest obstacle %.2f m' % float(snap['nearest_path_obstacle_m']))
    if snap.get('blocking_return_count') is not None:
        parts.append('%d blocking returns' % int(snap['blocking_return_count']))
    if snap.get('nearest_front_m') is not None:
        parts.append('front %.2f m (%s)' % (float(snap['nearest_front_m']), snap.get('scan_reason')))
    if snap.get('proposed_speed_mps') is not None or snap.get('proposed_steer_rad') is not None:
        parts.append('proposed %.2f m/s / %+.3f rad' % (float(snap.get('proposed_speed_mps') or 0.0),
                                                        float(snap.get('proposed_steer_rad') or 0.0)))
    if snap.get('swept_known_fraction') is not None:
        parts.append('swept known %.1f %%' % (100.0 * float(snap['swept_known_fraction'])))
    if snap.get('mode_before_tick'):
        parts.append('mode before %s' % snap['mode_before_tick'])
    rec = snap.get('recorded_unix_s')
    if wall_now is not None and rec is not None and wall_now - float(rec) > STOP_SNAPSHOT_STALE_S:
        parts.append('snapshot %.1f s old' % (wall_now - float(rec)))
    return ', '.join(parts)


class AutoHold:
    """Pure state machine (time injected). step() -> (hold, request or None). States IDLE, REQUESTED, ARMED,
    KILLED, DONE (23 Dec: + RESUME_WAIT with auto_resume). mux = latest /control/status dict (or None).
    23 Dec: r1_mode toggle = while ARMED one R1 press drives, the next brakes; hold = the deadman (default here, so the
    older tests read as before; the program's default is toggle)."""

    def __init__(self, r1_mode='hold', auto_resume=False):
        if r1_mode not in R1_MODES:
            raise ValueError('r1_mode %r: toggle or hold' % (r1_mode,))
        self.state, self.message = 'IDLE', 'options = arm AUTO (R1 released)'
        self.events, self.t_req, self.t_kill, self.was_held, self.active_seen = [], None, None, False, False
        self.t_ekf_low = None
        self.r1_mode, self.auto_resume = r1_mode, bool(auto_resume)
        self.r1_prev = self.drive = self.resuming = False      # 23 Dec: toggle edge / drive latch / auto-resume
        self.t_stop, self.resumes = None, 0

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

    def step(self, now, problem, r1, key, mux, ekf=None, loc=None, resume_clear=False):
        """ekf (13 Dec) = (rate_hz, age_s) of /ekf/odom when the run's odom source is ekf, else None (no watchdog)
        loc (21 Dec, B1) = the pre-arm localization check made for THIS options press (arm_scan_check() dict with ok /
        detail / text), None = check off or no options press: not ok -> LOCALIZATION_MISMATCH, stays IDLE
        resume_clear (23 Dec, auto_resume) = the line ahead has been clear for AUTO_RESUME_CLEAR_S (ResumeCheck)"""
        mode = (mux or {}).get('mode')
        req = None
        raw = bool(r1)                      # 23 Dec: the button itself; r1 below = the drive request
        press = raw and not self.r1_prev
        self.r1_prev = raw
        if self.r1_mode == 'toggle':
            if self.state == 'ARMED':
                if press:
                    self.drive = not self.drive
                    if self.drive:
                        self.log(now, 'R1_DRIVE')
            elif not (self.resuming and self.state in ('RESUME_WAIT', 'REQUESTED')):
                self.drive = False
            r1 = self.drive
        cancel = press if self.r1_mode == 'toggle' else not raw     # 23 Dec: ends RESUME_WAIT / a resume request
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
            if key == 'n' and not raw and not problem:
                self._to(now, 'IDLE', 'KILL_CLEARED', '', 'KILL cleared')
            else:
                return False, ('STOP' if now - self.t_kill < KILL_STOP_S else None)
        if self.state == 'RESUME_WAIT':                       # 23 Dec auto-resume
            if problem:
                self.resuming = self.drive = False
                self._to(now, 'IDLE', 'CONTROLLER_LOST', problem, 'CONTROLLER LOST (%s): hold off, STOP. options = '
                         're-arm' % problem)
                return False, 'STOP'
            if cancel:
                self.resuming = self.drive = False
                self._to(now, 'IDLE', 'RESUME_CANCELLED', '', 'auto-resume cancelled (R1): options = re-arm')
                return False, None
            if now - self.t_stop >= AUTO_RESUME_MIN_S and resume_clear:
                self.resumes += 1
                self._to(now, 'REQUESTED', 'AUTO_RESUME', 'resume %d after %.1f s' % (self.resumes, now - self.t_stop),
                         'AUTO-RESUME %d: line ahead clear, AUTO requested' % self.resumes)
                self.t_req = now
                return False, 'AUTO'
            return False, None
        if self.state == 'IDLE':
            if key == 'n':
                if problem:
                    self.message = 'not armed: controller %s' % problem
                elif raw:
                    self.message = 'not armed: release R1 first, then options'
                elif ekf is not None and ekf[0] < EKF_ARM_MIN_HZ:
                    self.log(now, 'ARM_REFUSED_EKF', '%.1f Hz' % ekf[0])
                    self.message = ('not armed: %s %.1f Hz < %.0f Hz (EKF overloaded or down: %s)'
                                    % (EKF_TOPIC, ekf[0], EKF_ARM_MIN_HZ, EKF_RESTART_TEXT))
                elif loc is not None and not loc.get('ok'):
                    self.log(now, 'LOCALIZATION_MISMATCH', loc.get('detail', ''))
                    self.message = '*** LOCALIZATION_MISMATCH *** not armed: %s' % loc.get('text', '')
                else:
                    if loc is not None:
                        self.log(now, 'LOCALIZATION_OK', loc.get('detail', ''))
                    self._to(now, 'REQUESTED', 'AUTO_REQUEST', '', 'AUTO requested, waiting for AUTO_READY')
                    self.t_req = now
                    return False, 'AUTO'
            return False, None
        if self.state == 'REQUESTED':
            res = str((mux or {}).get('mode_request_result') or '')
            if self.resuming and (cancel or problem):          # 23 Dec: R1 / controller ends a resume request
                self.resuming = self.drive = False
                self._to(now, 'IDLE', 'RESUME_CANCELLED', problem or '', 'auto-resume cancelled: options = re-arm')
                return False, 'STOP'
            if mode == 'AUTO_READY':
                self._to(now, 'ARMED', 'AUTO_READY', 'resume' if self.resuming else '',
                         'ARMED: press R1 = drive (press again = brake)' if self.r1_mode == 'toggle' else
                         'ARMED: hold R1 = drive (release = brake)')
                self.was_held = self.active_seen = False
                self.resuming = False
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
            if self.r1_mode == 'toggle':
                self._to(now, 'IDLE', 'R1_STOP', '', 'R1 pressed again: brake. options = re-arm')
            else:
                self._to(now, 'IDLE', 'DEADMAN_RELEASED', '', 'R1 released: brake. options = re-arm')
            return False, None
        if mode not in ('AUTO_READY', 'AUTO_ACTIVE'):          # mux left AUTO (latched STOP, status lost, ...)
            why = (mux or {}).get('last_stop_reason')
            snap = stop_snapshot_text(mux, time.time())          # 21 Dec (G): the mux's own snapshot, read-only
            detail = str(why) + (' | ' + snap if snap else '')
            if self.auto_resume and why == AUTO_RESUME_LATCH and r1:     # 23 Dec: guard stop, drive still on
                self._to(now, 'RESUME_WAIT', 'MUX_STOP', detail,
                         'GUARD STOP: %s%s. AUTO-RESUME: drives on once the line ahead is clear for %.1f s (R1 = '
                         'cancel, circle = KILL)' % (why, ' (%s)' % snap if snap else '', AUTO_RESUME_CLEAR_S))
                self.t_stop, self.resuming = now, True
                return False, None
            self._to(now, 'IDLE', 'MUX_STOP', detail,
                     'MUX STOP: %s%s. %soptions = re-arm' % (why, ' (%s)' % snap if snap else '',
                                                             '' if self.r1_mode == 'toggle' else 'Release R1, '))
            self.drive = False
            return False, None
        if r1:
            self.was_held = True
        return bool(r1), req


class ResumeCheck:
    """23 Dec auto-resume: is the race line ahead clear? The mux's own guard on the PP plan at the brake-table length
    of the run's speed (the car stands, so the plan is not shifted), then the mux's own AUTO verdict (auto_path_gate,
    low visibility on as session.sh runs the mux). update() -> (clear for clear_s continuously, detail dict)."""

    def __init__(self, table, current_a, speed, clear_s=AUTO_RESUME_CLEAR_S, plan_age_s=ppg.PLAN_MAX_AGE_S):
        self.plan_age_s = float(plan_age_s)
        self.table, self.current, self.speed, self.clear_s = table, float(current_a), float(speed), float(clear_s)
        self.length = ppg.brake_table_length(table, self.current, self.speed, self.speed)['length_m']
        self.since = None

    def evaluate(self, scan, scan_age, plan, plan_age, arrival_age):
        """scan = LaserScan-like; plan = (px, py, frame) in base_link at its stamp; ages in s -> dict(ok, why, ...)"""
        if scan is None or scan_age is None or scan_age > AUTO_RESUME_SCAN_TTL_S:
            return dict(ok=False, why='NO_FRESH_SCAN')
        if plan is None:
            return dict(ok=False, why='NO_PLAN')
        px, py, frame = plan
        if frame != 'base_link' or len(px) < 2:
            return dict(ok=False, why='PLAN_BAD')
        if not (-0.05 <= plan_age <= self.plan_age_s) or arrival_age > self.plan_age_s:
            return dict(ok=False, why='PLAN_STALE(%.3f s)' % max(plan_age, arrival_age))
        qx, qy = ppg.plan_to_current(px, py, max(0.0, plan_age), 0.0, 0.0)
        traj = ppg.plan_trajectory(qx, qy, self.length)
        if traj is None:
            return dict(ok=False, why='PLAN_SHORTER_THAN_LENGTH')
        path = ppg.swept_path_guard(scan, self.speed, 0.0, lookahead_travel_m=self.length,
                                    unknown_end_m=max(ppg.UNKNOWN_END_M, self.length + ppg.SPEED_TRAVEL_ZONE_EXTRA_M),
                                    trajectory=traj)
        ok, _waived, why = auto_path_gate(path, True)
        return dict(ok=bool(ok), why=why, nearest=path.get('nearest_obstacle_m'), length_m=round(self.length, 3))

    def update(self, now, *a):
        d = self.evaluate(*a)
        self.since = (self.since if self.since is not None else now) if d['ok'] else None
        return self.since is not None and now - self.since >= self.clear_s, d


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


# ---------------------------------------------------------------- 21 Dec (B1): pre-arm localization check

def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class FitMap:
    """21 Dec (B1): occupancy grid -> distance (m) to the nearest occupied cell, truncated at ARM_FIT_TRUNC_M.
    occ[row, col], row 0 = the lowest y (nav_msgs/OccupancyGrid order); origin = (x, y[, yaw]) of cell (0, 0)."""

    def __init__(self, occ, res, origin):
        import numpy as np
        from scipy import ndimage
        self.occ = np.asarray(occ, bool)
        self.res = float(res)
        self.ox, self.oy = float(origin[0]), float(origin[1])
        self.oyaw = float(origin[2]) if len(origin) > 2 else 0.0
        self.h, self.w = self.occ.shape
        # SIGNED distance to the wall surface (+ outside, - inside an occupied blob; cell centres +-res/2 next to the
        # surface, so the bilinear field crosses 0 on it), truncated at +-ARM_FIT_TRUNC_M; the fit cost is |sd|.
        # A one-sided field (0 inside walls) let forward beams sink into thick walls for free: ~3 cm bias along the
        # heading on the synthetic room (the rear 90 deg of the LiDAR are blind)
        out = ndimage.distance_transform_edt(~self.occ) * self.res - 0.5 * self.res
        ins = ndimage.distance_transform_edt(self.occ) * self.res - 0.5 * self.res
        self.sd = np.clip(np.where(self.occ, -ins, out), -ARM_FIT_TRUNC_M, ARM_FIT_TRUNC_M).astype(np.float32)
        gy, gx = np.gradient(self.sd.astype(np.float64), self.res)
        flat = np.abs(self.sd) >= ARM_FIT_TRUNC_M - 1e-6                     # truncated: no pull
        gx[flat], gy[flat] = 0.0, 0.0
        if self.oyaw:                                                         # gradient in the world frame
            c, s = math.cos(self.oyaw), math.sin(self.oyaw)
            gx, gy = c * gx - s * gy, s * gx + c * gy
        # padded by one cell (truncation / no gradient): every point outside the grid reads the border
        self._sd = np.pad(self.sd, 1, constant_values=ARM_FIT_TRUNC_M)
        self._gx = np.pad(gx.astype(np.float32), 1)
        self._gy = np.pad(gy.astype(np.float32), 1)

    @classmethod
    def from_msg(cls, msg):
        """nav_msgs/OccupancyGrid (map_republisher: 100 occupied, 0 free, -1 unknown) -> FitMap"""
        import numpy as np
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int8).reshape(int(info.height), int(info.width))
        q = info.origin.orientation
        return cls(data >= 50, info.resolution,
                   (info.origin.position.x, info.origin.position.y, 2.0 * math.atan2(q.z, q.w)))

    def _cells(self, X, Y):
        """world -> continuous cell coordinates (cell (0, 0) spans [0, 1)) in the padded arrays"""
        dx, dy = X - self.ox, Y - self.oy
        if self.oyaw:
            c, s = math.cos(self.oyaw), math.sin(self.oyaw)
            dx, dy = c * dx + s * dy, -s * dx + c * dy
        return dx / self.res + 1.0, dy / self.res + 1.0

    def _bilinear(self, fx, fy, arrays):
        import numpy as np
        u, v = fx - 0.5, fy - 0.5
        i0 = np.clip(np.floor(u).astype(np.intp), 0, self.w)
        j0 = np.clip(np.floor(v).astype(np.intp), 0, self.h)
        a = np.clip(u - i0, 0.0, 1.0)
        b = np.clip(v - j0, 0.0, 1.0)
        w00, w10, w01, w11 = (1 - a) * (1 - b), a * (1 - b), (1 - a) * b, a * b
        return [A[j0, i0] * w00 + A[j0, i0 + 1] * w10 + A[j0 + 1, i0] * w01 + A[j0 + 1, i0 + 1] * w11
                for A in arrays]

    def score(self, X, Y, interp=False):
        """mean |signed distance| of the points (last axis; outside the grid = the truncation) -> array over the
        leading axes (lower = better). interp False = nearest cell (coarse grid), True = bilinear"""
        import numpy as np
        fx, fy = self._cells(X, Y)
        if interp:
            v = self._bilinear(fx, fy, [self._sd])[0]
        else:
            i = np.clip(np.floor(fx).astype(np.intp), 0, self.w + 1)
            j = np.clip(np.floor(fy).astype(np.intp), 0, self.h + 1)
            v = self._sd[j, i]
        return np.abs(v).mean(axis=-1)

    def sample(self, X, Y):
        """bilinear signed distance and its world-frame gradient at the points -> (sd, dx, dy)"""
        fx, fy = self._cells(X, Y)
        return tuple(self._bilinear(fx, fy, [self._sd, self._gx, self._gy]))


def scan_points(ranges, angle_min, angle_inc, laser=(0.0, 0.0, 0.0), rng=ARM_FIT_RANGE_M, n_max=ARM_FIT_POINTS):
    """LaserScan ranges -> beam end points in base_link (x, y arrays); laser = base_link -> laser (x, y, yaw)"""
    import numpy as np
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(r.size) + laser[2]
    idx = np.nonzero(np.isfinite(r) & (r > rng[0]) & (r < rng[1]))[0]
    if idx.size > n_max:
        idx = idx[np.linspace(0, idx.size - 1, n_max).round().astype(int)]
    return laser[0] + r[idx] * np.cos(a[idx]), laser[1] + r[idx] * np.sin(a[idx])


def _grid_scores(fm, bx, by, pose, along, across, yaws, interp):
    """scores of every pose pose (+) along / across (pose heading frame) x yaw offsets -> (scores, poses n x 3)"""
    import numpy as np
    x0, y0, t0 = pose
    AA, CC = np.meshgrid(along, across, indexing='ij')
    AA, CC = AA.ravel(), CC.ravel()
    px = x0 + AA * math.cos(t0) - CC * math.sin(t0)
    py = y0 + AA * math.sin(t0) + CC * math.cos(t0)
    sc, ps = [], []
    for dth in yaws:
        th = t0 + dth
        c, s = math.cos(th), math.sin(th)
        X = px[:, None] + (bx * c - by * s)[None, :]
        Y = py[:, None] + (bx * s + by * c)[None, :]
        sc.append(fm.score(X, Y, interp))
        ps.append(np.c_[px, py, np.full(px.size, th)])
    return np.concatenate(sc), np.concatenate(ps)


def refine_pose(fm, bx, by, pose, iters=15):
    """Gauss-Newton on the bilinear signed distance field (residual = signed distance of each beam end point to the
    wall surface; beams at the truncation have no gradient and drop out), damped, steps capped at 5 cm / 1 deg
    -> (score, pose)"""
    import numpy as np
    x, y, t = pose
    for _ in range(iters):
        c, s = math.cos(t), math.sin(t)
        X, Y = x + bx * c - by * s, y + bx * s + by * c
        d, gx, gy = fm.sample(X, Y)
        J = np.c_[gx, gy, gx * (-bx * s - by * c) + gy * (bx * c - by * s)]
        H = J.T @ J + np.diag([1e-3, 1e-3, 1e-3])
        dx = -np.linalg.solve(H, J.T @ d)
        dx[:2] = np.clip(dx[:2], -0.05, 0.05)
        dx[2] = float(np.clip(dx[2], -math.radians(1.0), math.radians(1.0)))
        x, y, t = x + dx[0], y + dx[1], t + dx[2]
        if abs(dx[0]) < 1e-4 and abs(dx[1]) < 1e-4 and abs(dx[2]) < 1e-4:
            break
    c, s = math.cos(t), math.sin(t)
    return float(fm.score((x + bx * c - by * s)[None, :], (y + bx * s + by * c)[None, :], True)[0]), \
        (float(x), float(y), float(_wrap(t)))


def scan_fit(fm, bx, by, pose, along_m=ARM_FIT_ALONG_M, across_m=ARM_FIT_ACROSS_M, yaw_deg=ARM_FIT_YAW_DEG,
             step_m=0.1, step_deg=2.0, top=3):
    """best pose of the scan points (bx, by in base_link) on fm near pose (x, y, yaw): coarse grid (step_m /
    step_deg, nearest cell) over +-along_m (pose heading) x +-across_m x +-yaw_deg, the top distinct candidates
    refined by Gauss-Newton on the bilinear distance transform (refine_pose), the best one polished on a bilinear
    grid (+-2 cm in 1 cm, +-0.75 deg in 0.25 deg; the minimum is flat in yaw) -> (score, (x, y, yaw))"""
    import numpy as np

    def ax(half, step):
        n = int(round(half / step))
        return np.arange(-n, n + 1) * step
    sc, ps = _grid_scores(fm, bx, by, pose, ax(along_m, step_m), ax(across_m, step_m),
                          np.radians(ax(yaw_deg, step_deg)), False)
    cands = []
    for k in np.argsort(sc, kind='stable'):
        if all(math.hypot(ps[k, 0] - q[0], ps[k, 1] - q[1]) > 1.5 * step_m or
               abs(_wrap(ps[k, 2] - q[2])) > math.radians(1.5 * step_deg) for q in cands):
            cands.append(tuple(ps[k]))
        if len(cands) >= top:
            break
    best = (float('inf'), None)
    for c in cands:
        r = refine_pose(fm, bx, by, c)
        if r[0] < best[0]:
            best = r
    s2, p2 = _grid_scores(fm, bx, by, best[1], ax(0.02, 0.01), ax(0.02, 0.01), np.radians(ax(0.75, 0.25)), True)
    k = int(np.argmin(s2))
    if s2[k] < best[0]:
        best = (float(s2[k]), (float(p2[k, 0]), float(p2[k, 1]), float(_wrap(p2[k, 2]))))
    return best


def load_line(csv_path):
    """23 Dec: race line CSV (x, y[, curvature]) -> dict(x, y, th, s, L, k) closed; th = heading to the next point"""
    import csv
    import numpy as np
    rows = list(csv.DictReader(open(csv_path)))
    x = np.array([float(r['x']) for r in rows])
    y = np.array([float(r['y']) for r in rows])
    d = np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]]))
    th = np.arctan2(np.roll(y, -1) - y, np.roll(x, -1) - x)
    if rows and 'curvature' in rows[0]:
        k = np.array([float(r['curvature']) for r in rows])
    else:
        k = np.array([_wrap(a) for a in np.diff(np.r_[th, th[0]])]) / np.maximum(d, 1e-6)
    return dict(x=x, y=y, th=th, s=np.r_[0.0, np.cumsum(d)[:-1]], L=float(d.sum()), k=np.abs(k))


def line_bend(line, s0, win=LOCATE_BEND_WIN_M):
    """max |curvature| of the line within +-win of s0 (closed)"""
    import numpy as np
    dd = np.abs(line['s'] - s0)
    return float(line['k'][np.minimum(dd, line['L'] - dd) <= win].max())


def _on_line(line, pose):
    """pose -> (s, lateral m (+ left), heading - line heading deg) of the nearest line point"""
    import numpy as np
    i = int(np.argmin(np.hypot(line['x'] - pose[0], line['y'] - pose[1])))
    c, sn = math.cos(line['th'][i]), math.sin(line['th'][i])
    dx, dy = pose[0] - line['x'][i], pose[1] - line['y'][i]
    return (float(line['s'][i]) + dx * c + dy * sn) % line['L'], -dx * sn + dy * c, \
        math.degrees(_wrap(pose[2] - line['th'][i]))


def line_locate(fm, scan, line, laser=(0.0, 0.0, 0.0)):
    """23 Dec automatic start: where on the race line is the car? scan = (ranges, angle_min, angle_increment).
    Coarse grid over the whole line (every LOCATE_STEP_M, +-LOCATE_LAT_M across, +-LOCATE_YAW_DEG), the
    LOCATE_TOP best distinct candidates refined (scan_fit), then: ok = fit <= LOCATE_MAX_SCORE, the best competitor
    >= LOCATE_SEP_M along away worse by >= LOCATE_MIN_MARGIN, on the line (|lateral| <= LOCATE_MAX_LAT_M, |heading|
    <= LOCATE_MAX_DYAW_DEG) and in a bend (line_bend >= LOCATE_BEND_K). -> dict(ok, why, text, detail, pose, s,
    lat, dyaw, score, margin, second_s, bend, cpu_ms)"""
    import numpy as np
    t0 = time.process_time()
    if fm is None or scan is None:
        why = 'no %s' % ('/map' if fm is None else '/scan')
        return dict(ok=False, why=why, text='AUTO START refused: ' + why, detail=why)
    bx, by = scan_points(scan[0], scan[1], scan[2], laser)
    if bx.size < 30:
        why = 'only %d usable /scan beams' % bx.size
        return dict(ok=False, why=why, text='AUTO START refused: ' + why, detail=why)
    s_all, L = line['s'], line['L']
    keep = [0]
    for i in range(1, len(s_all)):
        if s_all[i] - s_all[keep[-1]] >= LOCATE_STEP_M - 1e-9:
            keep.append(i)
    k = np.array(keep)
    X0, Y0, T0, S0 = line['x'][k], line['y'][k], line['th'][k], s_all[k]
    lats = np.arange(-LOCATE_LAT_M, LOCATE_LAT_M + 1e-9, LOCATE_LAT_STEP_M)
    yaws = np.radians(np.arange(-LOCATE_YAW_DEG, LOCATE_YAW_DEG + 1e-9, LOCATE_YAW_STEP_DEG))
    sub = np.linspace(0, bx.size - 1, min(LOCATE_COARSE_BEAMS, bx.size)).round().astype(int)
    cx, cy = bx[sub], by[sub]
    P, SC = [], []
    for dl in lats:
        px, py = X0 - dl * np.sin(T0), Y0 + dl * np.cos(T0)
        for dth in yaws:
            th = T0 + dth
            c, sn = np.cos(th), np.sin(th)
            SC.append(fm.score(px[:, None] + c[:, None] * cx[None] - sn[:, None] * cy[None],
                               py[:, None] + sn[:, None] * cx[None] + c[:, None] * cy[None], False))
            P.append(np.c_[px, py, th, S0])
    SC, P = np.concatenate(SC), np.concatenate(P)
    cands = []
    for j in np.argsort(SC, kind='stable'):
        if all(min(abs(P[j, 3] - q[3]), L - abs(P[j, 3] - q[3])) > LOCATE_NMS_M for q in cands):
            cands.append(P[j])
        if len(cands) >= LOCATE_TOP:
            break
    out = []
    for q in cands:
        sc, pose = scan_fit(fm, bx, by, (q[0], q[1], q[2]), 0.10, 0.10, 3.0, 0.05, 1.0)
        out.append((sc, pose) + _on_line(line, pose))
    out.sort(key=lambda r: r[0])
    sc, pose, s0, lat, dyaw = out[0]
    sec = next((r for r in out[1:] if min(abs(r[2] - s0), L - abs(r[2] - s0)) > LOCATE_SEP_M), None)
    margin = (sec[0] - sc) if sec else float('inf')
    bend = line_bend(line, s0)
    why = None
    if sc > LOCATE_MAX_SCORE:
        why = 'the scan does not fit the map anywhere on the line (best %.4f > %.3f): is this the right map?' % (
            sc, LOCATE_MAX_SCORE)
    elif abs(lat) > LOCATE_MAX_LAT_M or abs(dyaw) > LOCATE_MAX_DYAW_DEG:
        why = 'not on the race line (%.2f m across, %.1f deg): put it on the line, pointing along it' % (lat, dyaw)
    elif margin < LOCATE_MIN_MARGIN:
        why = 'ambiguous: s %.2f and s %.2f fit almost the same (margin %.4f < %.3f)' % (s0, sec[2], margin,
                                                                                      LOCATE_MIN_MARGIN)
    elif bend < LOCATE_BEND_K:
        why = 'on a straight (s %.2f, |curvature| %.2f < %.2f within %.1f m): the scan cannot fix the place along ' \
              'the lane there' % (s0, bend, LOCATE_BEND_K, LOCATE_BEND_WIN_M)
    r = dict(ok=why is None, why=why, pose=[round(v, 4) for v in pose], s=round(s0, 3), lat=round(lat, 3),
             dyaw=round(dyaw, 2), score=round(sc, 4), margin=round(margin, 4) if sec else None,
             second_s=round(sec[2], 2) if sec else None, bend=round(bend, 3),
             cpu_ms=round(1000.0 * (time.process_time() - t0), 1))
    r['detail'] = ('s %.2f m (x %.3f y %.3f yaw %.1f deg) lateral %+.2f m heading %+.1f deg fit %.4f margin %s '
                   '(competitor s %s) bend %.2f' % (s0, pose[0], pose[1], math.degrees(pose[2]), lat, dyaw, sc,
                                                    r['margin'], r['second_s'], bend))
    r['text'] = ('AUTO START: car found at ' + r['detail'] if why is None else
                 'AUTO START refused: %s. Move the car to a bend of the line (or use the tape / SESSION_START_S), '
                 'then options again. [%s]' % (why, r['detail']))
    return r


class AutoStart:
    """23 Dec automatic start, the options presses while IDLE. 1st press: line_locate; found -> seed AMCL there
    (AUTO_START_LOCATED), no arming; refused -> AUTO_START_REFUSED, no arming. 2nd press: AMCL within
    LOCATE_AGREE_M / LOCATE_AGREE_DEG of the seed (and the seed younger than LOCATE_SEED_TTL_S) -> AUTO_START_AMCL_OK
    and the press arms as usual; else it searches again. After that, every later press arms as usual (AMCL keeps
    track while the stack runs). press() -> (arm this press, seed pose or None, event or None, detail)"""

    def __init__(self, line, laser=(0.0, 0.0, 0.0), say=print):
        self.line, self.laser, self.say = line, tuple(laser), say
        self.seed = None
        self.done = False

    def press(self, now, fm, scan, scan_age, amcl):
        if self.done:
            return True, None, None, ''
        if self.seed is not None and now - self.seed[1] <= LOCATE_SEED_TTL_S and amcl is not None:
            sx, sy, st = self.seed[0]
            d, dy = math.hypot(amcl[0] - sx, amcl[1] - sy), math.degrees(abs(_wrap(amcl[2] - st)))
            det = 'AMCL (%.3f, %.3f, %.1f deg) vs seed (%.3f, %.3f, %.1f deg): %.3f m / %.1f deg' % (
                amcl[0], amcl[1], math.degrees(amcl[2]), sx, sy, math.degrees(st), d, dy)
            if d <= LOCATE_AGREE_M and dy <= LOCATE_AGREE_DEG:
                self.done = True
                self.say('AUTO START: %s -> arming' % det)
                return True, None, 'AUTO_START_AMCL_OK', det
            self.say('AUTO START: AMCL not at the seed (%s): searching again' % det)
        if scan is not None and (scan_age is None or scan_age > ARM_FIT_SCAN_TTL_S):
            scan = None
        r = line_locate(fm, scan, self.line, self.laser)
        self.say(('\a\n' if not r['ok'] else '') + '%s (%.0f ms)' % (r['text'], r.get('cpu_ms', 0.0)))
        if not r['ok']:
            self.seed = None
            return False, None, 'AUTO_START_REFUSED', r['detail']
        self.seed = (tuple(r['pose']), now)
        self.say('AUTO START: AMCL seeded there (std %.2f m / %.0f deg). Check the PP status line, then options '
                 'again to arm.' % (LOCATE_SEED_STD_M, LOCATE_SEED_STD_DEG))
        return False, tuple(r['pose']), 'AUTO_START_LOCATED', r['detail']


def loc_check_on(driver, max_m):
    """21 Dec (B1): the check runs with the drivers that follow the AMCL pose and arm_scan_check_m > 0. 24 Dec: also with
    behavior. 23 Dec: 4 runs were armed after the car was carried back to the tape, AMCL still 4.4-5.3 m further on: the
    planner saw every wall as a box and stood in STOP. This check refuses those 4 starts (replayed)"""
    return driver in ('pure_pursuit', 'behavior') and float(max_m) > 0.0


def arm_scan_check(fm, scan, amcl, max_m=ARM_SCAN_CHECK_M, max_deg=ARM_SCAN_CHECK_DEG, scan_age=0.0,
                   laser=(0.0, 0.0, 0.0), wide=True):
    """21 Dec (B1): the pre-arm localization check. fm = FitMap of /map (None = no map), scan = (ranges, angle_min,
    angle_increment) of the newest /scan (None = none) received scan_age s ago, amcl = (x, y, yaw) of the current
    /amcl_shadow/pose (None = none). ok = every input present and the best scan fit within max_m and max_deg of
    AMCL. -> dict(ok, text (printed), detail (events csv), amcl, fit, offset_m, along_m, across_m, dyaw_deg,
    score_amcl, score_fit, cpu_ms, wide (refusal only: where the scan puts the car within +-ARM_FIT_WIDE_M))"""
    t0 = time.process_time()
    missing = [n for n, v in (('/map', fm), ('/scan', scan), (AMCL_TOPIC, amcl)) if v is None]
    if scan is not None and scan_age > ARM_FIT_SCAN_TTL_S:
        missing.append('/scan (newest %.2f s old > %.1f s)' % (scan_age, ARM_FIT_SCAN_TTL_S))
    if missing:
        t = 'no %s: the scan-to-map check cannot run (session.sh race starts map_republisher + AMCL)' % ', '.join(
            missing)
        return dict(ok=False, text=t, detail=t)
    bx, by = scan_points(scan[0], scan[1], scan[2], laser)
    if bx.size < 30:
        t = 'only %d usable /scan beams (%.2f-%.1f m)' % (bx.size, ARM_FIT_RANGE_M[0], ARM_FIT_RANGE_M[1])
        return dict(ok=False, text=t, detail=t)
    ax_, ay_, at_ = (float(v) for v in amcl)
    c, s = math.cos(at_), math.sin(at_)
    s_amcl = float(fm.score((ax_ + bx * c - by * s)[None, :], (ay_ + bx * s + by * c)[None, :], True)[0])
    s_fit, (fx, fy, ft) = scan_fit(fm, bx, by, (ax_, ay_, at_))
    dx, dy = fx - ax_, fy - ay_
    along, across = dx * c + dy * s, -dx * s + dy * c
    off, dyaw = math.hypot(dx, dy), math.degrees(_wrap(ft - at_))
    ok = off <= max_m and abs(dyaw) <= max_deg
    r = dict(ok=bool(ok), amcl=[round(ax_, 3), round(ay_, 3), round(math.degrees(at_), 2)],
             fit=[round(fx, 3), round(fy, 3), round(math.degrees(ft), 2)], offset_m=round(off, 3),
             along_m=round(along, 3), across_m=round(across, 3), dyaw_deg=round(dyaw, 2),
             score_amcl=round(s_amcl, 4), score_fit=round(s_fit, 4), beams=int(bx.size), wide=None)
    if not ok and wide:
        sw, pw = scan_fit(fm, bx[::2], by[::2], (ax_, ay_, at_), ARM_FIT_WIDE_M, ARM_FIT_WIDE_M, 21.0, 0.2, 3.0)
        r['wide'] = dict(pose=[round(pw[0], 3), round(pw[1], 3), round(math.degrees(pw[2]), 2)], score=round(sw, 4),
                         offset_m=round(math.hypot(pw[0] - ax_, pw[1] - ay_), 3),
                         dyaw_deg=round(math.degrees(_wrap(pw[2] - at_)), 2))
    r['cpu_ms'] = round(1000.0 * (time.process_time() - t0), 1)
    r['detail'] = ('amcl (%.3f, %.3f, %.2f deg) fit (%.3f, %.3f, %.2f deg) offset %.3f m (along %+.3f across %+.3f) '
                   'yaw %+.2f deg score amcl %.4f fit %.4f (limits %.2f m / %.1f deg)%s'
                   % (ax_, ay_, math.degrees(at_), fx, fy, math.degrees(ft), off, along, across, dyaw, s_amcl, s_fit,
                      max_m, max_deg, '' if r['wide'] is None else ' wide search: (%.3f, %.3f, %.2f deg) %.3f m / '
                      '%+.2f deg from amcl, score %.4f' % tuple(r['wide']['pose'] + [r['wide']['offset_m'],
                                                                                     r['wide']['dyaw_deg'],
                                                                                     r['wide']['score']])))
    if ok:
        r['text'] = 'localization check OK: ' + r['detail']
    else:
        r['text'] = ('AMCL disagrees with the scan: %s. The car is not where AMCL thinks: put it back on the start '
                     'mark (or restart the phase: session.sh stop, session.sh race ...), then options again'
                     % r['detail'])
    return r


class LocCheck:
    """21 Dec (B1): the supervisor's inputs for the pre-arm check (newest /scan, /amcl_shadow/pose, /map; the ROS
    callbacks call on_*, thread-safe) and the check itself. The FitMap is rebuilt only when the grid changes."""

    def __init__(self, max_m=ARM_SCAN_CHECK_M, max_deg=ARM_SCAN_CHECK_DEG, laser=(0.0, 0.0, 0.0), say=print):
        self.max_m, self.max_deg, self.laser, self.say = float(max_m), float(max_deg), tuple(laser), say
        self.lock = threading.Lock()
        self.scan = self.scan_at = self.amcl = self.map_msg = None
        self.fm, self.map_key = None, None

    def on_scan(self, msg, now):
        with self.lock:
            self.scan, self.scan_at = msg, now

    def on_amcl(self, msg):
        q = msg.pose.pose.orientation
        with self.lock:
            self.amcl = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                         2.0 * math.atan2(q.z, q.w))

    def on_map(self, msg):
        with self.lock:
            self.map_msg = msg

    def has_map(self):
        with self.lock:
            return self.map_msg is not None

    def fitmap(self):
        """FitMap of the newest /map (rebuilt when its size, origin or cells change) or None"""
        import zlib
        import numpy as np
        with self.lock:
            mm = self.map_msg
        if mm is None:
            return None
        i = mm.info
        key = (int(i.width), int(i.height), round(float(i.resolution), 6), round(float(i.origin.position.x), 4),
               round(float(i.origin.position.y), 4), zlib.crc32(np.asarray(mm.data, dtype=np.int8).tobytes()))
        if key != self.map_key:
            t0 = time.process_time()
            self.fm, self.map_key = FitMap.from_msg(mm), key
            self.say('localization check: /map %dx%d at %.3f m prepared (%.0f ms)'
                     % (i.width, i.height, i.resolution, 1000 * (time.process_time() - t0)))
        return self.fm

    def check(self, now):
        """the check for this options press -> arm_scan_check dict (printed)"""
        fm = self.fitmap()
        with self.lock:
            sc, sc_at, am = self.scan, self.scan_at, self.amcl
        scan = None if sc is None else (sc.ranges, float(sc.angle_min), float(sc.angle_increment))
        r = arm_scan_check(fm, scan, am, self.max_m, self.max_deg, (now - sc_at) if sc_at is not None else 0.0,
                           self.laser)
        self.say(('%s (%.0f ms)' % (r['text'], r.get('cpu_ms', 0.0))) if r['ok'] else
                 '\a\nLOCALIZATION_MISMATCH: %s (%.0f ms)' % (r['text'], r.get('cpu_ms', 0.0)))
        return r


def _synthetic_fit_map(res=0.05):
    """21 Dec (B1) self-test: an 8 x 5 m room with an island and two boxes (asymmetric) -> FitMap"""
    import numpy as np
    W, H = int(10 / res), int(7 / res)
    ox, oy = -5.0, -3.5
    X, Y = np.meshgrid(ox + (np.arange(W) + 0.5) * res, oy + (np.arange(H) + 0.5) * res)
    occ = (np.abs(X) > 4.0) | (np.abs(Y) > 2.5)                      # walls (outside the room = solid)
    occ &= (np.abs(X) < 4.1) & (np.abs(Y) < 2.6)                     # 10 cm thick
    occ |= (np.abs(X) < 2.0) & (np.abs(Y) < 0.6) & ~((np.abs(X) < 1.9) & (np.abs(Y) < 0.5))   # island outline
    occ |= (np.abs(X - 3.3) < 0.2) & (np.abs(Y - 1.9) < 0.3)         # box, north-east corner
    occ |= (np.abs(X + 2.8) < 0.15) & (np.abs(Y + 2.2) < 0.15)       # box, south-west
    return FitMap(occ, res, (ox, oy))


def _synthetic_scan(fm, pose, laser=(0.215, 0.0, 0.0), n=1440, rmax=12.0, noise=0.01, seed=3):
    """ray cast of fm.occ from pose (base_link) -> ranges (inf = no return; LiDAR fov -135.75 .. 134.25 deg)"""
    import numpy as np
    rng = np.random.default_rng(seed)
    x, y, th = pose
    lx, ly = x + laser[0] * math.cos(th) - laser[1] * math.sin(th), y + laser[0] * math.sin(th) + laser[1] * math.cos(th)
    ang = -math.pi + 2 * math.pi / n * np.arange(n)
    steps = np.arange(0.02, rmax, 0.01)
    a = th + laser[2] + ang
    PX, PY = lx + steps[None, :] * np.cos(a)[:, None], ly + steps[None, :] * np.sin(a)[:, None]
    i, j = np.floor((PX - fm.ox) / fm.res).astype(int), np.floor((PY - fm.oy) / fm.res).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < fm.w) & (j < fm.h)
    hit = ok & fm.occ[np.clip(j, 0, fm.h - 1), np.clip(i, 0, fm.w - 1)]
    r = np.where(hit.any(axis=1), steps[np.argmax(hit, axis=1)], np.inf) + rng.normal(0, noise, n)
    deg = np.degrees(ang)
    r[(deg < -135.75) | (deg > 134.25)] = np.inf
    return r, -math.pi, 2 * math.pi / n


def self_test_21dec_loc():
    """21 Dec (B1): pre-arm localization check on a synthetic room: AMCL right -> OK; 2 m along / 0.25 m across /
    6 deg off -> LOCALIZATION_MISMATCH (the wide search finds the car); missing or stale inputs refused; state machine"""
    laser = (0.215, 0.0, 0.0)
    fm = _synthetic_fit_map()
    truth = (-1.0, -1.55, math.radians(3.0))                      # on the south straight, heading east
    scan = _synthetic_scan(fm, truth, laser)
    r = arm_scan_check(fm, scan, truth, laser=laser)
    assert r['ok'] and r['offset_m'] < 0.03 and abs(r['dyaw_deg']) < 0.5 and r['wide'] is None, r['detail']
    near = arm_scan_check(fm, scan, (truth[0] + 0.08, truth[1] - 0.05, truth[2] + math.radians(2.0)), laser=laser)
    assert near['ok'] and abs(near['fit'][0] - truth[0]) < 0.03 and abs(near['fit'][1] - truth[1]) < 0.03, near['detail']
    far = arm_scan_check(fm, scan, (truth[0] + 2.0, truth[1], truth[2]), laser=laser)     # 154911-like: 2 m along
    assert not far['ok'] and far['offset_m'] > 0.15, far['detail']
    assert far['wide'] and abs(far['wide']['offset_m'] - 2.0) < 0.1, far['wide']
    assert 'LOCALIZATION' not in far['text'] and 'start mark' in far['text']
    lat = arm_scan_check(fm, scan, (truth[0], truth[1] + 0.25, truth[2]), laser=laser)
    assert not lat['ok'] and abs(lat['across_m'] + 0.25) < 0.04, lat['detail']
    yaw = arm_scan_check(fm, scan, (truth[0], truth[1], truth[2] + math.radians(6.0)), laser=laser)
    assert not yaw['ok'] and abs(yaw['dyaw_deg'] + 6.0) < 0.6 and yaw['offset_m'] < 0.1, yaw['detail']
    assert arm_scan_check(fm, scan, (truth[0], truth[1], truth[2] + math.radians(6.0)), 0.15, 7.0, laser=laser)['ok']
    for args, want in (((None, scan, truth), 'no /map'), ((fm, None, truth), 'no /scan'),
                       ((fm, scan, None), 'no ' + AMCL_TOPIC)):
        m = arm_scan_check(*args, laser=laser)
        assert not m['ok'] and want in m['text'], m['text']
    stale = arm_scan_check(fm, scan, truth, scan_age=1.0, laser=laser)
    assert not stale['ok'] and 'old' in stale['text'], stale['text']
    blind = arm_scan_check(fm, ([float('inf')] * len(scan[0]), scan[1], scan[2]), truth, laser=laser)
    assert not blind['ok'] and 'usable' in blind['text']
    assert loc_check_on('pure_pursuit', 0.15) and not loc_check_on('pure_pursuit', 0.0) and \
        loc_check_on('behavior', 0.15) and not loc_check_on('behavior', 0.0) and \
        not loc_check_on('reactive', 0.15)
    # state machine: a failed check refuses the options press (event LOCALIZATION_MISMATCH, no AUTO request)
    m = AutoHold()
    assert m.step(0.0, None, False, 'n', dict(mode='STOP'), None, far) == (False, None) and m.state == 'IDLE'
    assert m.events[-1]['event'] == 'LOCALIZATION_MISMATCH' and 'LOCALIZATION_MISMATCH' in m.message
    assert m.step(0.1, None, False, 'n', dict(mode='STOP'), None, r) == (False, 'AUTO') and m.state == 'REQUESTED'
    assert [e['event'] for e in m.events[-2:]] == ['LOCALIZATION_OK', 'AUTO_REQUEST']
    m2 = AutoHold()                                               # check off (None): unchanged behaviour
    assert m2.step(0.0, None, False, 'n', dict(mode='STOP')) == (False, 'AUTO') and \
        [e['event'] for e in m2.events] == ['AUTO_REQUEST']
    m3 = AutoHold()                                               # R1 held: refused for R1 first, no event
    assert m3.step(0.0, None, True, 'n', dict(mode='STOP'), None, far) == (False, None) and not m3.events
    # LocCheck = the node side: real nav_msgs / sensor_msgs / geometry_msgs objects when ROS is sourced
    import numpy as np
    try:
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import LaserScan
        kind = 'ROS messages'
    except ImportError:
        from types import SimpleNamespace as NS
        kind = 'plain objects (ROS not sourced)'

        def OccupancyGrid():
            return NS(info=NS(width=0, height=0, resolution=0.0, origin=NS(position=NS(x=0.0, y=0.0, z=0.0),
                                                                        orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
                      data=[])

        def LaserScan():
            return NS(ranges=[], angle_min=0.0, angle_increment=0.0)

        def PoseWithCovarianceStamped():
            return NS(pose=NS(pose=NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))))
    grid = OccupancyGrid()
    grid.info.width, grid.info.height, grid.info.resolution = fm.w, fm.h, fm.res
    grid.info.origin.position.x, grid.info.origin.position.y = fm.ox, fm.oy
    grid.data = [int(v) for v in np.where(fm.occ, 100, 0).astype(np.int8).ravel()]
    ls = LaserScan()
    ls.angle_min, ls.angle_increment = float(scan[1]), float(scan[2])
    ls.ranges = [float(v) for v in scan[0]]

    def pose_msg(x, y, th):
        pm = PoseWithCovarianceStamped()
        pm.pose.pose.position.x, pm.pose.pose.position.y = float(x), float(y)
        pm.pose.pose.orientation.z, pm.pose.pose.orientation.w = math.sin(th / 2.0), math.cos(th / 2.0)
        return pm
    said = []
    lc = LocCheck(0.15, 4.0, laser, said.append)
    assert not lc.check(10.0)['ok'] and 'no /map, /scan, ' + AMCL_TOPIC in said[-1]
    lc.on_map(grid)
    lc.on_scan(ls, 10.0)
    lc.on_amcl(pose_msg(*truth))
    ok = lc.check(10.1)
    assert ok['ok'] and ok['offset_m'] < 0.03 and said[-1].startswith('localization check OK'), said[-1]
    assert sum('prepared' in t for t in said) == 1
    lc.on_amcl(pose_msg(truth[0] + 2.0, truth[1], truth[2]))
    bad = lc.check(10.2)
    assert not bad['ok'] and said[-1].startswith('\a\nLOCALIZATION_MISMATCH: AMCL disagrees'), said[-1]
    assert not lc.check(11.0)['ok'] and 'old' in said[-1]                   # the scan is 1.0 s old by now
    grid2 = OccupancyGrid()                                                  # republished, same cells: no rebuild
    grid2.info, grid2.data = grid.info, list(grid.data)
    lc.on_map(grid2)
    lc.on_scan(ls, 12.0)
    lc.on_amcl(pose_msg(*truth))
    assert lc.check(12.0)['ok'] and sum('prepared' in t for t in said) == 1
    grid2.data[0] = 100                                                      # changed cells: rebuilt
    lc.on_map(grid2)
    assert lc.check(12.0)['ok'] and sum('prepared' in t for t in said) == 2
    print('PASS: 21 Dec B1 pre-arm localization check (synthetic room): AMCL on the car -> OK (fit %.3f m / %.2f deg);'
          % (r['offset_m'], r['dyaw_deg']))
    print('      2 m along -> REFUSED %.2f m (wide search %.2f m), 0.25 m across -> REFUSED, 6 deg -> REFUSED (7 deg limit: OK);'
          % (far['offset_m'], far['wide']['offset_m']))
    print('      no map / scan / AMCL, stale scan, no usable beams -> REFUSED; LOCALIZATION_MISMATCH keeps IDLE (no AUTO);')
    print('      LOCALIZATION_OK then AUTO_REQUEST; check off / reactive driver = unchanged. cpu %.0f ms (pass), %.0f ms (refusal + wide)'
          % (r['cpu_ms'], far['cpu_ms']))
    print('      LocCheck (node side, %s): OccupancyGrid / LaserScan / PoseWithCovarianceStamped -> OK / MISMATCH printed,'
          % kind)
    print('      missing inputs, stale scan; the map is prepared once and again only when its cells change.')


def self_test_21dec_stop():
    """21 Dec (G): the mux snapshot next to the latch name (161827's real snapshot, trimmed)"""
    snap = {"recorded_unix_s": 1797772744.471, "stop_reason": "LATCH_STOP_FRONT_SCAN_NOT_CLEAR",
            "mode_before_tick": "AUTO_ACTIVE", "proposed_speed_mps": 2.3751, "proposed_steer_rad": -0.0262,
            "scan_fresh": True, "scan_reason": "OBSTACLE_NEAR", "nearest_front_m": 0.74,
            "path_reason": "MEASURED_OBSTACLE_IN_SWEPT_PATH", "nearest_path_obstacle_m": 1.365,
            "blocking_return_count": 10, "closest_blocking_returns": [
                {"distance_m": 1.39, "angle_deg": 2.25}, {"distance_m": 1.365, "angle_deg": 2.5}],
            "swept_known_fraction": 0.9957}
    mux = dict(mode='STOP', last_stop_reason='LATCH_STOP_FRONT_SCAN_NOT_CLEAR', last_stop_snapshot=snap)
    t = stop_snapshot_text(mux, 1797772744.6)
    want = ('path MEASURED_OBSTACLE_IN_SWEPT_PATH, nearest obstacle 1.36 m at +2.5 deg, 10 blocking returns, front '
            '0.74 m (OBSTACLE_NEAR), proposed 2.38 m/s / -0.026 rad, swept known 99.6 %, mode before AUTO_ACTIVE')
    assert t == want, t
    assert stop_snapshot_text(mux, 1797772750.0).endswith('snapshot 5.5 s old')
    assert stop_snapshot_text(dict(mux, last_stop_reason='AUTO_HOLD_RELEASED_OR_STALE'), 0) == ''   # other latch
    assert stop_snapshot_text(dict(mode='STOP', last_stop_reason='X'), 0) == '' and stop_snapshot_text(None) == ''
    m = AutoHold()
    m.step(0.0, None, False, 'n', dict(mode='STOP'))
    m.step(0.1, None, False, None, dict(mode='AUTO_READY'))
    m.step(0.2, None, True, None, dict(mode='AUTO_ACTIVE'))
    assert m.step(0.3, None, True, None, mux) == (False, None) and m.state == 'IDLE'
    e = m.events[-1]
    assert e['event'] == 'MUX_STOP' and e['detail'].startswith('LATCH_STOP_FRONT_SCAN_NOT_CLEAR | path MEASURED_'), e
    assert e['detail'].split(' | ')[0] == 'LATCH_STOP_FRONT_SCAN_NOT_CLEAR'
    assert m.message.startswith('MUX STOP: LATCH_STOP_FRONT_SCAN_NOT_CLEAR (path MEASURED_OBSTACLE_IN_SWEPT_PATH, '
                                'nearest obstacle 1.36 m at +2.5 deg')
    m2 = AutoHold()                                   # no snapshot: the 2 Dec text and detail, unchanged
    m2.step(0.0, None, False, 'n', dict(mode='STOP'))
    m2.step(0.1, None, False, None, dict(mode='AUTO_READY'))
    m2.step(0.2, None, False, None, dict(mode='STOP', last_stop_reason='AUTO_HOLD_RELEASED_OR_STALE'))
    assert m2.events[-1]['detail'] == 'AUTO_HOLD_RELEASED_OR_STALE' and \
        m2.message == 'MUX STOP: AUTO_HOLD_RELEASED_OR_STALE. Release R1, options = re-arm'
    print('PASS: 21 Dec G: MUX_STOP detail = latch | mux snapshot (161827: %s); another latch\'s snapshot not used, '
          'older than 2 s marked; no snapshot = the old text.' % t)


def self_test_23dec():
    """23 Dec: R1 toggle, auto-resume state machine, ResumeCheck on synthetic scans / plans"""
    A, R = dict(mode='AUTO_READY'), dict(mode='AUTO_ACTIVE')
    # --- toggle: press = drive, press again = brake; arming still needs R1 released
    m = AutoHold('toggle')
    assert m.step(0.0, None, True, 'n', dict(mode='STOP')) == (False, None) and 'release R1' in m.message
    assert m.step(0.1, None, False, 'n', dict(mode='STOP')) == (False, 'AUTO')
    assert m.step(0.15, None, True, None, dict(mode='STOP')) == (False, None)       # pressed while REQUESTED: ignored
    assert m.step(0.2, None, True, None, A) == (False, None) and m.state == 'ARMED'  # still down: no new press
    assert m.step(0.3, None, False, None, A) == (False, None)
    assert m.step(0.4, None, True, None, A) == (True, None)                          # press -> drive
    assert m.step(0.5, None, False, None, R) == (True, None)                         # released: keeps driving
    assert m.step(5.0, None, False, None, R) == (True, None)
    assert m.step(5.1, None, True, None, R) == (False, None) and m.state == 'IDLE'   # press again -> brake
    assert m.events[-1]['event'] == 'R1_STOP' and 'pressed again' in m.message
    # toggle: controller lost while driving released -> stop; circle -> KILL; mux STOP -> IDLE, drive off
    m = AutoHold('toggle')
    m.step(0.0, None, False, 'n', None); m.step(0.1, None, False, None, A); m.step(0.2, None, True, None, A)
    assert m.step(0.3, None, False, None, R) == (True, None)
    assert m.step(0.4, 'PS4_LINK_LOST(x)', False, None, R) == (False, 'STOP') and m.state == 'IDLE'
    m.step(1.0, None, False, 'n', R); m.step(1.1, None, False, None, A); m.step(1.2, None, True, None, A)
    assert m.step(1.3, None, False, 'PS4_KILL', R)[0] is False and m.state == 'KILLED'
    m.step(2.0, None, False, 'n', R); m.step(2.1, None, False, None, A); m.step(2.2, None, True, None, A)
    assert m.step(2.3, None, False, None, dict(mode='STOP', last_stop_reason=AUTO_RESUME_LATCH)) == (False, None)
    assert m.state == 'IDLE' and not m.drive                                         # auto_resume off: as before
    assert m.step(2.4, None, False, 'KEY_w', dict(mode='STOP')) == (False, None) and m.state == 'IDLE'
    # --- auto-resume (toggle): guard stop -> wait -> clear -> AUTO -> drives on without a press
    G = dict(mode='STOP', last_stop_reason=AUTO_RESUME_LATCH)
    m = AutoHold('toggle', auto_resume=True)
    m.step(0.0, None, False, 'n', None); m.step(0.1, None, False, None, A); m.step(0.2, None, True, None, A)
    assert m.step(0.3, None, False, None, R) == (True, None)
    assert m.step(1.0, None, False, None, G) == (False, None) and m.state == 'RESUME_WAIT'
    assert m.step(2.0, None, False, None, G, resume_clear=True) == (False, None)      # standing < 2.5 s
    assert m.step(3.0, None, False, None, G, resume_clear=False) == (False, None)     # not clear yet
    assert m.step(3.6, None, False, None, G, resume_clear=True) == (False, 'AUTO') and m.state == 'REQUESTED'
    assert m.events[-1]['event'] == 'AUTO_RESUME'
    assert m.step(3.7, None, False, None, A) == (False, None) and m.state == 'ARMED'
    assert m.step(3.75, None, False, None, A) == (True, None)                         # drives again, no press
    assert m.step(3.8, None, False, None, R) == (True, None)
    assert m.step(9.0, None, True, None, R) == (False, None) and m.events[-1]['event'] == 'R1_STOP'
    # auto-resume: another latch (not the guard) -> IDLE as before; R1 press / controller lost / KILL cancel
    for stop, inp, end, ev in ((dict(mode='STOP', last_stop_reason='LATCH_STOP_DRIVE_REQUEST_STALE'), None, 'IDLE',
                                'MUX_STOP'),
                               (G, (True, None, None), 'IDLE', 'RESUME_CANCELLED'),
                               (G, (False, 'PS4_LINK_LOST(x)', None), 'IDLE', 'CONTROLLER_LOST'),
                               (G, (False, None, 'PS4_KILL'), 'KILLED', 'KILL')):
        m = AutoHold('toggle', auto_resume=True)
        m.step(0.0, None, False, 'n', None); m.step(0.1, None, False, None, A); m.step(0.2, None, True, None, A)
        m.step(0.3, None, False, None, R)
        m.step(1.0, None, False, None, stop)
        if inp:
            r1, prob, key = inp
            m.step(1.5, prob, r1, key, G, resume_clear=False)
            assert m.step(9.0, None, False, None, G, resume_clear=True)[1] != 'AUTO', ev    # never resumes
        assert m.state == end and m.events[-1]['event'] == ev, (m.state, m.events[-1])
    # auto-resume (hold mode): R1 still held = wait; released = cancel
    m = AutoHold('hold', auto_resume=True)
    m.step(0.0, None, False, 'n', None); m.step(0.1, None, False, None, A); m.step(0.2, None, True, None, A)
    m.step(1.0, None, True, None, G)
    assert m.state == 'RESUME_WAIT'
    assert m.step(4.0, None, True, None, G, resume_clear=True) == (False, 'AUTO')
    assert m.step(4.1, None, True, None, A) == (False, None) and m.state == 'ARMED'
    assert m.step(4.15, None, True, None, A) == (True, None)
    # --- ResumeCheck on synthetic scans: straight lane, walls at +-0.6 m; plan = the centre line
    import numpy as np
    from types import SimpleNamespace as NS

    def scan(boxes=(), walls=((-1.0, 0.6, 8.0, 0.6), (-1.0, -0.6, 8.0, -0.6))):
        n = 1440
        ang = -math.pi + np.arange(n) * 2 * math.pi / n
        r = np.full(n, np.inf)
        segs = list(walls)
        for (bx, by, h) in boxes:                       # square box, half size h, in the LiDAR frame
            segs += [(bx - h, by - h, bx + h, by - h), (bx + h, by - h, bx + h, by + h),
                     (bx + h, by + h, bx - h, by + h), (bx - h, by + h, bx - h, by - h)]
        dx, dy = np.cos(ang), np.sin(ang)
        for (x1, y1, x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            with np.errstate(divide='ignore', invalid='ignore'):
                t = (x1 * ey - y1 * ex) / den
                u = (x1 * dy - y1 * dx) / den
            ok = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
            r = np.where(ok & (t < r), t, r)
        return NS(angle_min=-math.pi, angle_increment=2 * math.pi / n, range_min=0.05, range_max=12.0,
                  ranges=list(r))

    table = ppg.load_brake_table(os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.realpath(__file__)))), 'config', 'real_car', 'brake_table.yaml'))
    rc = ResumeCheck(table, 15.0, 3.0)
    xs = np.arange(0.0, 3.05, 0.05)
    plan = (xs, np.zeros_like(xs), 'base_link')
    lx = ppg.LIDAR_X_M
    d = rc.evaluate(scan(), 0.05, plan, 0.05, 0.05)
    assert d['ok'], d
    d = rc.evaluate(scan(boxes=((1.6 - lx, 0.0, 0.1),)), 0.05, plan, 0.05, 0.05)   # box on the line 1.6 m ahead
    assert not d['ok'] and d['why'] == 'MEASURED_OBSTACLE_IN_SWEPT_PATH', d
    d = rc.evaluate(scan(boxes=((1.6 - lx, 0.45, 0.08),)), 0.05, plan, 0.05, 0.05)  # beside the line, outside
    assert d['ok'], d
    assert rc.evaluate(scan(), 0.05, None, 0, 0)['why'] == 'NO_PLAN'
    assert rc.evaluate(scan(), 0.5, plan, 0.05, 0.05)['why'] == 'NO_FRESH_SCAN'
    assert rc.evaluate(scan(), 0.05, plan, 0.5, 0.05)['why'].startswith('PLAN_STALE')
    assert rc.evaluate(scan(), 0.05, (xs[:10], xs[:10] * 0, 'base_link'), 0.05, 0.05)['why'] == \
        'PLAN_SHORTER_THAN_LENGTH'
    # a left bend: the line turns 90 deg after 1.0 m (R 0.8 m); the arc straight on would hit the outer wall at
    # x 2.0, the plan sweep stays inside
    th = np.linspace(0, math.pi / 2, 40)
    bx = np.concatenate([np.arange(0, 1.0, 0.05), 1.0 + 0.8 * np.sin(th), np.full(30, 1.8)])
    by = np.concatenate([np.zeros(20), 0.8 - 0.8 * np.cos(th), 0.8 + np.arange(30) * 0.05])
    walls = ((-1.0, -0.6, 1.0, -0.6), (1.0, -0.6, 2.4 - lx, 0.8), (2.4 - lx, 0.8, 2.4 - lx, 4.0),
             (-1.0, 0.6, 0.6 - lx, 0.6), (0.6 - lx, 0.6, 1.2 - lx, 0.9), (1.2 - lx, 0.9, 1.2 - lx, 4.0))
    d = rc.evaluate(scan(walls=walls), 0.05, (bx, by, 'base_link'), 0.05, 0.05)
    arc = ppg.swept_path_guard(scan(walls=walls), 3.0, 0.0, lookahead_travel_m=rc.length,
                               unknown_end_m=rc.length + 0.4)
    assert d['ok'] and arc['reason'] == 'MEASURED_OBSTACLE_IN_SWEPT_PATH', (d, arc['reason'])
    # update(): clear only after 1.0 s continuously
    rc = ResumeCheck(table, 15.0, 3.0)
    a = (scan(), 0.05, plan, 0.05, 0.05)
    assert rc.update(0.0, *a)[0] is False and rc.update(0.9, *a)[0] is False and rc.update(1.0, *a)[0] is True
    assert rc.update(1.1, scan(boxes=((1.6 - lx, 0.0, 0.1),)), 0.05, plan, 0.05, 0.05)[0] is False
    assert rc.update(1.5, *a)[0] is False and rc.update(2.5, *a)[0] is True
    print('PASS: 23 Dec R1 toggle (press = drive, press again = brake R1_STOP; arming with R1 released; link lost / '
          'KILL / mux STOP as before); auto-resume only after %s with drive on: waits %.1f s standing + %.1f s clear, '
          'then AUTO_RESUME and drives without a press; other latches, R1, link lost, KILL end it; hold mode too. '
          'ResumeCheck (15 A, 3.0 m/s, %.2f m along the plan): clear lane OK, box on the line refused, box beside it '
          'OK, bend: plan OK while the arc hits the outer wall; no plan / stale scan / stale or short plan refused.'
          % (AUTO_RESUME_LATCH, AUTO_RESUME_MIN_S, AUTO_RESUME_CLEAR_S, rc.length))


def self_test_23dec_autostart():
    """23 Dec automatic start on the synthetic room: a race line around the island (straights y = +-1.55, bends of
    radius 1.55 m at x = +-2.2); in a bend -> found within 0.1 m / 2 deg (also 0.35 m beside the line); on a
    straight -> refused; 0.7 m off the line -> refused; another map -> refused; AutoStart: press 1 seeds (no arming), press 2 with AMCL at the seed
    arms, with AMCL elsewhere searches again; later presses arm"""
    import os as _os
    import tempfile
    import numpy as np
    laser = (0.215, 0.0, 0.0)
    fm = _synthetic_fit_map()
    rows = []
    for x in np.arange(-2.2, 2.2, 0.05):                      # south straight, heading east
        rows.append((x, -1.55, 0.0))
    for a in np.arange(-math.pi / 2, math.pi / 2, 0.05 / 1.55):   # east bend (left turn)
        rows.append((2.2 + 1.55 * math.cos(a), 1.55 * math.sin(a), 1 / 1.55))
    for x in np.arange(2.2, -2.2, -0.05):                     # north straight, heading west
        rows.append((x, 1.55, 0.0))
    for a in np.arange(math.pi / 2, 3 * math.pi / 2, 0.05 / 1.55):  # west bend
        rows.append((-2.2 + 1.55 * math.cos(a), 1.55 * math.sin(a), 1 / 1.55))
    fd, csvp = tempfile.mkstemp(suffix='.csv')
    with _os.fdopen(fd, 'w') as fh:
        fh.write('x,y,curvature\n' + ''.join('%.4f,%.4f,%.4f\n' % r for r in rows))
    line = load_line(csvp)
    _os.unlink(csvp)
    assert abs(line['L'] - (2 * 4.4 + 2 * math.pi * 1.55)) < 0.15, line['L']
    bend = (2.2 + 1.55 * math.cos(math.radians(30)), 1.55 * math.sin(math.radians(30)), math.radians(120))
    r = line_locate(fm, _synthetic_scan(fm, bend, laser), line, laser)
    assert r['ok'] and math.hypot(r['pose'][0] - bend[0], r['pose'][1] - bend[1]) < 0.10 and \
        abs(_wrap(r['pose'][2] - bend[2])) < math.radians(2.0), r['text']
    west = (-2.2 + 1.55 * math.cos(math.radians(200)), 1.55 * math.sin(math.radians(200)), math.radians(290))
    w = line_locate(fm, _synthetic_scan(fm, west, laser, seed=5), line, laser)
    assert w['ok'] and math.hypot(w['pose'][0] - west[0], w['pose'][1] - west[1]) < 0.10, w['text']
    st = line_locate(fm, _synthetic_scan(fm, (-0.5, -1.55, 0.0), laser), line, laser)
    assert not st['ok'] and ('straight' in st['why'] or 'ambiguous' in st['why']), st['text']
    near = (bend[0] - 0.35 * math.cos(math.radians(30)), bend[1] - 0.35 * math.sin(math.radians(30)), bend[2])
    n_ = line_locate(fm, _synthetic_scan(fm, near, laser), line, laser)      # 0.35 m inside the line: found
    assert n_['ok'] and math.hypot(n_['pose'][0] - near[0], n_['pose'][1] - near[1]) < 0.10, n_['text']
    off = (bend[0] - 0.7 * math.cos(math.radians(30)), bend[1] - 0.7 * math.sin(math.radians(30)), bend[2])
    o = line_locate(fm, _synthetic_scan(fm, off, laser), line, laser)      # 0.7 m off: refused
    assert not o['ok'], o['text']
    other = _synthetic_fit_map()
    other.sd = np.full_like(other.sd, ARM_FIT_TRUNC_M)            # an empty map: nothing fits
    other._sd = np.pad(other.sd, 1, constant_values=ARM_FIT_TRUNC_M)
    assert not line_locate(other, _synthetic_scan(fm, bend, laser), line, laser)['ok']
    assert not line_locate(None, _synthetic_scan(fm, bend, laser), line, laser)['ok']
    assert not line_locate(fm, None, line, laser)['ok']
    said = []
    a = AutoStart(line, laser, said.append)
    sc = _synthetic_scan(fm, bend, laser)
    arm, seed, ev, _ = a.press(0.0, fm, sc, 0.05, (0.0, 0.0, 0.0))
    assert not arm and seed is not None and ev == 'AUTO_START_LOCATED' and 'options again' in said[-1]
    arm, seed2, ev, _ = a.press(5.0, fm, sc, 0.05, (seed[0] + 0.05, seed[1], seed[2] + 0.02))   # AMCL took it
    assert arm and seed2 is None and ev == 'AUTO_START_AMCL_OK'
    assert a.press(9.0, fm, None, None, None)[:3] == (True, None, None)    # done: later presses arm as usual
    b = AutoStart(line, laser, said.append)
    b.press(0.0, fm, sc, 0.05, None)
    arm, seed, ev, _ = b.press(3.0, fm, sc, 0.05, (0.0, 0.0, 0.0))          # AMCL elsewhere -> searches again
    assert not arm and ev == 'AUTO_START_LOCATED' and 'searching again' in ' '.join(said[-3:])
    arm, seed, ev, _ = b.press(4.0, fm, sc, 1.0, (0.0, 0.0, 0.0))           # stale scan -> refused
    assert not arm and seed is None and ev == 'AUTO_START_REFUSED'
    c = AutoStart(line, laser, said.append)
    arm, seed, ev, _ = c.press(0.0, fm, _synthetic_scan(fm, (-0.5, -1.55, 0.0), laser), 0.05, None)
    assert not arm and seed is None and ev == 'AUTO_START_REFUSED' and 'Move the car to a bend' in said[-1]
    print('PASS: 23 Dec automatic start: race line around the synthetic island; bends found within 0.1 m / 2 deg '
          '(east %.3f m, west %.3f m; %.0f ms); 0.35 m beside the line found; straight refused (%s); 0.7 m off the line, an empty map, no map / scan '
          'refused; AutoStart: press 1 seeds without arming, press 2 arms only with AMCL at the seed (else searches '
          'again), stale scan refused, later presses arm as usual'
          % (math.hypot(r['pose'][0] - bend[0], r['pose'][1] - bend[1]),
             math.hypot(w['pose'][0] - west[0], w['pose'][1] - west[1]), r['cpu_ms'], st['why'].split(':')[0]))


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
    assert auto_problems(st, drv, 1, ok, None, True, 12620.0, 8414.0, driver='behavior') == []       # 9 Dec
    assert 'start behavior_driver.py' in auto_problems(st, None, 1, ok, None, True, 12620.0, 8414.0,
                                                       driver='behavior')[0]
    assert DRIVERS['behavior']['tag'] == 'auto_behavior' and '/behavior_driver/status' in DRIVERS['behavior']['bag']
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
    self_test_21dec_loc()
    self_test_21dec_stop()
    self_test_23dec()
    self_test_23dec_autostart()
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
    with R1 held and joy_node autorepeating, then the hidraw reports stop -> CONTROLLER_LOST 'PS4_LINK_LOST(no
    report for 0.20 s)' at the same tick for LinkWatch (python) and RosLinkWatch (cpp, /ps4/hidraw_link messages);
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
    assert py and cpp and py[0] == cpp[0] and py[0][1] == 'PS4_LINK_LOST(no report for 0.20 s)', (py, cpp)
    assert abs(py[0][0] - (0.498 + ttl)) <= 0.021, py                  # within one 50 Hz supervisor tick
    dead = drive('cpp', 2.0, stop_msgs_at=0.5)                          # ps4_link_node dead, reports would go on
    assert dead and dead[0][1].startswith('PS4_LINK_LOST(no /ps4/hidraw_link message for 0.2'), dead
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
                self.loc = LocCheck(args.arm_scan_check_m, args.arm_scan_check_deg, (
                    float(vp.get(p, 'lidar.x_m')), float(vp.get(p, 'lidar.y_m')), float(vp.get(p, 'lidar.yaw_rad'))),
                    rt.say)
                self.rs_scan = self.rs_scan_at = self.rs_plan = None   # 23 Dec auto-resume inputs
                if args.auto_resume:
                    from sensor_msgs.msg import LaserScan as _Scan
                    from nav_msgs.msg import Path as _Path
                    self.create_subscription(_Scan, '/scan', self.on_rs_scan, qos_profile_sensor_data)
                    self.create_subscription(_Path, '/pure_pursuit/plan', self.on_rs_plan, 10)
                self.seed_pub = None
                if loc_check_on(args.driver, args.arm_scan_check_m) or args.start_locate:   # 21 Dec (B1) / 23 Dec
                    from geometry_msgs.msg import PoseWithCovarianceStamped
                    from nav_msgs.msg import OccupancyGrid
                    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
                    from sensor_msgs.msg import LaserScan
                    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                         reliability=ReliabilityPolicy.RELIABLE)   # amcl pose / map_republisher
                    self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
                    self.create_subscription(PoseWithCovarianceStamped, AMCL_TOPIC, self.on_amcl, latched)
                    self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
                    if args.start_locate:                   # 23 Dec automatic start: seeds AMCL
                        self.seed_pub = self.create_publisher(PoseWithCovarianceStamped, LOCATE_SEED_TOPIC, 10)
                        self._Pwcs = PoseWithCovarianceStamped

            def publish_seed(self, pose):                   # 23 Dec automatic start
                m = self._Pwcs()
                m.header.frame_id = LOCATE_FRAME
                m.header.stamp = self.get_clock().now().to_msg()
                m.pose.pose.position.x, m.pose.pose.position.y = float(pose[0]), float(pose[1])
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
                cov = [0.0] * 36
                cov[0] = cov[7] = LOCATE_SEED_STD_M ** 2
                cov[35] = math.radians(LOCATE_SEED_STD_DEG) ** 2
                m.pose.covariance = cov
                for _ in range(3):
                    self.seed_pub.publish(m)

            def on_scan(self, msg):
                self.loc.on_scan(msg, time.monotonic())

            def on_rs_scan(self, msg):                  # 23 Dec auto-resume
                with self.lock:
                    self.rs_scan, self.rs_scan_at = msg, time.monotonic()

            def on_rs_plan(self, msg):                  # 23 Dec auto-resume: (px, py, stamp ns, arrival, frame)
                ns = int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec)
                px = [p.pose.position.x for p in msg.poses]
                py = [p.pose.position.y for p in msg.poses]
                with self.lock:
                    self.rs_plan = (px, py, ns, time.monotonic(), msg.header.frame_id)

            def on_amcl(self, msg):
                self.loc.on_amcl(msg)

            def on_map(self, msg):
                self.loc.on_map(msg)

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
        # 21 Dec (B1): pre-arm localization check (pure_pursuit + arm_scan_check_m > 0)
        loc_on = loc_check_on(args.driver, args.arm_scan_check_m)
        if loc_on:
            t_map = time.monotonic() + 3.0
            while time.monotonic() < t_map and not node.loc.has_map():
                time.sleep(0.05)
            node.loc.fitmap()
        rt.say('pre-arm localization check: %s' % (
            'ON: at every options press the newest /scan is fitted to /map around %s (+-%.1f m along, +-%.1f m '
            'across, +-%.0f deg); arming refused (LOCALIZATION_MISMATCH) when the fit is > %.2f m or > %.1f deg from '
            'AMCL or an input is missing (--arm-scan-check-m / SESSION_ARM_SCAN_CHECK_M 0 = off)%s'
            % (AMCL_TOPIC, ARM_FIT_ALONG_M, ARM_FIT_ACROSS_M, ARM_FIT_YAW_DEG, args.arm_scan_check_m,
               args.arm_scan_check_deg, '' if node.loc.has_map() else '. NO /map YET (map_republisher?)')
            if loc_on else 'off (%s)' % ('driver %s: no AMCL' % args.driver if args.driver not in ('pure_pursuit', 'behavior')
                                        else 'arm_scan_check_m 0')))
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
                                      auto_min_hz=EKF_AUTO_MIN_HZ, low_for_s=EKF_LOW_FOR_S, gap_s=EKF_GAP_S),
                    arm_scan_check=dict(on=loc_on, max_m=args.arm_scan_check_m, max_deg=args.arm_scan_check_deg,
                                        amcl_topic=AMCL_TOPIC, along_m=ARM_FIT_ALONG_M, across_m=ARM_FIT_ACROSS_M,
                                        yaw_deg=ARM_FIT_YAW_DEG, laser=node.loc.laser))
        astart = None                                   # 23 Dec automatic start
        if args.start_locate:
            astart = AutoStart(load_line(args.start_locate), node.loc.laser, rt.say)
            rt.say('AUTO START on (%s, %.2f m): options = find the car on the line (in a bend) and seed AMCL; options '
                   'again = arm' % (os.path.basename(args.start_locate), astart.line['L']))
        info['auto_start'] = args.start_locate or None
        rcheck = None                                   # 23 Dec auto-resume
        if args.auto_resume:
            rcheck = ResumeCheck(ppg.load_brake_table(str(Path(vp.REPO) / 'config' / 'real_car' / 'brake_table.yaml')),
                                 brake_a, float(drv['speed_param']),
                                 plan_age_s=AUTO_RESUME_PLAN_AGE_BEHAVIOR_S if args.driver == 'behavior' else ppg.PLAN_MAX_AGE_S)
        rt.say('R1: %s | auto-resume: %s' % (
            'TOGGLE (press = drive, press again = brake)' if args.r1_mode == 'toggle' else 'HOLD (deadman)',
            ('ON: after a guard stop the car drives on once the line ahead (/pure_pursuit/plan, %.2f m at %.2f m/s, '
             '%g A) is clear for %.1f s, after %.1f s standing; R1 = cancel%s' % (
                 rcheck.length, rcheck.speed, rcheck.current, AUTO_RESUME_CLEAR_S, AUTO_RESUME_MIN_S,
                 '' if args.driver in ('pure_pursuit', 'behavior') else ' (NO PLAN with driver %s: it will wait)' % args.driver))
            if rcheck else 'off'))
        info['r1_mode'] = args.r1_mode
        info['auto_resume'] = dict(on=bool(rcheck), latch=AUTO_RESUME_LATCH, min_s=AUTO_RESUME_MIN_S,
                                   clear_s=AUTO_RESUME_CLEAR_S, length_m=rcheck.length if rcheck else None)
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
        m = AutoHold(args.r1_mode, args.auto_resume)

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
            rt.say('\nAUTO %s -> %s\n%s\nPS4: options = arm (R1 released) | %s | '
                   'circle = KILL | triangle = readout. Laptop: q = finish (idle / killed / armed and not driving); '
                   'while armed any other key = KILL (q too while driving).'
                   % ('ARMED (real actuation)' if real else 'DISARMED rehearsal', out, m.message,
                      'PRESS R1 = drive, PRESS R1 again = brake' if args.r1_mode == 'toggle'
                      else 'HOLD R1 = drive | release R1 = brake'))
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
                problem, r1 = node.pad.problem(now), node.pad.held(now)
                if astart is not None and key == 'n' and m.state == 'IDLE' and not problem and not r1:   # 23 Dec
                    with node.loc.lock:
                        sc, sc_at, am = node.loc.scan, node.loc.scan_at, node.loc.amcl
                    arm, seed, ev, det = astart.press(
                        now, node.loc.fitmap(), None if sc is None else (sc.ranges, float(sc.angle_min),
                                                                         float(sc.angle_increment)),
                        None if sc_at is None else now - sc_at, am)
                    if ev:
                        m.log(now, ev, det)
                    if seed is not None:
                        node.publish_seed(seed)
                    if not arm:
                        key = None
                loc = None                       # 21 Dec (B1): the check for this options press (IDLE, R1 off, pad ok)
                if loc_on and key == 'n' and m.state == 'IDLE' and not problem and not r1:
                    loc = node.loc.check(now)
                rclear = False                   # 23 Dec auto-resume: only evaluated while waiting
                if rcheck is not None and m.state == 'RESUME_WAIT':
                    with node.lock:
                        sc, sc_at, pl = node.rs_scan, node.rs_scan_at, node.rs_plan
                    ros_ns = node.get_clock().now().nanoseconds
                    rclear, rdet = rcheck.update(
                        now, sc, None if sc_at is None else now - sc_at,
                        None if pl is None else (pl[0], pl[1], pl[4]),
                        0.0 if pl is None else (ros_ns - pl[2]) / 1e9, 0.0 if pl is None else now - pl[3])
                    if rdet.get('why') != getattr(rcheck, 'last_why', None):
                        rcheck.last_why = rdet.get('why')
                        rt.say('[RESUME_WAIT] line ahead: %s%s' % (
                            'CLEAR' if rdet.get('ok') else 'NOT CLEAR', ' (%s)' % rdet.get('why')))
                elif rcheck is not None:
                    rcheck.since = None
                hold, req = m.step(now, problem, r1, key, mux, ekf, loc, rclear)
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
            for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):   # 25 Dec: stop / pkill / a lost SSH while the
                signal.signal(sg, signal.SIG_IGN)                       # bag closes must not cut the closing short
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
                    help='6 Dec: pure_pursuit = pure_pursuit_driver.py (/pure_pursuit/status); 9 Dec: behavior = '
                         'behavior_driver.py (/behavior_driver/status); default reactive')
    ap.add_argument('--check-bags', metavar='RUN_DIR', help='13 Dec: bag check of a finished run (no ROS)')
    ap.add_argument('--ps4-link-source', choices=rt.PS4_LINK_SOURCES, default='python',
                    help='14 Dec: hidraw link heartbeat: python (default, LinkWatch reader thread) or cpp '
                         '(ps4_link_node, /ps4/hidraw_link; session.sh SESSION_PS4_LINK); same rules and events')
    ap.add_argument('--gate', nargs='+', type=float, metavar=('SPEED', 'BRAKE_A'),
                    help='17 Dec: print the floor brake gate verdict for SPEED at BRAKE_A (default 15 from 2.0 m/s, '
                         'else 5) on --out-root (default params.evidence_root()); exit 0 pass / 1 refused; no ROS')
    ap.add_argument('--arm-scan-check-m', type=float,
                    default=float(os.environ.get('SESSION_ARM_SCAN_CHECK_M', ARM_SCAN_CHECK_M)),
                    help='21 Dec: pre-arm localization check (--driver pure_pursuit): refuse arming when the scan fit '
                         'is farther than this from AMCL (default env SESSION_ARM_SCAN_CHECK_M or %.2f; 0 = off)'
                         % ARM_SCAN_CHECK_M)
    ap.add_argument('--arm-scan-check-deg', type=float,
                    default=float(os.environ.get('SESSION_ARM_SCAN_CHECK_DEG', ARM_SCAN_CHECK_DEG)),
                    help='21 Dec: ... or turned more than this (default env SESSION_ARM_SCAN_CHECK_DEG or %.1f)'
                         % ARM_SCAN_CHECK_DEG)
    ap.add_argument('--r1-mode', choices=R1_MODES, default=os.environ.get('SESSION_R1', 'toggle'),
                    help='23 Dec: toggle (default; env SESSION_R1) = press R1 drive, press again brake; hold = deadman')
    ap.add_argument('--auto-resume', type=int, choices=(0, 1),
                    default=int(os.environ.get('SESSION_AUTO_RESUME', '0') or 0),
                    help='23 Dec: 1 = drive on after a guard stop once the line ahead is clear (default 0 = off; env '
                         'SESSION_AUTO_RESUME)')
    ap.add_argument('--start-locate', default='',
                    help='23 Dec: race line CSV = automatic start (options: find the car on the line, seed AMCL; '
                         'options again: arm); empty = off')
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
    if a.start_locate and (a.driver != 'pure_pursuit' or not os.path.isfile(os.path.expanduser(a.start_locate))):
        print('--start-locate needs --driver pure_pursuit (AMCL) and an existing race line CSV, got %s / %s'
              % (a.driver, a.start_locate))
        return 2
    main_run(a)
    return 0


if __name__ == '__main__':
    sys.exit(main())
