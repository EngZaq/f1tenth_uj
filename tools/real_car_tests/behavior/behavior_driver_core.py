"""Behaviour driver on the car contract (F16c, S8). NumPy, no ROS.

ONE driver object = one /exploration/drive publisher on the car (the mux allows exactly one; the supervisor checks
it). Inside, every tick:
  - the planner driver (N3c, PlanDriver: our planner + the team's Tracker + the team's guard pre-check), and
  - Follow-the-Gap (the team's reactive_driver.Driver in mode ftg = our vendored ftg_core + the team's guard,
    ramp and latch)
are both stepped (so each keeps its own state warm), and the behaviour FSM (F16, BehaviorFSM) picks whose command
goes out: planner (FOLLOW / AVOID / RETURN), FTG (FALLBACK) or speed 0 (STOP).

New in F16c:
  pose_ok(...)      AMCL quality from the same limits as the team's pure pursuit (xy std <= 0.20 m, yaw std <= 10 deg,
                    AMCL update <= 1.0 s old while moving, pose <= 0.2 s old). Not ok -> the planner gets no pose ->
                    after pose_lost_time the FSM falls back to FTG (no map needed).
  blocked_action    what a box that blocks every planner path leads to: 'stop' (default: stop and wait; the box going
                    away lets the planner go on after clear_time) or 'ftg' (after blocked_time hand over to FTG).
                    Team question Q4; 'stop' until it is answered.
  obstacle_action   (15 Dec) 'planner' (default, unchanged: the planner shifts around a box or stops) or 'ftg':
                    a confirmed box on the path (the planner would shift for it or is blocked by it) hands the
                    car to Follow-the-Gap at once; the planner takes back over after the box is behind and the car
                    is within back_max_d of the line for pose_back_time. Ahmad's architecture: map lap with FTG,
                    race on the path, FTG in the background for obstacles.
"""
from dataclasses import dataclass, field
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from behavior_core import BehaviorFSM, FsmParams, Inputs  # noqa: E402


TRACKER_REFUSALS = ('XTE_TOO_LARGE', 'HEADING_ERROR_TOO_LARGE')   # team pure_pursuit_driver.Tracker stop reasons


@dataclass
class PoseLimits:
    max_xy_std_m: float = 0.20      # team pure_pursuit_driver defaults
    max_yaw_std_deg: float = 10.0
    max_amcl_age_s: float = 1.0
    max_pose_age_s: float = 0.2


def pose_ok(pose, pose_age, std_xy, std_yaw_deg, amcl_age, v, lim=PoseLimits()):
    """-> (ok, reason). Same order and limits as the team's Tracker.checks (XTE / heading are the planner's)."""
    if pose is None or pose_age is None:
        return False, 'NO_POSE'
    if pose_age > lim.max_pose_age_s:
        return False, 'POSE_STALE'
    if std_xy is not None and (std_xy > lim.max_xy_std_m or (std_yaw_deg or 0.0) > lim.max_yaw_std_deg):
        return False, 'AMCL_COVARIANCE_TOO_LARGE'
    if amcl_age is not None and amcl_age > lim.max_amcl_age_s and abs(v or 0.0) > 0.1:
        return False, 'AMCL_STALE'
    return True, None


@dataclass
class BehaviorDriverParams:
    blocked_action: str = 'stop'    # 'stop' or 'ftg' (Q4)
    obstacle_action: str = 'planner'  # 'planner' (default) or 'ftg' (15 Dec)
    fallback_action: str = 'ftg'    # 'ftg' (default) or 'stop' (21 Dec): stop wherever FTG would drive
    moving: object = None           # 16 Dec: motion_core.MovingParams = trail / yield for moving objects; None = off
    scan_timeout: float = 0.25      # s
    fsm: FsmParams = field(default_factory=FsmParams)
    pose: PoseLimits = field(default_factory=PoseLimits)

    def __post_init__(self):
        if self.blocked_action not in ('stop', 'ftg'):
            raise ValueError("blocked_action must be 'stop' or 'ftg', got %r" % (self.blocked_action,))
        if self.obstacle_action not in ('planner', 'ftg'):
            raise ValueError("obstacle_action must be 'planner' or 'ftg', got %r" % (self.obstacle_action,))
        if self.fallback_action not in ('ftg', 'stop'):
            raise ValueError("fallback_action must be 'ftg' or 'stop', got %r" % (self.fallback_action,))


class BehaviorDriver:
    """step(...) -> dict(speed, steer, latch, state, source (FSM), used (whose command went out: planner / ftg /
    none), bridged, reason, planner, ftg)."""

    def __init__(self, planner, ftg, p=BehaviorDriverParams(), t0=0.0):
        self.planner, self.ftg, self.p = planner, ftg, p
        fp = p.fsm
        if p.blocked_action == 'stop':          # never leave STOP for FTG because of a box: wait for a free path
            fp = FsmParams(**{**fp.__dict__, 'blocked_time': float('inf')})
        if p.obstacle_action == 'ftg':
            fp = FsmParams(**{**fp.__dict__, 'obstacle_to_ftg': True})
        self.fsm = BehaviorFSM(fp, t0)
        self.moving = None
        if p.moving is not None:
            from motion_core import MovingLayer
            self.moving = MovingLayer(p.moving)
        self.mv = dict(action='NONE', v_limit=float('inf'), reason=None, objects=[])
        self.mv_scan_t = None
        self.last_steer = 0.0

    def step(self, scan, scan_t, pose_at_scan, pose, v_meas, now, mux_mode='AUTO_ACTIVE', mux_fresh=True,
             pose_age=0.0, std_xy=None, std_yaw_deg=None, amcl_age=None, yaw_rate=None):
        ok, why = pose_ok(pose, pose_age, std_xy, std_yaw_deg, amcl_age, v_meas, self.p.pose)
        scan_ok = scan is not None and scan_t is not None and now - scan_t <= self.p.scan_timeout
        if self.moving is not None:
            self.planner.ignore = (self.moving.moving_xy(), self.moving.p.ignore_tol)
        pl = self.planner.step(scan, pose_at_scan if ok else None, pose if ok else None, v_meas, now, mux_mode,
                               mux_fresh, **({} if yaw_rate is None else dict(yaw_rate=yaw_rate))) if scan is not None else dict(publish=False, reason='NO_SCAN', speed=0.0,
                                                                        steer=0.0, latch=None, state='STOP')
        fg = self.ftg.decide(scan, now, mux_mode, mux_fresh) if scan is not None else None
        plan_ok = pl.get('publish', False) and pl.get('state') in ('FOLLOW', 'AVOID')
        # The team Tracker refuses (car > 0.4 m off the local path, or heading > 35 deg off): the planner cannot
        # drive from here, but a box is not the reason, so this must not wait in STOP for ever (Gym S9, 9 Dec).
        # It counts like a pose problem: FTG takes over after pose_lost_time and hands back when the plan is
        # good again within back_max_d of the line.
        track_fail = ok and not pl.get('publish', False) and pl.get('reason') in TRACKER_REFUSALS
        # a box on the path: the planner sees confirmed boxes (n_obs) and shifts for them (offset) or is blocked
        obstacle = int(pl.get('n_obs') or 0) > 0 and (abs(float(pl.get('offset') or 0.0)) > 1e-6
                                                       or pl.get('state') == 'BLOCKED')
        state, source = self.fsm.step(Inputs(t=now, scan_ok=scan_ok, pose_ok=ok and not track_fail, plan_ok=plan_ok,
                                             offset=float(pl.get('offset') or 0.0), d=float(pl.get('d') or 0.0),
                                             obstacle=obstacle))
        bridged = False
        if source == 'planner' and not pl.get('publish', False) and fg is not None:
            # The FSM waits pose_lost_time before FALLBACK (no flicker), but the planner has no pose right now:
            # bridge with FTG's command. A zero command with straight wheels in a bend fails the mux's swept-path
            # check (it checks speed-0 commands too) and latches STOP (car-copy loop, 9 Dec).
            source_used, bridged = 'ftg', True
            out = dict(speed=fg['speed'], steer=fg['steer'], latch=fg['latch'], reason=fg.get('stop'))
        elif source == 'planner' and pl.get('state') not in ('BLOCKED', 'STOP'):
            source_used = 'planner'
            out = dict(speed=pl['speed'], steer=pl['steer'], latch=pl.get('latch'), reason=pl.get('reason'))
        elif source == 'ftg':
            source_used = 'ftg'
            out = dict(speed=fg['speed'], steer=fg['steer'], latch=fg['latch'], reason=fg.get('stop'))
        else:
            # STOP (or the planner blocked): speed 0 with the wheels where they are (straight wheels in a bend fail
            # the mux's check of the zero command and latch STOP). 0 speed = the mux's ZERO_REQUEST.
            source_used = 'none'
            out = dict(speed=0.0, steer=self.last_steer, latch=pl.get('latch') if source == 'planner' else None,
                       reason=why if not ok else pl.get('reason'))
        if source_used == 'ftg' and self.p.fallback_action == 'stop':
            # 21 Dec: no FTG driving. Speed 0 with the wheels where they are (straight wheels in a bend fail the mux's
            # check of the zero command, 9 Dec); the FSM state stays FALLBACK so the hand-back is unchanged.
            source_used = 'none'
            out = dict(speed=0.0, steer=self.last_steer, latch=None,
                       reason='FALLBACK_STOP:%s' % (why or pl.get('reason') or 'ftg'))
        if self.moving is not None and ok and 's' in pl and scan_t is not None and scan_t != self.mv_scan_t:
            self.mv_scan_t = scan_t                     # one tracker step per new scan, at its stamp
            self.mv = self.moving.step(scan_t, self.planner.last_dets, float(pl['s']), float(pl.get('d') or 0.0),
                                       self.planner.path)
        if self.moving is not None and source_used == 'planner' and self.mv['action'] != 'NONE':
            out = dict(out, speed=min(float(out['speed']), self.mv['v_limit']))
        self.last_steer = float(out['steer'])
        if self.moving is not None:
            out.update(moving=self.mv['action'], moving_reason=self.mv['reason'],
                       n_moving=sum(o['cls'] in ('SAME', 'ONCOMING', 'CROSSING') for o in self.mv['objects']))
        out.update(state=state, source=source, used=source_used, bridged=bridged, pose_ok=ok, obstacle=obstacle,
                   pose_reason=why or (pl.get('reason') if track_fail else None), planner_reason=pl.get('reason'),
                   planner=pl.get('state'), ftg=None if fg is None else fg.get('selection'))
        for k in ('v_line', 'box_gap_m', 'box_cap_mps'):          # 22 Dec: race speed + box speed, in the status
            if k in pl:
                out[k] = pl[k]
        return out
