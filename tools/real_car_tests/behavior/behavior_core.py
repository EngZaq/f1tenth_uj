#!/usr/bin/env python3
"""Behaviour state machine (M6, F16). Pure Python, no ROS.

Decides each cycle who drives:
  FOLLOW    local planner, on the racing line
  AVOID     local planner, shifted around a box
  RETURN    local planner, coming back to the line after a box
  STOP      nobody: speed 0 (no LiDAR, or no free path)
  FALLBACK  Follow-the-Gap (no map needed): localization lost, or blocked too long, or (obstacle_to_ftg, 15 Dec)
            a box on the path: FTG drives around or stops for it, the planner takes back over once the path is
            clear and the car is back near the line

Inputs per cycle (Inputs): scan_ok, pose_ok, plan_ok, offset (chosen target), d (car
offset from the line), t (s). Hysteresis: a state changes only after its condition has
held for a set time, so one bad message never flips the mode (no flicker).
"""
from dataclasses import dataclass

FOLLOW, AVOID, RETURN, STOP, FALLBACK = "FOLLOW", "AVOID", "RETURN", "STOP", "FALLBACK"
SOURCE = {FOLLOW: "planner", AVOID: "planner", RETURN: "planner", STOP: "none", FALLBACK: "ftg"}


@dataclass
class Inputs:
    t: float               # s, monotonic
    scan_ok: bool          # LiDAR fresh
    pose_ok: bool          # localization fresh (planner not in NO_POSE)
    plan_ok: bool          # planner found a free, steerable path
    offset: float = 0.0    # m, planner's chosen target offset
    d: float = 0.0         # m, car's offset from the line
    obstacle: bool = False # a confirmed box on the path ahead (planner shifts or is blocked because of it)


@dataclass
class FsmParams:
    pose_lost_time: float = 0.3     # s without pose -> FALLBACK
    pose_back_time: float = 1.0     # s of good pose (and plan) before leaving FALLBACK
    back_max_d: float = 0.30        # m, leave FALLBACK only this close to the line
    blocked_time: float = 3.0       # s in STOP (no free path) -> FALLBACK
    clear_time: float = 0.5         # s of free path before leaving STOP
    on_line_d: float = 0.10         # m, RETURN -> FOLLOW when |d| below this
    offset_eps: float = 0.01        # m, |offset| above this = avoiding
    obstacle_to_ftg: bool = False   # 15 Dec: a box on the path -> FALLBACK (FTG drives) at once; default off


class BehaviorFSM:
    def __init__(self, p=None, t0=0.0):
        self.p = p or FsmParams()
        self.state = FOLLOW
        self.since = t0                 # time the current state began
        self._cond = {}                 # condition name -> time it became true
        self.log = []                   # (t, from, to, reason)

    def _held(self, name, true, t):
        """How long `name` has been continuously true (0 when false)."""
        if not true:
            self._cond.pop(name, None)
            return 0.0
        self._cond.setdefault(name, t)
        return t - self._cond[name]

    def _go(self, new, t, why):
        if new != self.state:
            self.log.append((t, self.state, new, why))
            self.state, self.since = new, t
            self._cond.clear()

    def step(self, u):
        """One cycle -> (state, source) with source in planner / ftg / none."""
        p, t, s = self.p, u.t, self.state
        avoiding = abs(u.offset) > p.offset_eps
        if not u.scan_ok:                                   # no LiDAR: nobody can drive
            self._go(STOP, t, "no scan")
            return self.state, SOURCE[self.state]
        lost = self._held("pose_lost", not u.pose_ok, t)
        if s in (FOLLOW, AVOID, RETURN, STOP) and p.obstacle_to_ftg and u.obstacle and lost < p.pose_lost_time:
            self._go(FALLBACK, t, "obstacle -> ftg")
            return self.state, SOURCE[self.state]
        if s in (FOLLOW, AVOID, RETURN):
            if lost >= p.pose_lost_time:
                self._go(FALLBACK, t, "pose lost")
            elif u.pose_ok and not u.plan_ok:
                self._go(STOP, t, "no free path")
            elif avoiding:
                self._go(AVOID, t, "box ahead")
            elif s == AVOID:
                self._go(RETURN if abs(u.d) > p.on_line_d else FOLLOW, t, "box passed")
            elif s == RETURN and abs(u.d) <= p.on_line_d:
                self._go(FOLLOW, t, "back on line")
        elif s == STOP:
            if lost >= p.pose_lost_time:
                self._go(FALLBACK, t, "pose lost")
            elif t - self.since >= p.blocked_time and not u.plan_ok:
                self._go(FALLBACK, t, "blocked too long")
            elif self._held("clear", u.pose_ok and u.plan_ok, t) >= p.clear_time:
                self._go(AVOID if avoiding else (RETURN if abs(u.d) > p.on_line_d else FOLLOW), t, "path free")
        elif s == FALLBACK:
            good = u.pose_ok and u.plan_ok and abs(u.d) <= p.back_max_d and not (p.obstacle_to_ftg and u.obstacle)
            if self._held("back", good, t) >= p.pose_back_time:
                self._go(AVOID if avoiding else (RETURN if abs(u.d) > p.on_line_d else FOLLOW), t, "pose back")
        return self.state, SOURCE[self.state]


def parse_status(text):
    """Local planner status line -> dict(pose_ok, plan_ok, offset, d).

    Lines (local_planner_node): "FOLLOW s=.. d=+0.02 offset=+0.00 ...", "AVOID ...",
    "STOP NO_POSE", "STOP NO_OBSTACLE_MSG", "STOP BLOCKED s=.. d=.. n_obs=..".
    Unknown or empty text -> nothing is ok (the FSM then stops / falls back).
    """
    words = (text or "").split()
    kv = dict(w.split("=", 1) for w in words[1:] if "=" in w)

    def num(k):
        try:
            return float(kv[k])
        except (KeyError, ValueError):
            return 0.0
    head = words[0] if words else ""
    reason = words[1] if len(words) > 1 else ""
    planning = head in ("FOLLOW", "AVOID")
    return dict(pose_ok=planning or (head == "STOP" and reason in ("BLOCKED", "NO_OBSTACLE_MSG")),
                plan_ok=planning, offset=num("offset"), d=num("d"))


def pick_command(source, planner_age, ftg_age, timeout):
    """Which command to forward: 'planner', 'ftg' or 'zero'.
    The chosen driver's last command must be newer than `timeout` s, else 'zero'
    (a dead driver never keeps the car moving on its last command)."""
    if source == "planner" and planner_age is not None and planner_age <= timeout:
        return "planner"
    if source == "ftg" and ftg_age is not None and ftg_age <= timeout:
        return "ftg"
    return "zero"
