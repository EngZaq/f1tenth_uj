"""Planner driver on the car contract (N3c, S7). NumPy, no ROS.

Same shape as the team's pure_pursuit_driver: one object, one step per tick, one command for the mux AUTO input
(/exploration/drive on the car). Per tick:
  1. boxes: obstacle detector (car rules) on the scan -> map frame with the car pose AT THE SCAN STAMP (not the pose
     now: at 0.7 m/s a 50 ms old scan would place a box 3.5 cm wrong) -> confirmed in 2 scans in a row -> memory
     (2 s) -> Frenet (s, d) on the global path (the team's race_path.py file, F7c);
  2. local plan: our planner (F10-F21) around the global path; offsets limited to the lane (`max_offset`);
  3. follow: the team's pure_pursuit_driver.Tracker on the chosen local path (its lookahead law, ramp, pose checks);
  4. guard pre-check: the team's reactive_driver.select (the same swept_path_guard the mux runs): the steering is
     kept, moved to the nearest passing one, or DEAD_END.
BLOCKED (no free candidate) and DEAD_END latch speed 0 until the mux leaves AUTO_ACTIVE (as the team's drivers).

The team code (Tracker, make_path, select) is passed in, so this file does not import the car repo.
"""
from dataclasses import dataclass, field, replace
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from follow_core import EMPTY_MEMORY, confirm_obstacles, remember_obstacles, speed_command, stitch_start  # noqa: E402
from frenet_core import sd_to_xy, xy_to_sd  # noqa: E402
from local_planner_core import PlannerParams, PlanResult, frenet_slope, plan  # noqa: E402
from swerve_core import line_curvature, swerve  # noqa: E402
from obstacle_detector_core import DetectorParams, detect  # noqa: E402
from map_core import on_map_wall, room_ahead, room_max  # noqa: E402

LATCHING = ('BLOCKED', 'DEAD_END')


@dataclass
class PlanDriverParams:
    speed_mps: float = 0.3          # on the racing line
    v_avoid: float = 0.3            # while off the line (capped by speed_mps)
    lane_half: float = 0.55         # m, half lane width (team lane 1.1 m)
    wall_margin: float = 0.05       # m kept between the car side and the lane edge
    half_width: float = 0.155       # m, car half-width incl. wheels
    margin: float = 0.10            # m, planner clearance to a box
    inflate: float = 0.07           # m added to the detector radius (it sees one face)
    confirm_tol: float = 0.3        # m
    memory_s: float = 2.0           # s
    stitch_tol: float = 0.20        # m
    max_steer: float = 0.315        # rad, smaller lock (decision 004) for feasibility
    wheelbase: float = 0.26         # m
    lidar_x: float = 0.215          # m ahead of the rear axle
    latch_blocked: bool = True      # BLOCKED latches until re-arm (alone, like the team drivers); the behaviour
                                    # driver (F16c) sets False and lets its FSM wait / fall back instead
    detector: DetectorParams = field(default_factory=lambda: DetectorParams(max_detect_range=4.0,
                                                                            no_return_is_open=False))
    # 11 Dec (Moatasem's review of ahmad/behavior + the real bags):
    kappa_left: float = None        # 1/m, per-side curvature limits (car: 0.85 tan(lock) / wheelbase); both set =
    kappa_right: float = None       # used instead of max_steer, with feas_margin (car: 0, the 0.85 is the reserve)
    feas_margin: float = 0.05
    room: tuple = None              # (left, right) free room per path point (map_core.lane_room); None = lane_half
    room_ahead_m: float = 5.0       # m of path ahead whose smallest room limits the offsets (longest shift + hold)
    room_check: str = 'window'      # 22 Dec: 'window' = the smallest room of the next room_ahead_m limits every
                                    # offset; 'path' = each candidate is checked against the room at its own points
    offsets: tuple = None           # 22 Dec: sideways offsets to try (m); None = PlannerParams' 0.15 m steps
    clear_scans: int = 0            # 24 Dec: > 0: a remembered box the laser looks straight through in this many scans
                                    # is forgotten at once (0 = as before: kept memory_s whatever the laser sees)
    blocked_extra: float = 0.0      # 23 Dec, m: BLOCKED -> driving again needs this much more margin (no stop-and-go
                                    # at a gap that is just too small: X3b, 22 Dec)
    mpc_box_pp: bool = False        # 25 Dec: controller mpc steers only on the free race line; on a planned path (a box, the
                                    # way back) Pure Pursuit steers and the MPC is told what was sent
    mpc_anchor: bool = False        # 25 Dec evening: the MPC also steers around a box, on a shift tied to the race line and the
                                    # box (anchored_shift), not to the car
    # 25 Dec night (opt-in): the speed at a box from the free space, the bend, the braking distance and the wall check
    space_speed: bool = False       # False = v_avoid, a fixed speed, as before
    space_v_max: float = 3.0        # m/s, never faster than this beside a box or on the way around it
    space_v_min: float = 0.5        # m/s, the speed for the tightest gap the planner accepts
    space_a_lat: float = 2.0        # m/s^2 on the path around the box
    space_table: tuple = ((0.5, 1.0, 1.5, 2.0, 3.0), (0.08, 0.14, 0.20, 0.26, 0.36))   # m/s, free m beside the car it needs
    space_exit: float = 0.07        # m per (1/m x (m/s)^2): extra room where a fast bend ends (23 Dec, s 4-7 m of the GA line)
    space_lag: float = 0.35         # s, steering delay (about 0.33 s measured): moving sideways the car is lag x speed x slope off
    space_lock: float = 0.3         # above this share of the steering lock the speed goes down, to space_v_min at 0.9 of it
    car_half: float = 0.0985        # m, the real half width of the car
    pose_fix: bool = False          # 23 Dec: drive on the pose the scan-to-map fit gives, not only find boxes with it
    free_line: bool = False         # 23 Dec (S2, opt-in): no box near the line = follow the race line itself
    # 23 Dec (opt-in): a box in the MIDDLE of the line
    wall_dist: object = None        # swerve_core.WallDist: walls exact in corners (swerve)
    swerve: bool = False            # a box ON the line: swerve_core's search instead of plan()
    swerve_margin_min: float = 0.10 # m to a box, enough to FINISH a swerve that started with `margin`
    swerve_ld: float = 0.0          # m, lookahead at 0.5 m/s while swerving (0 = the tracker's own)
    wall_map: object = None         # map_core.OccGrid; None = no map filter
    off_map: object = None          # 22 Dec: off_map_core.OffMapDetector; None = obstacle_detector_core + map filter
    map_tol: float = 0.10           # m, a box within its radius + map_tol of a map wall is that wall
    # 22 Dec (opt-in; defaults = the old constant speed_mps): race speed + reactive box speed.
    v_profile: tuple = None         # (s, v) arrays along the path: speed on the line = min(speed_mps, v(s)); None = flat
    box_a_brake: float = 0.0        # m/s^2; > 0: a box on the line ahead caps the speed so that the car is down to
                                    # v_avoid box_d_res m before it: sqrt(v_avoid^2 + 2 a (gap - d_res - v t_react))
    box_d_res: float = 1.0          # m before the box (bumper to box) at which the car must be at v_avoid
    box_corridor: float = 0.30      # m, a box counts when |d| - r < this (it is on the car's line)
    box_front: float = 0.35         # m, rear axle -> front bumper (the guard's 0.305 + reserve)
    box_t_react: float = 0.30       # s (sim fit: 0.27 s from command to braking)
    accel_up: float = 0.0           # m/s^2; > 0: the speed command rises at most this fast (after AVOID, after a cap)

    @property
    def max_offset(self):
        return self.lane_half - self.half_width - self.wall_margin


def planner_params(p, left=None, right=None):
    """PlannerParams for the car: offsets limited to the lane, car steering and wheelbase. left / right = free room
    to the walls (m) on each side of the line; None = lane_half on both sides."""
    base = PlannerParams() if p.offsets is None else PlannerParams(offsets=tuple(p.offsets))
    if left is None or right is None:
        offs = tuple(o for o in base.offsets if abs(o) <= p.max_offset + 1e-9)
        reach = max(p.lane_half, 0.1)
    else:
        lo, hi = -(right - p.half_width - p.wall_margin), left - p.half_width - p.wall_margin
        offs = tuple(o for o in base.offsets if o == 0.0 or lo - 1e-9 <= o <= hi + 1e-9)
        reach = max(left, right, 0.1)
    return PlannerParams(offsets=offs, max_steer=p.max_steer, wheelbase=p.wheelbase, half_width=p.half_width,
                         margin=p.margin, max_abs_d=reach, feas_margin=p.feas_margin,
                         kappa_max_left=p.kappa_left, kappa_max_right=p.kappa_right)


def scan_boxes_to_map(scan, pose, p):
    """Detector on a LaserScan-like object -> (x, y, r) of boxes in the map frame, using the rear-axle pose
    (x, y, yaw) at the scan stamp; r includes `inflate`."""
    r = np.asarray(scan.ranges, float)
    obs, _ = detect(r, float(scan.angle_min), float(scan.angle_increment), float(scan.range_min),
                    float(scan.range_max), p.detector)
    if not obs:
        return np.zeros(0), np.zeros(0), np.zeros(0)
    x, y, th = pose
    lx, ly = x + p.lidar_x * math.cos(th), y + p.lidar_x * math.sin(th)
    ox = np.array([o.x for o in obs])
    oy = np.array([o.y for o in obs])
    c, s = math.cos(th), math.sin(th)
    return lx + c * ox - s * oy, ly + s * ox + c * oy, np.array([o.radius for o in obs]) + p.inflate


class PlanDriver:
    """step(...) -> dict(publish, speed, steer, state, reason, latch, selection, ...)."""

    def __init__(self, path, p, tracker, make_path, select):
        self.path, self.p = path, p
        self.pp = planner_params(p)
        self.tracker, self.make_path, self.select = tracker, make_path, select
        self.prev_xy = (np.zeros(0), np.zeros(0))
        self.mem = EMPTY_MEMORY
        self.thru = {}                      # clear_scans: (x, y) of a remembered box -> scans in a row seen through
        self.n_cleared = 0
        self.prev_plan = (np.zeros(0), np.zeros(0))
        self.last_offset = 0.0
        self.fix = np.zeros(3)              # pose_fix: smoothed correction (m, m, rad) at the car
        self.free = True                    # free_line: on the race line, no box near it
        self.swerving = False
        self.kappa = line_curvature(path) if p.swerve else None
        self.latch = None
        self.n_on_wall = 0            # boxes dropped by the map filter in the last scan
        self.last_dets = np.zeros((0, 2))   # 16 Dec: this scan's boxes (map frame, after the map filter) for the tracker
        self.ignore = None                  # 16 Dec: (K, 2) moving-track positions + tol: not boxes for the planner
        self.v_prev = None                  # 22 Dec: (t, last speed command) for accel_up
        self.mpc_base = None                # 22 Dec: the MPC's own race line (controller mpc)
        self.mpc_offset_max = 0.0
        self.steer_by = 'pp'                # 25 Dec: who steered this tick (status)
        self.base_kappa = None              # 25 Dec: space_speed: curvature of the race line, smoothed
        self.space_info = {}                # 25 Dec: space_speed: what sets the speed (status)
        self.shift = None                   # 25 Dec: mpc_anchor: dict(s1, s2, s3, s4, d), unwrapped s
        self.box_info = {}
        self.was_blocked = False            # 23 Dec: after BLOCKED a path needs blocked_extra more room to drive on

    # -------------------------------------------------------------- boxes
    def update_boxes(self, scan, pose_at_scan, now):
        if self.p.off_map is not None:      # 22 Dec: walls removed point by point, so a box at a wall is seen
            mx, my, mr = self.p.off_map(scan, pose_at_scan, self.p.lidar_x)
            mr = mr + self.p.inflate
            self.n_on_wall = 0
        else:
            mx, my, mr = scan_boxes_to_map(scan, pose_at_scan, self.p)
        if self.p.off_map is None and self.p.wall_map is not None and mx.size:
            wall = on_map_wall(self.p.wall_map, mx, my, mr - self.p.inflate, self.p.map_tol)
            self.n_on_wall = int(wall.sum())
            mx, my, mr = mx[~wall], my[~wall], mr[~wall]
        else:
            self.n_on_wall = 0
        self.last_dets = np.c_[mx, my] if mx.size else np.zeros((0, 2))
        if self.ignore is not None and len(self.ignore[0]) and mx.size:
            pts, tol = self.ignore
            near = np.min(np.hypot(mx[:, None] - pts[None, :, 0], my[:, None] - pts[None, :, 1]), axis=1) < tol
            mx, my, mr = mx[~near], my[~near], mr[~near]
        ok = confirm_obstacles(*self.prev_xy, mx, my, self.p.confirm_tol)
        self.prev_xy = (mx, my)
        self.mem = remember_obstacles(self.mem, mx[ok], my[ok], mr[ok], now, self.p.memory_s, self.p.confirm_tol)
        if self.p.clear_scans > 0 and self.mem[0].size:
            self.forget_seen_through(scan, pose_at_scan, now)
        if self.mem[0].size == 0:
            return np.zeros(0), np.zeros(0), np.zeros(0)
        s, d = xy_to_sd(self.path, self.mem[0], self.mem[1])
        s, d, r = np.atleast_1d(s), np.atleast_1d(d), self.mem[2]
        if self.p.off_map is not None and self.p.room is not None:
            # 23 Dec: a person or a thing behind the wall is off the map too, but not in the lane
            L = self.path.length
            q, per = (s % L, L) if self.path.closed else (s, None)
            left, right = (np.interp(q, self.path.s, w, period=per) for w in self.p.room)
            lane = np.where(d >= 0, d - r < left, -d - r < right)
            s, d, r = s[lane], d[lane], r[lane]
        return s, d, r

    # -------------------------------------------------------------- 24 Dec: a remembered box must still be there
    def forget_seen_through(self, scan, pose, now):
        """Drop remembered boxes the laser now looks straight through. 22 Dec laps without a box: the detector took a wall
        for a box in 0.1-1.6 % of the scans, the 2 s memory made 2-7 % of them. Only proof counts: beams aimed at the
        middle of the box that come back from clearly behind it, in clear_scans scans in a row. A silent beam, something
        in front, out of view or out of range prove nothing, so the box is kept (the memory's own job, F20)."""
        p, (mx, my, mr, mt) = self.p, self.mem
        if p.off_map is not None and p.off_map.p.align:
            pose = tuple(np.asarray(pose, float) + np.asarray(p.off_map.fix, float))    # where the boxes were placed from
        x, y, th = pose
        lx, ly = x + p.lidar_x * math.cos(th), y + p.lidar_x * math.sin(th)
        rng = np.asarray(scan.ranges, float)
        inc, a0 = float(scan.angle_increment), float(scan.angle_min)
        keep, thru = np.ones(mx.size, bool), {}
        for i in range(mx.size):
            if mt[i] >= now:                                # seen in this scan
                continue
            key = (float(mx[i]), float(my[i]))
            n = self.thru.get(key, 0)
            dist = math.hypot(mx[i] - lx, my[i] - ly)
            b = (math.atan2(my[i] - ly, mx[i] - lx) - th + math.pi) % (2 * math.pi) - math.pi
            if 0.3 < dist <= p.detector.max_detect_range and abs(b) <= math.radians(100.0):
                half = math.atan2(min(0.10, max(0.04, float(mr[i]) - p.inflate)), dist)
                k0, k1 = int(math.ceil((b - half - a0) / inc)), int(math.floor((b + half - a0) / inc))
                q = rng[max(0, k0):max(0, k1 + 1)]
                with np.errstate(invalid='ignore'):
                    q = q[np.isfinite(q) & (q >= scan.range_min) & (q <= scan.range_max)]
                if q.size >= 4:
                    n = n + 1 if np.mean(q > dist + 0.12) >= 0.9 else 0
            if n >= p.clear_scans:
                keep[i] = False
                self.n_cleared += 1
            else:
                thru[key] = n
        self.thru = thru
        self.mem = (mx[keep], my[keep], mr[keep], mt[keep])

    # -------------------------------------------------------------- 23 Dec: the pose the walls give
    def fixed_pose(self, at_scan, pose):
        """pose moved by the scan-to-map correction (off_map_core.align*), smoothed over about 3 scans so a single bad fit
        does not kick the steering. The boxes are placed with the same correction: car and boxes agree."""
        self.fix = 0.6 * self.fix + 0.4 * np.asarray(self.p.off_map.fix)
        dx, dy, dth = self.fix
        rx, ry = pose[0] - at_scan[0], pose[1] - at_scan[1]
        c, s = np.cos(dth), np.sin(dth)
        return float(at_scan[0] + dx + c * rx - s * ry), float(at_scan[1] + dy + s * rx + c * ry), float(pose[2] + dth)

    # -------------------------------------------------------------- 23 Dec: no box = the race line
    def on_free_line(self, s0, d0, os_, od, orr, pp, slope=0.0):
        """No box near the line: the follower gets the race line, as in a race without the planner, also when it cuts a
        bend. S2 (23 Dec): Pure Pursuit cut the far hairpin by 0.39 m; the return to the line planned from there needed
        too much steering, so an offset was kept and |d| > 0.25 m counted as AVOID (0.5 m/s) with no box there.
        After a box the car first comes back on the planned path (to 0.15 m), then the race line takes over."""
        if np.size(os_):
            rel = np.asarray(os_, float) - s0
            if self.path.closed:
                rel = (rel + self.path.length / 2) % self.path.length - self.path.length / 2
            near = (rel > -0.6) & (rel < pp.horizon + 0.5) & (np.abs(od) - orr < pp.half_width + pp.margin + 0.35)
            if near.any():
                self.free = False
                return False
        # 24 Dec: this far off the line the follower refuses the race line and the car would stand still for good
        # (22 Dec 14:45, a start 0.43 m beside the line): come back on a planned path instead, as after a box
        t = self.tracker.p
        if abs(d0) > t.max_xte_m - 0.05 or abs(math.degrees(math.atan(slope))) > t.max_heading_err_deg - 5.0:
            self.free = False
            return False
        self.free = self.free or abs(d0) <= 0.15
        return self.free

    def line_result(self, s0):
        """the race line from 0.5 m behind the car to the horizon, as a plan with offset 0"""
        s = s0 + np.arange(-0.5, self.pp.horizon, 0.1)
        if not self.path.closed:
            s = s[(s >= 0) & (s <= self.path.length)]
        x, y = sd_to_xy(self.path, s, np.zeros(s.size))
        return PlanResult(0, 0.0, 0.0, np.asarray(x), np.asarray(y), s, np.zeros(s.size), 1, 1)

    # -------------------------------------------------------------- 23 Dec: a box on the line
    swerve_why = None

    def need_swerve(self, s0, d0, os_, od, orr, pp):
        """a box in the way on the line within the horizon, or a swerve not finished yet"""
        if self.swerving and self.prev_plan[0].size and (abs(d0) > 0.05 or np.abs(self.prev_plan[1][:20]).max() > 0.05):
            return True
        if not np.size(os_):
            return False
        rel = np.asarray(os_, float) - s0
        if self.path.closed:
            rel = (rel + self.path.length / 2) % self.path.length - self.path.length / 2
        return bool(((rel > 0) & (rel < pp.horizon) & (np.abs(od) - orr < pp.half_width + pp.margin)).any())

    # -------------------------------------------------------------- tick
    def step(self, scan, pose_at_scan, pose, v_meas, now, mux_mode='AUTO_ACTIVE', mux_fresh=True,
             std_xy=None, std_yaw_deg=None, pose_age=0.0, yaw_rate=None):
        p = self.p
        active = mux_fresh and mux_mode == 'AUTO_ACTIVE'
        if not active:
            self.latch = None
        stop = dict(publish=True, speed=0.0, steer=0.0, latch=self.latch, selection=None)
        if pose is None or scan is None or pose_at_scan is None:
            return dict(stop, publish=False, state='STOP', reason='NO_POSE' if pose is None else 'NO_SCAN')
        os_, od, orr = self.update_boxes(scan, pose_at_scan, now)
        if p.pose_fix and p.off_map is not None:
            pose = self.fixed_pose(pose_at_scan, pose)
        x, y, yaw = pose
        s0, d0 = xy_to_sd(self.path, x, y)
        s0, d0 = float(s0), float(d0)
        slope_car = frenet_slope(self.path, s0, yaw)
        d_start, slope, stitched = stitch_start(*self.prev_plan, s0, d0, slope_car, self.path.length,
                                                self.path.closed, p.stitch_tol)
        rk = {}
        if p.room is None:
            pp = self.pp
        elif p.room_check == 'path':        # 22 Dec: a narrow spot metres past a box no longer forbids going around it
            pp = planner_params(p, *room_max(self.path, p.room[0], p.room[1], s0, p.room_ahead_m))
            rk = dict(room=(p.room[0], p.room[1], p.half_width + p.wall_margin))
        else:
            pp = planner_params(p, *room_ahead(self.path, p.room[0], p.room[1], s0, p.room_ahead_m))
        if self.was_blocked and p.blocked_extra > 0:
            pp = replace(pp, margin=pp.margin + p.blocked_extra)
        res = None
        free = p.free_line and self.on_free_line(s0, d0, os_, od, orr, pp, slope_car)
        if free:
            res, stitched, self.swerving = self.line_result(s0), False, False
        elif p.swerve and p.room is not None and self.need_swerve(s0, d0, os_, od, orr, pp):
            prev = self.prev_plan if self.swerving else None
            keep = p.half_width + p.wall_margin
            # a swerve under way (or a stop beside the box) may be finished with a smaller margin to the box
            m_min = p.swerve_margin_min if (self.swerving or self.was_blocked) else None
            for a, b in [(d_start, slope)] + ([(d0, slope_car)] if stitched else []):
                res, self.swerve_why = swerve(self.path, self.kappa, s0, a, b, os_, od, orr, pp.half_width, pp.margin,
                                              p.room, keep, pp.kappa_max_left, pp.kappa_max_right, p.wall_dist,
                                              prev, margin_min=m_min)
                if res.index >= 0:
                    break
            self.swerving = True
            stitched = False
        else:
            self.swerving = False
        if res is None:
            res = plan(self.path, s0, d_start, self.last_offset, os_, od, orr, pp, slope0=slope, **rk)
        if res.index < 0 and stitched:
            res = plan(self.path, s0, d0, self.last_offset, os_, od, orr, pp, slope0=slope_car, **rk)
        self.was_blocked = res.index < 0
        if res.index < 0:
            self.prev_plan = (np.zeros(0), np.zeros(0))
            if active and self.latch is None and p.latch_blocked:
                self.latch = 'BLOCKED'
            return dict(stop, latch=self.latch, state='BLOCKED', reason='BLOCKED', s=s0, d=d0, n_obs=int(os_.size))
        self.last_offset = res.offset
        # the next plan starts at the car, not on the line, if a box appears while the car cuts a bend
        self.prev_plan = (np.zeros(0), np.zeros(0)) if free else (res.s, res.d)
        avoiding = not free and (abs(res.offset) > 1e-6 or abs(d0) > 0.25)
        v_line = self.line_speed(s0, os_, od, orr, v_meas)          # 22 Dec; = speed_mps with the defaults
        sh3 = None
        if p.space_speed:                                           # 25 Dec: instead of v_avoid
            if p.mpc_anchor and getattr(self.tracker, 'mpc', None) is not None:
                sh3 = self.anchored_shift(s0, free, res, os_, od, orr, pp)
            on = sh3 is not None and sh3[0] and len(sh3[1]) > 1     # the path the car will really follow
            v_cmd = min(v_line, self.space_cap(s0, d0, *((sh3[1], sh3[2]) if on else (res.s, res.d)), os_, od, orr, v_meas))
        else:
            v_cmd = speed_command(None, v_line, avoiding, min(p.v_avoid, p.speed_mps))
        if p.accel_up > 0:
            if self.v_prev is not None and active:
                v_cmd = min(v_cmd, self.v_prev[1] + p.accel_up * max(0.0, now - self.v_prev[0]))
            self.v_prev = (now, v_cmd if active else 0.0)
        self.tracker.p.speed_mps = v_cmd
        self.tracker.path = self.make_path(res.x, res.y, closed=False)
        self.tracker.idx = None
        if getattr(self.tracker, 'mpc', None) is not None:          # 22 Dec: MPC steers on the planned offset
            on_line = free or p.mpc_box_pp                          # 25 Dec: mpc_box_pp = the MPC only ever sees the race line
            if p.mpc_anchor:
                ok, sr, dr = sh3 if sh3 is not None else self.anchored_shift(s0, free, res, os_, od, orr, pp)
                self.tracker.mpc.ln = self.mpc_reference(sr, dr, v_cmd, v_meas)
                self.tracker.p.controller = 'mpc' if ok else 'mpc_shadow'
            else:
                self.tracker.mpc.ln = self.mpc_reference([] if on_line else res.s, [] if on_line else res.d, v_cmd, v_meas)
            if p.mpc_box_pp:
                self.tracker.p.controller = 'mpc' if free else 'mpc_shadow'
            self.steer_by = 'mpc' if self.tracker.p.controller == 'mpc' else 'pp'
        tp = self.tracker.p
        if p.swerve_ld > 0 and self.swerving and v_meas is not None and v_meas < 1.0:
            # 23 Dec: a shorter lookahead cuts the corner of a short swerve less (box corner side)
            self.tracker.p = type(tp)(**{**vars(tp), 'lookahead_min_m': min(tp.lookahead_min_m, p.swerve_ld),
                                         'lookahead_base_m': max(0.05, p.swerve_ld - 0.5 * tp.lookahead_gain_s)})
        out = self.tracker.step(pose, v_meas, now, pose_age=pose_age, std_xy=std_xy, std_yaw_deg=std_yaw_deg,
                                mux_mode=mux_mode, mux_fresh=mux_fresh,
                                **({} if yaw_rate is None else dict(yaw_rate=yaw_rate)))
        self.tracker.p = tp
        state = 'AVOID' if avoiding else 'FOLLOW'
        if not out['publish']:
            return dict(stop, publish=False, state='STOP', reason=out['reason'], s=s0, d=d0)
        steer, sel, g, checks = self.select(scan, out['speed'] if out['speed'] > 0 else p.speed_mps, out['steer'])
        if p.space_speed and sel == 'DEAD_END' and out['speed'] > p.space_v_min:
            # the wall check looks further ahead at a higher speed: drive slower before calling it a dead end
            for v_try in (max(p.space_v_min, 0.6 * out['speed']), p.space_v_min):
                steer, sel, g, checks = self.select(scan, v_try, out['steer'])
                if sel != 'DEAD_END':
                    out = dict(out, speed=v_try)
                    self.v_prev = (now, v_try)
                    self.space_info['space_by'] = 'guard'
                    break
        if sel == 'DEAD_END' and p.space_speed:
            self.v_prev = (now, 0.0)                                # driving again starts from standstill
        if sel == 'DEAD_END' and active and self.latch is None and p.latch_blocked:
            self.latch = 'DEAD_END'
        if sel == 'DEAD_END' and not p.latch_blocked:
            # inside the behaviour driver: no latch here; the FSM stops and waits like BLOCKED (Gym S9, 9 Dec:
            # a latched planner left the FSM in STOP for good)
            return dict(stop, steer=float(steer), state='BLOCKED', reason='DEAD_END', selection=sel,
                        guard=g.get('reason'), offset=res.offset, s=s0, d=d0, n_obs=int(os_.size))
        speed = 0.0 if (self.latch or not active) else out['speed']
        return dict(publish=True, speed=speed, steer=float(steer), latch=self.latch, selection=sel,
                    guard=g.get('reason'), state='STOP' if self.latch else state, reason=self.latch,
                    offset=res.offset, L=res.L, s=s0, d=d0, n_obs=int(os_.size), desired=out['steer'],
                    **self.box_info)

    # -------------------------------------------------------------- 25 Dec night: speed from the space (patch Y)
    def space_cap(self, s0, d0, sp, dp, os_, od, orr, v_meas):
        """-> highest speed now (m/s) for the path (sp, dp) around the boxes. At every point of the next metres: the free room
        beside the car (space_table, more where a fast bend ends), and the bend of the path itself (space_a_lat). Then
        backwards: slow enough now to be at that speed there (box_a_brake, box_t_react). inf = no box, the race line."""
        p = self.p
        self.space_info = {}
        sp, dp = np.asarray(sp, float), np.asarray(dp, float)
        if sp.size < 3:
            return math.inf
        L, closed = self.path.length, self.path.closed
        s = np.arange(0.0, min(6.0, float(sp[-1] - s0)), 0.1)
        if s.size < 3:
            return math.inf
        d = np.interp(s0 + s, sp, dp)
        x, y = sd_to_xy(self.path, np.mod(s0 + s, L) if closed else np.clip(s0 + s, 0, L), d)
        x, y = np.asarray(x, float), np.asarray(y, float)
        room = np.full(s.size, 9.0)
        near = np.zeros(s.size, bool)
        if np.size(os_):
            bx, by = sd_to_xy(self.path, np.mod(np.asarray(os_, float), L) if closed else np.asarray(os_, float), np.asarray(od, float))
            dist = np.hypot(x[:, None] - np.asarray(bx)[None, :], y[:, None] - np.asarray(by)[None, :]) - np.asarray(orr, float)[None, :]
            room = dist.min(1) - p.car_half
            near = room < 1.0
        off = np.abs(d) > 0.04
        if not (near.any() or off.any()):
            return math.inf
        if p.wall_dist is not None:
            wall = np.asarray(p.wall_dist(x, y), float) - p.car_half
            room = np.where(near | off, np.minimum(room, wall), room)
        if self.base_kappa is None:
            k = np.asarray(line_curvature(self.path), float)
            self.base_kappa = np.convolve(np.r_[k[-5:], k, k[:5]], np.ones(11) / 11.0, 'valid') if closed else k
        kb = np.interp(np.mod(s0 + s, L) if closed else s0 + s, self.path.s, self.base_kappa)
        n = 7                                                     # 0.6 m: the search moves in steps, the car does not
        dm = np.convolve(np.pad(d, n // 2, mode='edge'), np.ones(n) / n, 'valid')
        kp = kb + np.gradient(np.gradient(dm, 0.1), 0.1)
        kp = np.convolve(np.pad(kp, n // 2, mode='edge'), np.ones(n) / n, 'valid')
        sb = np.mod(s0 + s - 2.5, L) if closed else np.clip(s0 + s - 2.5, 0, L)
        kback = np.interp(sb, self.path.s, self.base_kappa)
        turn = np.maximum(0.0, np.abs(kback) - np.abs(kb))          # a bend that has just ended
        vg = np.linspace(p.space_v_min, p.space_v_max, 26)
        slope = np.abs(np.gradient(dm, 0.1))
        slope = np.array([slope[max(0, i - 8):i + 4].max() for i in range(slope.size)])       # it lasts 0.8 m after the move
        need = np.interp(vg, p.space_table[0], p.space_table[1])[None, :] + p.space_exit * turn[:, None] * vg[None, :] ** 2 \
            + p.space_lag * slope[:, None] * np.maximum(0.0, vg - p.space_v_min)[None, :]
        fits = need <= room[:, None]
        fits[:, 0] = True
        v_room = vg[fits.shape[1] - 1 - np.argmax(fits[:, ::-1], axis=1)]
        v_bend = np.maximum(p.space_v_min, np.sqrt(p.space_a_lat / np.maximum(np.abs(kp), 1e-3)))
        if p.kappa_left and p.kappa_right:                          # near full lock nothing is left to correct with
            use = np.where(kp > 0, kp / p.kappa_left, -kp / p.kappa_right)
            v_bend = p.space_v_min + (v_bend - p.space_v_min) * np.clip((0.9 - use) / (0.9 - p.space_lock), 0.0, 1.0)
        act = near | off
        v_pt = np.where(act, np.minimum(np.minimum(v_room, v_bend), p.space_v_max), np.inf)
        a = p.box_a_brake if p.box_a_brake > 0 else 1.0
        ahead = np.maximum(0.0, s - p.box_front - max(0.0, float(v_meas or 0.0)) * p.box_t_react)
        cap = np.sqrt(v_pt ** 2 + 2.0 * a * ahead)
        i = int(np.argmin(cap))
        self.space_info = dict(space_cap_mps=round(float(cap[i]), 2), space_room_m=round(float(room[i]), 2),
                               space_by='room' if v_room[i] <= v_bend[i] else 'bend', space_at_m=round(float(s[i]), 1))
        return float(cap[i])

    # -------------------------------------------------------------- 25 Dec evening: a shift the MPC can follow
    def anchored_shift(self, s0, free, res, os_, od, orr, pp):
        """-> (ok, s, d): sideways reference for the MPC, tied to the race line and the box: 0 -> d before the box, d beside it,
        back to 0 after it. The planner still decides (side, how far, stop); its own path starts at the car when the car is off
        it, so an MPC on that path sees no error and never comes back. Same idea as ForzaETH's Spliner (arXiv 2403.11784,
        6.4: points on the race line before and after the obstacle, one beside it). ok False = no safe shift: PP steers."""
        L, closed = self.path.length, self.path.closed
        sh = self.shift
        near = np.zeros(0, int)
        if np.size(os_):
            rel = np.asarray(os_, float) - s0
            if closed:
                rel = (rel + L / 2) % L - L / 2
            near = np.flatnonzero((rel > -1.0) & (rel < pp.horizon + 0.5) & (np.abs(od) - orr < pp.half_width + pp.margin + 0.35))
        if sh is not None:
            u = (s0 - sh['s1'] + L / 2) % L - L / 2 if closed else s0 - sh['s1']       # car, metres after s1
            if u > sh['s4'] - sh['s1'] or (not near.size and u < 0):                      # passed, or the box is gone
                sh = None
        if near.size and not free:
            rr = rel[near]
            b0, b1 = float((rr - orr[near]).min()), float((rr + orr[near]).max())
            ahead = rr + orr[near] > -0.05
            ds = np.asarray(res.d, float)
            ps = np.asarray(res.s, float) - s0
            if ahead.any() and ps.size > 1:
                q = np.clip(rr[ahead], ps[0], ps[-1])
                v = np.interp(q, ps, ds)
                want = float(v[np.argmax(np.abs(v))])
                if sh is None or want * sh['d'] < 0 or abs(want) > abs(sh['d']) + 0.05 or \
                        abs((s0 + b0 - 0.25 - sh['s2'] + L / 2) % L - L / 2) > 0.30 or \
                        abs((s0 + b1 + 0.15 - sh['s3'] + L / 2) % L - L / 2) > 0.30:
                    k = np.interp((s0 + np.linspace(0.0, max(b1, 0.1) + 1.5, 20)) % L, self.path.s, np.abs(line_curvature(self.path)))
                    room = max(0.30, min(pp.kappa_max_left, pp.kappa_max_right) - float(np.percentile(k, 60)))
                    ramp = max(0.8, math.pi * math.sqrt(max(abs(want), 0.02) / (2.0 * 0.6 * room)))
                    s2 = max(b0 - 0.25, 0.3)
                    s1 = s2 - ramp
                    if sh is not None and want * sh['d'] > 0:            # an update of a running shift keeps its start
                        s1 = min(s1, (sh['s1'] - s0 + L / 2) % L - L / 2)
                    s3 = max(b1 + 0.15, s2)
                    sh = dict(s1=s0 + s1, s2=s0 + s2, s3=s0 + s3, s4=s0 + s3 + ramp, d=want)
        self.shift = sh
        if sh is None:
            return True, [], []
        off = (s0 - sh['s1'] + L / 2) % L - L / 2 if closed else s0 - sh['s1']
        u = off + np.arange(-0.2, 8.0, 0.05)
        w2, w3, w4 = sh['s2'] - sh['s1'], sh['s3'] - sh['s1'], sh['s4'] - sh['s1']
        up = 0.5 - 0.5 * np.cos(np.pi * np.clip(u / max(w2, 1e-6), 0, 1))
        dn = 0.5 + 0.5 * np.cos(np.pi * np.clip((u - w3) / max(w4 - w3, 1e-6), 0, 1))
        d = sh['d'] * np.minimum(up, dn)
        s = s0 + np.arange(-0.2, 8.0, 0.05)
        ok = True
        if near.size:                       # the shift itself must clear every box
            rn = rel[near]
            dd = np.interp(rn, s - s0, d)
            ahead = rn > 0
            ok = bool(np.all(np.abs(od[near] - dd)[ahead] - orr[near][ahead] >= pp.half_width + 0.02))
        return ok, s, d

    # -------------------------------------------------------------- 22 Dec: MPC on the planned path
    def mpc_reference(self, s_plan, d_plan, v_cmd, v_meas=None):
        """The MPC's reference for this tick: its own race line (same points, same indices, so its warm start and
        its index stay valid) shifted sideways by the planned offset d(s) (0 outside the plan), with heading and
        curvature taken from the shifted points themselves (exact, no small-offset formula), and the speed preview =
        the race profile, inside the plan capped at the speed the car will really have: braking from the measured
        speed at box_a_brake (2.0 m/s^2 when 0) down to the commanded speed (not the commanded speed at once). The offset is limited so that
        1 - kappa d >= 0.25 (a shift towards the centre of a bend must stay well inside its radius)."""
        m = self.tracker.mpc
        if self.mpc_base is None:
            self.mpc_base = m.ln
        B = self.mpc_base
        n, L = B.n, B.L
        s_plan, d_plan = np.asarray(s_plan, float), np.asarray(d_plan, float)
        if self.p.v_profile is not None:
            ps, pv = self.p.v_profile
            v = np.minimum(self.p.speed_mps, np.interp(B.s, ps, pv, period=L))
        else:
            v = np.full(n, float(self.p.speed_mps))
        d = np.zeros(n)
        self.mpc_offset_max = 0.0
        if s_plan.size >= 2:
            ds = np.mod(B.s - s_plan[0], L)
            span = s_plan[-1] - s_plan[0]
            inside = ds <= span
            d[inside] = np.interp(ds[inside], s_plan - s_plan[0], d_plan)
            vc = max(float(v_cmd), 0.3)
            vm = max(vc, float(v_meas or 0.0))
            a = self.p.box_a_brake if self.p.box_a_brake > 0 else 2.0
            v[inside] = np.minimum(v[inside], np.sqrt(np.maximum(vc * vc, vm * vm - 2.0 * a * ds[inside])))
        if not np.any(np.abs(d) > 1e-4):
            return type(B)(B.x, B.y, B.yaw, B.kappa, v)
        k = np.asarray(B.kappa, float)
        lim = 0.75 / np.maximum(np.abs(k), 1e-6)                      # 1 - kappa d >= 0.25
        d = np.where(k * d > 0, np.minimum(np.abs(d), lim) * np.sign(d), d)
        self.mpc_offset_max = float(np.max(np.abs(d)))
        x = B.x - d * np.sin(B.yaw)
        y = B.y + d * np.cos(B.yaw)
        dx = np.roll(x, -1) - np.roll(x, 1)
        dy = np.roll(y, -1) - np.roll(y, 1)
        yaw = np.arctan2(dy, dx)
        seg = np.hypot(np.roll(x, -1) - x, np.roll(y, -1) - y)
        dyaw = np.mod(np.roll(yaw, -1) - yaw + math.pi, 2 * math.pi) - math.pi
        kap = dyaw / np.maximum(seg, 1e-6)
        kap = np.convolve(np.concatenate([kap[-2:], kap, kap[:2]]), np.ones(5) / 5, mode='valid')
        return type(B)(x, y, yaw, kap, v)

    # -------------------------------------------------------------- 22 Dec: race speed + reactive box speed
    def line_speed(self, s0, os_, od, orr, v_meas):
        """speed allowed on the line at s0: speed_mps, the profile, and the box cap (defaults: speed_mps)"""
        p = self.p
        v = p.speed_mps
        if p.v_profile is not None:
            ps, pv = p.v_profile
            L = self.path.length
            v = min(v, float(np.interp(s0 % L if self.path.closed else s0, ps, pv,
                                       period=L if self.path.closed else None)))
        self.box_info = {}
        if p.box_a_brake > 0 and np.size(os_) and not p.space_speed:
            ahead = np.asarray(os_, float) - s0
            if self.path.closed:
                ahead = np.mod(ahead, self.path.length)
            on = (np.abs(np.asarray(od, float)) - np.asarray(orr, float) < p.box_corridor) & (ahead > 0) & \
                 (ahead <= p.detector.max_detect_range + 0.5)
            if on.any():
                j = np.flatnonzero(on)[np.argmin(ahead[on])]
                gap = float(ahead[j] - orr[j] - p.box_front)
                va = min(p.v_avoid, p.speed_mps)
                room = gap - p.box_d_res - max(0.0, v_meas or 0.0) * p.box_t_react
                cap = math.sqrt(va * va + 2.0 * p.box_a_brake * max(0.0, room))
                v = min(v, cap)
                self.box_info = dict(box_gap_m=round(gap, 3), box_cap_mps=round(cap, 3))
        self.box_info['v_line'] = round(v, 3)
        return v
