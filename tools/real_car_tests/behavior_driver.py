#!/usr/bin/env python3
"""Behaviour driver (Ahmad, 9 Dec; F16c / N3c of f1tenth_uj_sim behavior/ahmad): ONE driver for physical_drive_mux
AUTO that follows the team's race_path.py path, goes around a box when the lane allows it, stops when it does not,
and falls back to Follow-the-Gap when the AMCL pose cannot be trusted. Publishes /exploration/drive only (never
/drive, /commands/*, TF or the map), exactly like reactive_driver.py and pure_pursuit_driver.py. The mux stays in
charge (caps, swept-path guard, hold); the supervisor starts it with --driver behavior.

Per tick (publish_hz, default 20 Hz), all in vendored, byte-identical copies of Ahmad's sim code
(tools/real_car_tests/behavior/, BEHAVIOR_SOURCES below; edit them in f1tenth_uj_sim first):
  1. pose: as pure_pursuit_driver (TF map -> base_link if fresh, else the AMCL pose composed with odometry); the pose
     at the scan stamp (odometry TF at the scan stamp) places the boxes;
  2. boxes: obstacle detector (car rules: silent neighbours = cannot tell) -> map frame -> confirmed in 2 scans ->
     kept 2 s -> Frenet (s, d) on the path;
  3. local plan: sideways shifts of the path that the car can steer, limited to the lane (lane_width_m), clear of the
     boxes by 0.10 m; none free = BLOCKED;
  4. follow: pure_pursuit_driver.Tracker (this repo) on the chosen local path; then reactive_driver.select (the
     mux's own swept_path_guard) keeps, shifts or refuses (DEAD_END) the steering;
  5. FTG: reactive_driver.Driver(mode ftg) runs every tick on the same scan;
  6. behaviour FSM: FOLLOW / AVOID / RETURN = the planner's command; FALLBACK = FTG's (pose not ok >= 0.3 s; back
     after 1 s of good pose and a free plan within 0.30 m of the line); STOP = speed 0 (blocked by a box, no scan).
     blocked_action: stop (default: wait; on the car the mux latches STOP when the box is inside its 0.8 m check, so
     the operator re-arms) or ftg (hand over to FTG after 3 s blocked).
  pose ok = pose <= max_pose_age_s old, AMCL xy std <= max_xy_std_m, yaw std <= max_yaw_std_deg, AMCL update <=
  max_amcl_age_s old while moving (pure_pursuit_driver's limits).
Speed: 0 unless /control/status says AUTO_ACTIVE (fresh); ramps at accel_mps2; v_avoid_mps while off the line.
Status: /behavior_driver/status (JSON): state, source, planner state, offset, pose reason, + supervisor fields.

  python3 behavior_driver.py --ros-args -p path_csv:=<race_path.py CSV> [-p speed_mps:=0.3 ...]   node
  python3 behavior_driver.py --self-test
"""
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
VENDOR = HERE / 'behavior'
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(VENDOR))
import pure_pursuit_driver as ppd  # noqa: E402
import reactive_driver as rd  # noqa: E402
from behavior_driver_core import BehaviorDriver, BehaviorDriverParams, PoseLimits  # noqa: E402  (vendored)
from frenet_core import _build  # noqa: E402  (vendored)
from planner_driver_core import PlanDriver, PlanDriverParams  # noqa: E402  (vendored)

# Vendored from EngZaq/f1tenth_uj_sim behavior/ahmad tools/behavior/ (byte-identical; checked by the self-test here
# and by f1tenth_uj_sim tests/behavior/test_car_contract.py). Change them there first, copy, update these lines.
BEHAVIOR_SOURCES = {
    'behavior_core.py': '3141a462c2ce',
    'behavior_driver_core.py': '3ce77d094b90',
    'follow_core.py': '4af4ea0af463',
    'frenet_core.py': '2f279695f792',
    'local_planner_core.py': '0b4895dd5618',
    'obstacle_detector_core.py': '853d8791a331',
    'planner_driver_core.py': '08611b575dc6',
}
SPEED_CEILING = 1.5      # = mux MAX_SPEED_CEILING
STEER_CEILING = 0.40     # = mux MAX_STEER_CEILING
DEFAULTS = dict(
    path_csv='', map_frame='amcl_map', odom_frame='odom', base_frame='base_link',
    amcl_pose_topic='/amcl_shadow/pose', speed_topic='/odom_vesc_observe', scan_topic='/scan',
    speed_mps=0.3, v_avoid_mps=0.3, accel_mps2=0.5, lane_width_m=1.1, blocked_action='stop',
    max_steer_left_rad=0.349, max_steer_right_rad=0.315,
    lookahead_base_m=0.3, lookahead_gain_s=0.5, lookahead_min_m=0.6, lookahead_max_m=1.6,
    max_pose_age_s=0.2, max_xte_m=0.4, max_heading_err_deg=35.0, max_xy_std_m=0.20, max_yaw_std_deg=10.0,
    max_amcl_age_s=1.0, publish_hz=20.0, status_ttl_s=0.5, speed_ttl_s=0.3, scan_ttl_s=0.25,
)
TRACKER_KEYS = ('speed_mps', 'accel_mps2', 'max_steer_left_rad', 'max_steer_right_rad', 'lookahead_base_m',
                'lookahead_gain_s', 'lookahead_min_m', 'lookahead_max_m', 'max_pose_age_s', 'max_xte_m',
                'max_heading_err_deg', 'max_xy_std_m', 'max_yaw_std_deg', 'max_amcl_age_s', 'publish_hz',
                'status_ttl_s', 'speed_ttl_s')


def sha12(fn):
    return hashlib.sha256(Path(fn).read_bytes()).hexdigest()[:12]


def sources_problems():
    """-> list of vendored files whose content differs from BEHAVIOR_SOURCES (empty = all identical)."""
    return ['%s: %s != %s' % (n, sha12(VENDOR / n) if (VENDOR / n).exists() else 'MISSING', h)
            for n, h in BEHAVIOR_SOURCES.items() if not (VENDOR / n).exists() or sha12(VENDOR / n) != h]


def validate(p):
    """Parameter dict -> dict; ValueError naming the bad one. Tracker keys are checked by ppd.validate."""
    q = dict(DEFAULTS)
    q.update(p)
    if q['blocked_action'] not in ('stop', 'ftg'):
        raise ValueError('blocked_action must be stop or ftg, got %r' % (q['blocked_action'],))
    for k, lo, hi in (('speed_mps', 0.0, SPEED_CEILING), ('v_avoid_mps', 0.0, SPEED_CEILING),
                      ('lane_width_m', 0.6, 4.0), ('scan_ttl_s', 0.05, 1.0)):
        v = float(q[k])
        if not (math.isfinite(v) and lo < v <= hi):
            raise ValueError('%s %r outside (%g, %g]' % (k, q[k], lo, hi))
        q[k] = v
    ppd.validate({k: q[k] for k in TRACKER_KEYS})
    rd.validate(dict(speed_mps=q['speed_mps'], max_steer_left_rad=q['max_steer_left_rad'],
                     max_steer_right_rad=q['max_steer_right_rad']))
    return q


def build(q, path_x, path_y, closed=True, wheelbase=None):
    """Parameters + path -> BehaviorDriver (planner with this repo's Tracker and guard selection, FTG = this repo's
    reactive_driver in mode ftg, the FSM)."""
    path = _build(path_x, path_y, np.full(len(path_x), np.nan), closed)
    trk = ppd.Tracker(ppd.make_path(path_x, path_y, closed=closed), {k: q[k] for k in TRACKER_KEYS},
                      wheelbase=wheelbase)
    rdp = rd.validate(dict(speed_mps=q['speed_mps'], max_steer_left_rad=q['max_steer_left_rad'],
                           max_steer_right_rad=q['max_steer_right_rad']))
    pp = PlanDriverParams(speed_mps=q['speed_mps'], v_avoid=q['v_avoid_mps'], lane_half=q['lane_width_m'] / 2.0,
                          max_steer=min(q['max_steer_left_rad'], q['max_steer_right_rad']), wheelbase=trk.L,
                          lidar_x=rd.LIDAR_X_M, latch_blocked=False)
    planner = PlanDriver(path, pp, trk, ppd.make_path, lambda scan, speed, d0: rd.select(scan, speed, d0, rdp))
    ftg = rd.Driver(dict(mode='ftg', speed_mps=q['speed_mps'], accel_mps2=q['accel_mps2'],
                         max_steer_left_rad=q['max_steer_left_rad'], max_steer_right_rad=q['max_steer_right_rad']))
    lim = PoseLimits(q['max_xy_std_m'], q['max_yaw_std_deg'], q['max_amcl_age_s'], q['max_pose_age_s'])
    return BehaviorDriver(planner, ftg, BehaviorDriverParams(blocked_action=q['blocked_action'],
                                                             scan_timeout=q['scan_ttl_s'], pose=lim))


def supervisor_fields(q):
    """the fields auto_supervisor.py --driver behavior checks (same keys as the other drivers)"""
    return dict(mode='behavior', speed_param=float(q['speed_mps']),
                limits=[float(q['max_steer_left_rad']), -float(q['max_steer_right_rad'])])


# ---------------------------------------------------------------- self-test (synthetic, no ROS)

def _corridor(lane, length=12.0, box=None):
    h = lane / 2.0
    segs = [(-1.0, -h, length, -h), (-1.0, h, length, h), (-1.0, -h, -1.0, h), (length, -h, length, h)]
    if box is not None:
        bx, by, b = box[0], box[1], 0.125
        c = [(bx - b, by - b), (bx + b, by - b), (bx + b, by + b), (bx - b, by + b)]
        segs += [(*c[i], *c[(i + 1) % 4]) for i in range(4)]
    return np.array(segs)


def self_test():
    probs = sources_problems()
    assert not probs, 'vendored behaviour files differ from BEHAVIOR_SOURCES: %s' % probs
    q = validate(dict(speed_mps=0.3))
    assert supervisor_fields(q) == dict(mode='behavior', speed_param=0.3, limits=[0.349, -0.315])
    for bad in (dict(blocked_action='swerve'), dict(speed_mps=2.0), dict(lane_width_m=0.2)):
        try:
            validate(bad)
        except ValueError:
            pass
        else:
            raise AssertionError('accepted %r' % bad)
    xs = np.arange(-1.0, 12.0, 0.05)

    def drive(segs, steps, lane=1.1, pose_fn=lambda t: (0.0, 0.0, 0.0), std=lambda t: 0.05, **kw):
        bd = build(validate(dict(speed_mps=0.3, lane_width_m=lane, **kw)), xs, np.zeros_like(xs), closed=False,
                   wheelbase=0.26)
        outs = []
        for k in range(steps):
            t = 0.05 * k
            pose = pose_fn(t)
            sc = rd.raycast(segs, pose)
            outs.append(bd.step(sc, t, pose, pose, 0.3, t, 'AUTO_ACTIVE', True, pose_age=0.02, std_xy=std(t),
                                std_yaw_deg=1.0, amcl_age=0.1))
        return outs
    o = drive(_corridor(1.1), 30)
    assert o[-1]['state'] == 'FOLLOW' and o[-1]['source'] == 'planner' and 0.25 < o[-1]['speed'] <= 0.3, o[-1]
    assert abs(o[-1]['steer']) < 0.02, o[-1]
    o = drive(_corridor(1.1), 30, std=lambda t: 0.5 if t >= 0.5 else 0.05)
    assert o[-1]['state'] == 'FALLBACK' and o[-1]['source'] == 'ftg' and o[-1]['pose_reason'] == \
        'AMCL_COVARIANCE_TOO_LARGE', o[-1]
    o = drive(_corridor(1.1, box=(3.0, 0.0)), 10)
    assert o[-1]['state'] == 'STOP' and o[-1]['speed'] == 0.0 and o[-1]['planner'] == 'BLOCKED', o[-1]
    o = drive(_corridor(2.2, box=(4.0, 0.0)), 10, lane=2.2)
    assert o[-1]['state'] == 'AVOID' and o[-1]['source'] == 'planner', o[-1]
    o = drive(_corridor(1.1, box=(3.0, 0.0)), 80, blocked_action='ftg')
    assert o[-1]['state'] == 'FALLBACK' and o[-1]['source'] == 'ftg', o[-1]
    print('PASS behavior_driver self-test (sources identical, params, FOLLOW, pose lost -> FTG, box in 1.1 m lane -> '
          'STOP, box in 2.2 m lane -> AVOID, blocked_action ftg -> FTG after 3 s)')


# ---------------------------------------------------------------- ROS node

def main_node():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def stamp_s(st):
        return st.sec + 1e-9 * st.nanosec

    class BehaviorNode(Node):
        def __init__(self):
            super().__init__('behavior_driver')
            vals = {}
            for k, v in DEFAULTS.items():
                if isinstance(v, float):
                    self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=True))
                else:
                    self.declare_parameter(k, v)
                vals[k] = self.get_parameter(k).value
                if isinstance(v, float) and isinstance(vals[k], int) and not isinstance(vals[k], bool):
                    vals[k] = float(vals[k])
            if not vals['path_csv']:
                raise SystemExit('behavior_driver: -p path_csv:=<race_path.py CSV> is required')
            probs = sources_problems()
            if probs:
                raise SystemExit('behavior_driver: vendored files differ from BEHAVIOR_SOURCES: %s' % probs)
            self.q = q = validate(vals)
            P = ppd.load_path(q['path_csv'])
            self.bd = build(q, P['x'], P['y'], closed=True)
            self.tfb = Buffer(cache_time=Duration(seconds=10.0))
            self.tfl = TransformListener(self.tfb, self)
            self.C, self.amcl_stamp, self.std = None, None, (None, None)
            self.v, self.v_at, self.mux, self.mux_at = None, None, None, None
            self.scan, self.scan_pose, self.scan_t = None, None, None
            self.state = None
            self.pub = self.create_publisher(AckermannDriveStamped, '/exploration/drive', 10)
            self.st_pub = self.create_publisher(String, '/behavior_driver/status', 10)
            self.create_subscription(PoseWithCovarianceStamped, q['amcl_pose_topic'], self.on_amcl, 10)
            self.create_subscription(Odometry, q['speed_topic'], self.on_speed, 20)
            self.create_subscription(String, '/control/status', self.on_status, 10)
            self.create_subscription(LaserScan, q['scan_topic'], self.on_scan, 10)
            self.create_timer(1.0 / float(q['publish_hz']), self.tick)
            self.get_logger().warn(
                'behavior_driver -> /exploration/drive at %.0f Hz, path %s (%d points, %.2f m), %.2f m/s (%.2f off '
                'the line), lane %.2f m, blocked_action %s, AUTO_ACTIVE only; steering left %.3f / right %.3f rad; '
                'FTG fallback when AMCL std > %.2f m / %.0f deg or pose > %.2f s old. Not a safety system: the mux '
                'gates, the PS4 hold and the physical cutoff stay in charge.' % (
                    q['publish_hz'], q['path_csv'], P['n'], P['length'], q['speed_mps'], q['v_avoid_mps'],
                    q['lane_width_m'], q['blocked_action'], q['max_steer_left_rad'], q['max_steer_right_rad'],
                    q['max_xy_std_m'], q['max_yaw_std_deg'], q['max_pose_age_s']))

        def odom_at(self, stamp):
            q = self.q
            try:
                tf = self.tfb.lookup_transform(q['odom_frame'], q['base_frame'], stamp)
            except TransformException:
                return None, None
            return ((tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)),
                    stamp_s(tf.header.stamp))

        def on_amcl(self, msg):
            o, _ = self.odom_at(Time.from_msg(msg.header.stamp))
            if o is None:
                o, _ = self.odom_at(Time())
            if o is None:
                return
            p = msg.pose.pose
            self.C = ppd.correction((p.position.x, p.position.y, yaw_of(p.orientation)), o)
            self.amcl_stamp = stamp_s(msg.header.stamp)
            c = msg.pose.covariance
            self.std = (math.sqrt(max(c[0], c[7], 0.0)), math.degrees(math.sqrt(max(c[35], 0.0))))

        def on_speed(self, msg):
            self.v, self.v_at = msg.twist.twist.linear.x, time.monotonic()

        def on_status(self, msg):
            try:
                self.mux = json.loads(msg.data)
            except ValueError:
                return
            self.mux_at = time.monotonic()

        def map_pose(self, stamp):
            """map pose of base_link at stamp: TF map -> base_link if it exists, else AMCL correction * odometry"""
            q = self.q
            try:
                tf = self.tfb.lookup_transform(q['map_frame'], q['base_frame'], stamp)
                return ((tf.transform.translation.x, tf.transform.translation.y, yaw_of(tf.transform.rotation)),
                        stamp_s(tf.header.stamp), 'tf')
            except TransformException:
                pass
            if self.C is None:
                return None, None, 'none'
            o, t = self.odom_at(stamp)
            return (None, None, 'none') if o is None else (ppd.compose(self.C, o), t, 'amcl+odom')

        def on_scan(self, msg):
            pose, _, _ = self.map_pose(Time.from_msg(msg.header.stamp))      # pose at the scan stamp
            if pose is None:
                pose, _, _ = self.map_pose(Time())
            self.scan, self.scan_pose, self.scan_t = msg, pose, stamp_s(msg.header.stamp)

        def tick(self):
            q = self.q
            mono = time.monotonic()
            now_s = self.get_clock().now().nanoseconds * 1e-9
            mux_mode = (self.mux or {}).get('mode')
            fresh = self.mux_at is not None and mono - self.mux_at < q['status_ttl_s']
            v = self.v if self.v_at is not None and mono - self.v_at < q['speed_ttl_s'] else 0.0
            pose, pt, src = self.map_pose(Time())
            age = None if pt is None else now_s - pt
            std_xy, std_yaw = self.std if src == 'amcl+odom' else (None, None)
            amcl_age = now_s - self.amcl_stamp if (src == 'amcl+odom' and self.amcl_stamp) else None
            if self.scan is None:
                return
            r = self.bd.step(self.scan, self.scan_t, self.scan_pose, pose, v, now_s, mux_mode, fresh,
                             pose_age=age, std_xy=std_xy, std_yaw_deg=std_yaw, amcl_age=amcl_age)
            if r['state'] != self.state:
                self.get_logger().warn('state %s -> %s (source %s, planner %s / %s, pose %s)' % (
                    self.state, r['state'], r['source'], r['planner'], r.get('planner_reason'),
                    r['pose_reason'] or 'ok'))
                self.state = r['state']
            out = AckermannDriveStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            out.drive.speed = float(r['speed'])
            out.drive.steering_angle = float(r['steer'])
            self.pub.publish(out)
            st = {k: (round(v_, 4) if isinstance(v_, float) else v_) for k, v_ in r.items()}
            st.update(pose_source=src, pose_age_s=None if age is None else round(age, 3), mux_mode=mux_mode,
                      mux_fresh=fresh, v_meas=round(v, 3), std_xy=std_xy, std_yaw_deg=std_yaw, **supervisor_fields(q))
            self.st_pub.publish(String(data=json.dumps(st, default=str)))

    rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    pre = sys.argv[1:sys.argv.index('--ros-args')] if '--ros-args' in sys.argv else sys.argv[1:]
    if pre:
        print('behavior_driver.py: unknown argument(s) %s; use --self-test or --ros-args -p path_csv:=<csv> ...'
              % ' '.join(pre))
        return 2
    main_node()
    return 0


if __name__ == '__main__':
    sys.exit(main())
