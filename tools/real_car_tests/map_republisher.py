#!/usr/bin/env python3
"""Saved map -> /map every 2 s (11 Dec, race phase without live SLAM).

  python3 map_republisher.py --ros-args -p map_yaml:=<.../final/clean/map_clean.yaml> [-p period_s:=2.0]
  python3 map_republisher.py --self-test

Why: the race phase runs real_car_test.launch.py slam:=false (no slam_toolbox: a live SLAM session drifts away from
the saved map AMCL localises on, and costs CPU). The mux still requires /map younger than MAP_TTL 8 s for
AUTO_ACTIVE (physical_drive_mux.py: AUTO_LOCALIZATION_OR_MAP_STALE); it only checks that a non-empty grid arrived.
This node loads the saved map (map_server trinary rules, the same file AMCL loads) and publishes it on /map,
TRANSIENT_LOCAL / RELIABLE / depth 1 like the mux's subscription, every period_s (default 2.0, at most 4.0 = half the
mux TTL). frame_id amcl_map (the saved map's frame, = AMCL's global frame): nothing in the race stack looks up a
`map` frame (AMCL / PP use amcl_map; the mux reads only the arrival time).
Refuses to start when /map already has a publisher (live SLAM still running: two map sources) or when the map
fails its map_clean.sha256 stamp (build_map.sh) next to the yaml. If this node stops, the mux stops AUTO within 8 s.
Consumers of /map checked 11 Dec: physical_drive_mux (freshness only); observe_only_audit / physical_first_lap /
physical_exploration_audit / physical_autonomy_preflight (not in the race stack).
"""
import hashlib
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from map_checks import _pgm_split  # noqa: E402

PERIOD_MAX_S = 4.0       # mux MAP_TTL 8.0 / 2
DISCOVERY_S = 2.0        # wait before counting /map publishers


def load_grid(yaml_path):
    """map yaml (trinary, as nav2 map_server) -> dict(width, height, resolution, origin (x, y, yaw), data int8 list,
    row 0 = lowest y)"""
    import yaml
    y = yaml.safe_load(Path(yaml_path).read_text())
    mode = str(y.get('mode', 'trinary'))
    if mode != 'trinary':
        raise ValueError('only mode trinary maps (map_saver default), got %r' % mode)
    raw = (Path(yaml_path).parent / y['image']).read_bytes()
    _, w, h, off = _pgm_split(raw)
    img = np.frombuffer(raw, dtype=np.uint8, count=w * h, offset=off).reshape(h, w).astype(float)
    p = img / 255.0 if int(y.get('negate', 0)) else (255.0 - img) / 255.0
    grid = np.full((h, w), -1, dtype=np.int8)
    grid[p > float(y['occupied_thresh'])] = 100
    grid[p < float(y['free_thresh'])] = 0
    grid = grid[::-1]                                   # image row 0 = top; OccupancyGrid row 0 = origin y
    o = [float(v) for v in y['origin']]
    return dict(width=w, height=h, resolution=float(y['resolution']), origin=(o[0], o[1], o[2] if len(o) > 2 else 0.0),
                data=grid.reshape(-1).tolist())


def stamp_problem(yaml_path):
    """None when there is no <stem>.sha256 stamp next to the yaml or the image matches it; else the reason"""
    import yaml
    yp = Path(yaml_path)
    st = yp.with_suffix('.sha256')
    if not st.exists():
        return None
    img = yp.parent / yaml.safe_load(yp.read_text())['image']
    want = st.read_text().split()[0]
    got = hashlib.sha256(img.read_bytes()).hexdigest()
    return None if got == want else '%s: sha256 %s != stamp %s (%s)' % (img.name, got[:12], want[:12], st.name)


def period_problem(period_s):
    if not (math.isfinite(period_s) and 0.0 < period_s <= PERIOD_MAX_S):
        return 'period_s %r outside (0, %.1f] (mux MAP_TTL 8 s)' % (period_s, PERIOD_MAX_S)
    return None


def publisher_problem(names):
    """names of the other /map publishers' nodes -> None (none) or the refusal"""
    if names:
        return ('/map already has a publisher (%s): live SLAM still running? Race needs real_car_test.launch.py '
                'slam:=false (session.sh race does it)' % ', '.join(sorted(names)))
    return None


def main_node():
    import rclpy
    from geometry_msgs.msg import Quaternion
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    class MapRepublisher(Node):
        def __init__(self):
            super().__init__('map_republisher')
            self.declare_parameter('map_yaml', '')
            self.declare_parameter('period_s', 2.0)
            self.declare_parameter('frame_id', 'amcl_map')
            self.yaml = self.get_parameter('map_yaml').value
            self.period = float(self.get_parameter('period_s').value)
            self.frame = self.get_parameter('frame_id').value
            self.msg = None
            self.count = 0

        def setup(self):
            if not self.yaml or not Path(self.yaml).exists():
                return 'map_yaml %r missing' % self.yaml
            pr = period_problem(self.period) or stamp_problem(self.yaml)
            if pr:
                return pr
            g = load_grid(self.yaml)
            m = OccupancyGrid()
            m.header.frame_id = self.frame
            m.info.resolution = g['resolution']
            m.info.width, m.info.height = g['width'], g['height']
            m.info.origin.position.x, m.info.origin.position.y = g['origin'][0], g['origin'][1]
            m.info.origin.orientation = Quaternion(z=math.sin(g['origin'][2] / 2), w=math.cos(g['origin'][2] / 2))
            m.data = g['data']
            self.msg = m
            self.pub = self.create_publisher(OccupancyGrid, '/map', QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
            return None

        def others(self):
            return [i.node_name for i in self.get_publishers_info_by_topic('/map') if i.node_name != self.get_name()]

        def tick(self):
            self.msg.header.stamp = self.get_clock().now().to_msg()
            self.msg.info.map_load_time = self.msg.header.stamp
            self.pub.publish(self.msg)
            self.count += 1
            if self.count % 30 == 1:
                o = self.others()
                if o:
                    self.get_logger().error(publisher_problem(o))

    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node = MapRepublisher()
    rc = 0
    try:
        # count the other /map publishers BEFORE creating ours
        t_end = node.get_clock().now().nanoseconds * 1e-9 + DISCOVERY_S
        while node.get_clock().now().nanoseconds * 1e-9 < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
        pr = publisher_problem([i.node_name for i in node.get_publishers_info_by_topic('/map')]) or node.setup()
        if pr:
            node.get_logger().error('REFUSED: %s' % pr)
            rc = 2
        else:
            node.get_logger().warn('map_republisher: %s (%d x %d, %.3f m) -> /map every %.1f s, frame %s, '
                                   'TRANSIENT_LOCAL. Stop it and the mux stops AUTO within 8 s.' % (
                                       node.yaml, node.msg.info.width, node.msg.info.height,
                                       node.msg.info.resolution, node.period, node.frame))
            node.tick()
            node.create_timer(node.period, node.tick)
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


def self_test():
    tmp = Path(tempfile.mkdtemp(prefix='map_republisher_test_'))
    try:
        # 3 x 2 image: top row occupied / unknown / free, bottom row free / free / occupied
        px = bytes([0, 205, 254, 254, 254, 0])
        (tmp / 'm.pgm').write_bytes(b'P5\n# test\n3 2\n255\n' + px)
        (tmp / 'm.yaml').write_text('image: m.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.0, 2.0, 0.0]\n'
                                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        g = load_grid(tmp / 'm.yaml')
        assert (g['width'], g['height'], g['resolution'], g['origin']) == (3, 2, 0.05, (-1.0, 2.0, 0.0)), g
        # row 0 of the grid = the image's bottom row; 205 -> p 0.196 < 0.25 -> free (map_server rule)
        assert g['data'] == [0, 0, 100, 100, 0, 0], g['data']
        (tmp / 'u.pgm').write_bytes(b'P5\n3 2\n255\n' + bytes([0, 128, 254, 254, 254, 0]))
        (tmp / 'u.yaml').write_text((tmp / 'm.yaml').read_text().replace('m.pgm', 'u.pgm'))
        assert load_grid(tmp / 'u.yaml')['data'] == [0, 0, 100, 100, -1, 0]           # 128 = unknown
        (tmp / 'n.yaml').write_text((tmp / 'u.yaml').read_text().replace('negate: 0', 'negate: 1'))
        assert load_grid(tmp / 'n.yaml')['data'] == [100, 100, 0, 0, -1, 100]         # negate flips
        (tmp / 's.yaml').write_text((tmp / 'm.yaml').read_text().replace('trinary', 'scale'))
        try:
            load_grid(tmp / 's.yaml')
            raise AssertionError('mode scale accepted')
        except ValueError:
            pass
        # stamp: absent = ok, matching = ok, changed image = refused
        assert stamp_problem(tmp / 'm.yaml') is None
        (tmp / 'm.sha256').write_text('%s  m.pgm\n' % hashlib.sha256((tmp / 'm.pgm').read_bytes()).hexdigest())
        assert stamp_problem(tmp / 'm.yaml') is None
        (tmp / 'm.pgm').write_bytes(b'P5\n3 2\n255\n' + bytes([0, 0, 254, 254, 254, 0]))
        assert 'stamp' in stamp_problem(tmp / 'm.yaml')
        # period within half the mux TTL; another /map publisher refuses
        assert period_problem(2.0) is None and period_problem(4.0) is None
        assert period_problem(4.5) and period_problem(0.0) and period_problem(float('nan'))
        assert publisher_problem([]) is None and 'slam:=false' in publisher_problem(['slam_toolbox'])
    finally:
        import shutil
        shutil.rmtree(tmp, ignore_errors=True)
    print('PASS: map_republisher: trinary load as map_server (occupied / free / unknown, negate, rows bottom-up, '
          'origin), mode scale refused; map_clean.sha256 stamp checked (missing ok, changed image refused); '
          'period <= 4 s (mux MAP_TTL 8 s); an existing /map publisher (live SLAM) refuses. No ROS node.')


if __name__ == '__main__':
    if '--self-test' in sys.argv:
        self_test()
        sys.exit(0)
    sys.exit(main_node())
