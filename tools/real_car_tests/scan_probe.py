#!/usr/bin/env python3
"""LiDAR target probe (2 Dec, Moatasem): does the LakiBeam see a target (e.g. the grey vacuum ducts of the hall
track) and at what range? READ-ONLY: subscribes to /scan, publishes nothing, writes nothing.

For each bearing (laser frame, degrees, 0 = straight ahead, + = left) it takes the beams within +/- --window and,
over --scans scans, prints: the median range of the returns, their spread (p10..p90), the share of beams that
returned anything valid (finite and inside range_min..range_max; a dark / glossy / round target that scatters the
beam shows up as a LOW share or a range far behind the target), and the median intensity if the driver sends one.
LakiBeam FOV 270 deg (driver scan_range 45..315): the rear +/-45 deg is blind.

Needs the LiDAR running (e.g. ros2 launch f1tenth_bringup sensors.launch.py) and, on the Jetson,
source tools/real_car_tests/local_env.sh.
  python3 scan_probe.py                         # bearings 0, +/-45, +/-90; window 2 deg; 30 scans
  python3 scan_probe.py --bearings 0 --window 1 --scans 60
  python3 scan_probe.py --self-test
"""
import argparse
import math
import statistics
import sys


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def sector_values(angle_min, angle_inc, ranges, intensities, range_min, range_max, bearing_deg, window_deg):
    """Beams within +/- window of bearing -> (n_beams, [valid ranges], [intensities of the valid beams])."""
    n, good, inten = 0, [], []
    for i, r in enumerate(ranges):
        a = wrap_deg(math.degrees(angle_min + i * angle_inc))
        if abs(wrap_deg(a - bearing_deg)) > window_deg + 1e-9:
            continue
        n += 1
        if math.isfinite(r) and range_min <= r <= range_max and r > 0.0:
            good.append(r)
            if intensities and i < len(intensities) and math.isfinite(intensities[i]):
                inten.append(intensities[i])
    return n, good, inten


def pct(vals, q):
    s = sorted(vals)
    if not s:
        return float('nan')
    k = (len(s) - 1) * q
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def summarise(per_scan):
    """per_scan = [(n_beams, [ranges], [intensities])] for one bearing -> dict of the numbers printed."""
    beams = sum(n for n, _, _ in per_scan)
    rng = [r for _, g, _ in per_scan for r in g]
    inten = [x for _, _, it in per_scan for x in it]
    return dict(scans=len(per_scan), beams=beams, valid_share=(len(rng) / beams) if beams else 0.0,
                median=statistics.median(rng) if rng else float('nan'), p10=pct(rng, 0.10), p90=pct(rng, 0.90),
                intensity=statistics.median(inten) if inten else None)


def line(bearing, s):
    if not s['beams']:
        return '%+7.1f deg | no beams in this window (outside the FOV?)' % bearing
    if s['median'] != s['median']:
        return '%+7.1f deg | NO RETURN in %d beams over %d scans' % (bearing, s['beams'], s['scans'])
    return ('%+7.1f deg | median %6.3f m | p10..p90 %6.3f..%6.3f m | valid %5.1f %% of %d beams | intensity %s'
            % (bearing, s['median'], s['p10'], s['p90'], 100.0 * s['valid_share'], s['beams'],
               '-' if s['intensity'] is None else '%.0f' % s['intensity']))


def self_test():
    inc = math.radians(0.5)
    amin = -math.pi
    nb = 720
    rng = [5.0] * nb
    it = [100.0] * nb
    for i in range(nb):
        a = wrap_deg(math.degrees(amin + i * inc))
        if abs(a) <= 2.0:
            rng[i], it[i] = 2.0, 40.0                   # target ahead at 2 m, weaker return
        if abs(a - 90.0) <= 2.0:
            rng[i] = float('inf')                       # nothing returned on the left
        if abs(a + 90.0) <= 2.0 and int(a * 2) % 2:
            rng[i] = 0.0                                # half the beams invalid on the right
    n, g, x = sector_values(amin, inc, rng, it, 0.05, 30.0, 0.0, 2.0)
    assert n == 9 and g == [2.0] * 9 and x == [40.0] * 9, (n, g, x)
    s = summarise([(n, g, x)] * 3)
    assert s['median'] == 2.0 and s['valid_share'] == 1.0 and s['intensity'] == 40.0 and s['beams'] == 27, s
    assert 'median  2.000 m' in line(0.0, s) and 'valid 100.0 %' in line(0.0, s)
    s90 = summarise([sector_values(amin, inc, rng, it, 0.05, 30.0, 90.0, 2.0)])
    assert s90['valid_share'] == 0.0 and 'NO RETURN' in line(90.0, s90), s90
    sm = summarise([sector_values(amin, inc, rng, it, 0.05, 30.0, -90.0, 2.0)])
    assert 0.3 < sm['valid_share'] < 0.7 and sm['median'] == 5.0, sm
    n180, _, _ = sector_values(amin, inc, rng, [], 0.05, 30.0, 180.0, 1.0)      # wrap at +/-180
    assert n180 == 5, n180
    assert 'no beams' in line(10.0, summarise([(0, [], [])]))
    assert abs(pct([1.0, 2.0, 3.0, 4.0, 5.0], 0.1) - 1.4) < 1e-12
    print('PASS: sector selection (window, +/-180 wrap), valid share (inf / 0 refused), median / p10..p90,')
    print('      intensity of valid beams only, NO RETURN and no-beam lines. No ROS imported.')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--bearings', default='0,45,-45,90,-90', help='degrees, laser frame, + = left (default %(default)s)')
    ap.add_argument('--window', type=float, default=2.0, help='+/- degrees around each bearing (default 2)')
    ap.add_argument('--scans', type=int, default=30, help='scans to collect (~1 s at 30 Hz; default 30)')
    ap.add_argument('--topic', default='/scan')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return
    bearings = [float(b) for b in args.bearings.split(',') if b.strip()]
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('scan_probe')
    got = []
    node.create_subscription(LaserScan, args.topic, got.append, qos_profile_sensor_data)
    try:
        t_end = node.get_clock().now().nanoseconds * 1e-9 + 10.0
        while len(got) < args.scans and node.get_clock().now().nanoseconds * 1e-9 < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not got:
        sys.exit('no %s within 10 s: LiDAR launch running? same ROS_DOMAIN_ID / local_env.sh?' % args.topic)
    m = got[0]
    print('%d scans on %s: %d beams, %.2f..%.2f deg, step %.3f deg, range %.2f..%.1f m, intensities %s'
          % (len(got), args.topic, len(m.ranges), math.degrees(m.angle_min), math.degrees(m.angle_max),
             math.degrees(m.angle_increment), m.range_min, m.range_max, 'yes' if len(m.intensities) else 'no'))
    for b in bearings:
        per = [sector_values(s.angle_min, s.angle_increment, s.ranges, s.intensities, s.range_min, s.range_max,
                             b, args.window) for s in got]
        print(line(b, summarise(per)))


if __name__ == '__main__':
    main()
