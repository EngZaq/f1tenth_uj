#!/usr/bin/env python3
"""Replay monitor for the offline slam_toolbox builds (Moatasem, 19 Dec): what reaches slam_toolbox and when.

Runs as its own process next to hall_loop_map.py's replay (hall_loop_map.py --monitor starts and stops it), so it
does not load the /tf_bag relay's executor. Wall time = time.monotonic(). One CSV row per event:
  scan   stamp of every /scan delivered (sensor-data QoS, as slam_toolbox subscribes)
  tfbag  stamp of every odom -> base_link on /tf_bag (bag play, before the relay)
  tfout  the same transforms on /tf (after the Python relay): relay delay = wall(tfout) - wall(tfbag)
  recv   map -> odom on /tf from slam_toolbox, stamp - transform_timeout = the scan its laserCallback last
         received (publishTransformLoop, every transform_publish_period; a lower bound when 2 scans arrive within
         one period)
  node   /pose: one per scan added to the pose graph (SlamToolbox::addScan, processed == true), stamp = the scan's
  clock  /clock (sim time in the stamp column)
  cpu    cumulative CPU seconds (utime + stime, all threads) of --pid, every 0.2 s (stamp column)
  slam_replay_monitor.py --out CSV --pid PID [--transform-timeout 0.2]
  slam_replay_monitor.py --self-test      (the analysis on a synthetic event list; no ROS)
Analysis: summarize(csv, bag_scan_count, transform_timeout) -> dict (see the keys there).
"""
import argparse
import csv
import os
import signal
import sys
import time

KINDS = ('scan', 'tfbag', 'tfout', 'recv', 'node', 'clock', 'cpu')


def cpu_seconds(pid):
    try:
        f = open('/proc/%d/stat' % pid).read().rsplit(')', 1)[1].split()
    except OSError:
        return None
    return (int(f[11]) + int(f[12])) / os.sysconf('SC_CLK_TCK')


def run(out, pid, tt):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    rclpy.init()
    node = rclpy.create_node('slam_replay_monitor')
    rows = []
    mono = time.monotonic

    def st(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_tf(kind):
        def f(msg):
            w = mono()
            for tr in msg.transforms:
                p, c = tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/')
                if p == 'odom' and c == 'base_link':
                    rows.append((kind, st(tr.header), w))
                elif kind == 'tfout' and p == 'map' and c == 'odom':
                    rows.append(('recv', st(tr.header) - tt, w))
        return f
    rel = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(LaserScan, '/scan', lambda m: rows.append(('scan', st(m.header), mono())),
                             qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf_bag', on_tf('tfbag'), rel)
    node.create_subscription(TFMessage, '/tf', on_tf('tfout'), rel)
    node.create_subscription(PoseWithCovarianceStamped, '/pose', lambda m: rows.append(('node', st(m.header), mono())),
                             QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    node.create_subscription(Clock, '/clock', lambda m: rows.append(('clock', m.clock.sec + m.clock.nanosec * 1e-9,
                                                                     mono())), qos_profile_sensor_data)

    def tick():
        c = cpu_seconds(pid)
        if c is not None:
            rows.append(('cpu', c, mono()))
    node.create_timer(0.2, tick)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    while not stop and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
    with open(out, 'w', newline='') as fp:
        w = csv.writer(fp)
        w.writerow(['kind', 'stamp', 'wall'])
        w.writerows(('%s' % k, '%.6f' % s, '%.6f' % t) for k, s, t in rows)
    node.destroy_node()
    rclpy.try_shutdown()


# ---------------------------------------------------------------- analysis (pure)

def load(path):
    ev = {k: [] for k in KINDS}
    with open(path) as fp:
        for r in csv.DictReader(fp):
            ev[r['kind']].append((float(r['stamp']), float(r['wall'])))
    return ev


def pct(v, q):
    v = sorted(v)
    if not v:
        return None
    i = min(len(v) - 1, max(0, int(round(q / 100.0 * (len(v) - 1)))))
    return v[i]


def expected_late(scans, nodes, odom=None, min_interval=0.5, min_travel=0.1):
    """For every graph node after the first: the scan slam_toolbox would have taken (SlamToolbox::shouldProcessScan:
    the first delivered scan with stamp >= previous node + minimum_time_interval and, with odom [(t, x, y, ...)],
    moved^2 >= 0.8 * minimum_travel_distance^2 since the previous node) vs the node it took. -> (late nodes, scans
    skipped in total, [(t of the expected scan, scans skipped)]). A late node = its expected scan never reached the
    callback (dropped) or was rejected later (karto's own HasMovedEnough)."""
    import bisect
    ot = [o[0] for o in odom] if odom else None

    def pos(t):
        if not odom:
            return None
        i = min(max(1, bisect.bisect_left(ot, t)), len(ot) - 1)
        a, b = odom[i - 1], odom[i]
        f = 0.0 if b[0] == a[0] else min(1.0, max(0.0, (t - a[0]) / (b[0] - a[0])))
        return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])
    late, skipped, where = 0, 0, []
    for prev, cur in zip(nodes, nodes[1:]):
        p0 = pos(prev)
        i = bisect.bisect_left(scans, prev + min_interval - 1e-6)
        exp = None
        while i < len(scans) and scans[i] <= cur + 1e-6:
            q = pos(scans[i])
            if p0 is None or (q[0] - p0[0]) ** 2 + (q[1] - p0[1]) ** 2 >= 0.8 * min_travel ** 2:
                exp = i
                break
            i += 1
        if exp is not None and scans[exp] < cur - 1e-4:
            n = bisect.bisect_left(scans, cur - 1e-4) - exp
            late += 1
            skipped += n
            where.append((scans[exp], n))
    return late, skipped, where


def summarize(ev, bag_scans=None, t0=None, window=None, odom=None, min_interval=0.5, min_travel=0.1):
    """ev = load(csv). t0 = time origin (default: first scan stamp); window = (a, b) s after t0 for the node count
    (e.g. the hairpin). -> dict: scans_bag, scans_delivered, scans_received (>=), nodes, nodes_in_window,
    node_gap_max_s, relay delay (median / p95 / max ms), clock (sim/wall slope, max wall gap), cpu (mean / max %
    over 1 s), node latency (scan arrival -> /pose, median / max ms and when)."""
    scans = sorted(set(s for s, _ in ev['scan']))
    t0 = scans[0] if t0 is None and scans else t0
    recv = sorted(set(round(s, 4) for s, _ in ev['recv'] if s > 0))
    scan_set = set(round(s, 4) for s in scans)
    recv_ok = [s for s in recv if s in scan_set]
    nodes = sorted(set(s for s, _ in ev['node']))
    out = dict(scans_bag=bag_scans, scans_delivered=len(scans), scans_received=len(recv_ok), nodes=len(nodes))
    if nodes:
        late, skipped, where = expected_late(scans, nodes, odom, min_interval, min_travel)
        out['nodes_late'] = late
        out['scans_skipped_at_nodes'] = skipped
        out['late_at_s'] = [(round(t - t0, 2), n) for t, n in where]
        g = [b - a for a, b in zip(nodes, nodes[1:])]
        out['node_gap_median_s'] = round(pct(g, 50), 3) if g else None
        out['node_gap_max_s'] = round(max(g), 3) if g else None
        out['node_times_s'] = [round(n - t0, 3) for n in nodes]
        if window:
            out['nodes_in_window'] = sum(window[0] <= n - t0 <= window[1] for n in nodes)
    # relay delay: same odom -> base_link stamp on /tf_bag and on /tf
    bag_w = {}
    for s, w in ev['tfbag']:
        bag_w.setdefault(round(s, 6), w)
    d = [w - bag_w[round(s, 6)] for s, w in ev['tfout'] if round(s, 6) in bag_w]
    d = [x for x in d if x >= -0.001]
    if d:
        out['relay_ms'] = dict(median=round(1e3 * pct(d, 50), 2), p95=round(1e3 * pct(d, 95), 2),
                               max=round(1e3 * max(d), 1), n=len(d), missing=len(ev['tfbag']) - len(d))
    sw_all = [w for _, w in ev['scan']]
    w_a, w_b = (min(sw_all), max(sw_all)) if sw_all else (None, None)
    c = sorted((r for r in ev['clock'] if w_a is not None and w_a <= r[1] <= w_b), key=lambda r: r[1])
    if len(c) > 10:
        dw = [b[1] - a[1] for a, b in zip(c, c[1:])]
        span_sim, span_wall = c[-1][0] - c[0][0], c[-1][1] - c[0][1]
        out['clock'] = dict(sim_per_wall=round(span_sim / span_wall, 4) if span_wall > 0 else None,
                            max_wall_gap_ms=round(1e3 * max(dw), 1), n=len(c))
    cpu = sorted(ev['cpu'], key=lambda r: r[1])
    if len(cpu) > 5:
        per = []
        for i in range(len(cpu)):
            j = next((k for k in range(i, len(cpu)) if cpu[k][1] - cpu[i][1] >= 1.0), None)
            if j is None:
                break
            per.append(100.0 * (cpu[j][0] - cpu[i][0]) / (cpu[j][1] - cpu[i][1]))
        if per:
            out['cpu_pct'] = dict(mean=round(sum(per) / len(per), 1), max=round(max(per), 1))
    # node latency: scan arrival at the monitor -> its /pose
    sw = {}
    for s, w in ev['scan']:
        sw.setdefault(round(s, 4), w)
    lat = [(w - sw[round(s, 4)], s) for s, w in ev['node'] if round(s, 4) in sw]
    if lat:
        mx = max(lat)
        out['node_latency_ms'] = dict(median=round(1e3 * pct([x for x, _ in lat], 50), 1), max=round(1e3 * mx[0], 1),
                                      max_at_s=round(mx[1] - t0, 1),
                                      over_100ms=sum(x > 0.1 for x, _ in lat))
    # scans delivered but never seen by laserCallback, in time order: where are the misses
    miss = [s for s in scans if round(s, 4) not in set(recv_ok)]
    out['scans_not_seen_received'] = len(miss)          # includes bursts (2 callbacks in one TF period)
    out['not_seen_times_s'] = [round(s - t0, 2) for s in miss[:400]]
    return out


def self_test():
    ev = {k: [] for k in KINDS}
    for i in range(300):                             # 30 Hz scans, 10 s
        s = 100.0 + i / 30.0
        ev['scan'].append((s, 5.0 + i / 30.0))
        if i % 7:                                    # every 7th scan never reaches the callback
            ev['recv'].append((s, 5.0 + i / 30.0 + 0.001))
        if i % 15 == 0:                              # a node every 0.5 s, 20 ms after its scan
            ev['node'].append((s, 5.0 + i / 30.0 + 0.020))
    for i in range(320):
        s = 100.0 + i / 32.0
        ev['tfbag'].append((s, 5.0 + i / 32.0))
        ev['tfout'].append((s, 5.0 + i / 32.0 + 0.004))
    for i in range(1000):
        ev['clock'].append((100.0 + i * 0.01, 5.0 + i * 0.01))
    for i in range(50):
        ev['cpu'].append((0.5 * i * 0.2, 5.0 + i * 0.2))          # 50 % CPU
    s = summarize(ev, bag_scans=300, window=(2.0, 4.0))
    assert s['scans_delivered'] == 300 and s['scans_received'] == 300 - 43 and s['scans_not_seen_received'] == 43, s
    assert s['nodes_late'] == 0 and s['scans_skipped_at_nodes'] == 0, s
    # a node one scan late (its expected scan dropped) and one 3 scans late; odom: moving 0.5 m/s along x
    sc = [100.0 + i / 30.0 for i in range(300)]
    nd = [sc[0], sc[16], sc[30], sc[48]]
    od = [(100.0 + i / 30.0, 0.5 * i / 30.0, 0.0, 0.0) for i in range(300)]
    assert expected_late(sc, nd, od) == (2, 4, [(sc[15], 1), (sc[45], 3)]), expected_late(sc, nd, od)
    # standing still: no node is expected, none is late
    od0 = [(t, 0.0, 0.0, 0.0) for t in sc]
    assert expected_late(sc, [sc[0], sc[200]], od0)[0] == 0
    assert s['nodes'] == 20 and s['nodes_in_window'] == 5 and abs(s['node_gap_median_s'] - 0.5) < 1e-6, s
    assert abs(s['relay_ms']['median'] - 4.0) < 0.01 and s['relay_ms']['missing'] == 0, s['relay_ms']
    assert abs(s['clock']['sim_per_wall'] - 1.0) < 1e-6 and s['clock']['max_wall_gap_ms'] < 10.1
    assert abs(s['cpu_pct']['mean'] - 50.0) < 0.5, s['cpu_pct']
    assert abs(s['node_latency_ms']['median'] - 20.0) < 0.01 and s['node_latency_ms']['over_100ms'] == 0
    print('PASS: slam_replay_monitor: late nodes vs the expected scan (time gate + travel), delivered / received scans, nodes (+ window), relay delay, clock '
          'rate, CPU %, node latency on a synthetic event list.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out')
    ap.add_argument('--pid', type=int)
    ap.add_argument('--transform-timeout', type=float, default=0.2)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if not a.out or not a.pid:
        ap.error('--out and --pid (or --self-test)')
    run(a.out, a.pid, a.transform_timeout)
    return 0


if __name__ == '__main__':
    sys.exit(main())
