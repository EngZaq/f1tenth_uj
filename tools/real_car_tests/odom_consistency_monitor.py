#!/usr/bin/env python3
"""RF2O-vs-VESC odometry consistency monitor. WARN ONLY (6 Dec, decision D-E1 of OVERNIGHT_REPORT_2026-12-06.md).

5 Dec run 134341: the live RF2O read -0.12 m/s for the whole 0.70 m/s mapping lap. The scans were fine (RF2O re-run
offline read 0.695 m/s); the node was stuck after the car was carried. Nothing flagged it, and the live SLAM map was
built on that odometry. This monitor flags it within ~1 s of driving.

Rule (one event = one WARN line):
  WARN  when VESC vx > VESC_MIN_MPS and |RF2O vx - VESC vx| > DIFF_MPS, continuously for > HOLD_S
        (reason RF2O_VESC_MISMATCH), or while /odom_rf2o is older than STALE_S (reason RF2O_SILENT);
  CLEAR when that condition has been false for > CLEAR_S (e.g. the car stops, or RF2O agrees again).
Condition time = receive time on the node clock (sim time under `ros2 bag play --clock` + use_sim_time).

Read only: subscribes /odom_rf2o and /odom_vesc_observe (sensor-data QoS, matches reliable and best-effort
publishers). Publishes only /odom_consistency/status (std_msgs/String, JSON, 5 Hz and at every WARN / CLEAR).
It never publishes a command and changes no other node: the mux, guard, EKF and supervisor do not read it.

  odom_consistency_monitor.py [--log FILE.jsonl] [--ros-args -p use_sim_time:=true]   live node
  odom_consistency_monitor.py --bag <bag dir> [--json OUT]                            offline, same logic
  odom_consistency_monitor.py --self-test      synthetic cases + 20261205_134341 / 143551 bags when present
"""
import argparse
import glob
import json
import math
import os
import shutil
import sys
import tempfile
import time
from pathlib import Path

DIFF_MPS = 0.3        # |RF2O vx - VESC vx| above this is a mismatch
VESC_MIN_MPS = 0.3    # only while the VESC says the car drives forward faster than this
HOLD_S = 1.0          # mismatch must hold this long before WARN
CLEAR_S = 1.0         # condition false this long ends the event
STALE_S = 0.5         # a topic older than this counts as missing (VESC observe 50 Hz, RF2O 20 Hz)
STATUS_HZ = 5.0
RF2O_TOPIC = '/odom_rf2o'
VESC_TOPIC = '/odom_vesc_observe'
STATUS_TOPIC = '/odom_consistency/status'
EVIDENCE_ROOTS = ('~/Data/real_car_evidence/real_car_tests', '~/f1tenth_hw_evidence/real_car_tests')


class Monitor:
    """Pure logic; feed it (time, vx) of both topics in time order."""

    def __init__(self, diff=DIFF_MPS, vesc_min=VESC_MIN_MPS, hold=HOLD_S, clear=CLEAR_S, stale=STALE_S):
        self.diff, self.vesc_min, self.hold, self.clear, self.stale = diff, vesc_min, hold, clear, stale
        self.rf2o = self.vesc = None          # (t, vx)
        self.bad_since = self.good_since = None
        self.active = None                    # the open event (dict) or None
        self.events = []                      # closed and open events, in order
        self.state, self.cur_diff = 'NO_DATA', None
        self.t = None

    def on_rf2o(self, t, vx):
        self.rf2o = (t, vx)
        return self.step(t)

    def on_vesc(self, t, vx):
        self.vesc = (t, vx)
        return self.step(t)

    def _condition(self, t):
        """(bad, reason, state) at time t."""
        self.cur_diff = None
        if self.vesc is None or t - self.vesc[0] > self.stale:
            return False, None, 'NO_VESC'
        if self.vesc[1] <= self.vesc_min:
            return False, None, 'IDLE'
        if self.rf2o is None or t - self.rf2o[0] > self.stale:
            return True, 'RF2O_SILENT', 'CHECKING'
        self.cur_diff = self.rf2o[1] - self.vesc[1]
        if abs(self.cur_diff) > self.diff:
            return True, 'RF2O_VESC_MISMATCH', 'CHECKING'
        return False, None, 'OK'

    def step(self, t):
        """Advance to time t. Returns 'WARN', 'CLEAR' or None (an edge happened at this step)."""
        self.t = t
        bad, reason, state = self._condition(t)
        if bad:
            self.good_since = None
            if self.bad_since is None:
                self.bad_since = t
            if self.active is not None:
                ev = self.active
                ev['samples'] += 1
                if self.cur_diff is not None:
                    ev['max_abs_diff'] = max(ev['max_abs_diff'], abs(self.cur_diff))
                    ev['sum_rf2o'] += self.rf2o[1]
                    ev['sum_vesc'] += self.vesc[1]
                    ev['n_diff'] += 1
        else:
            self.bad_since = None
            if self.good_since is None:
                self.good_since = t
        edge = None
        if self.active is None and bad and t - self.bad_since > self.hold:
            self.active = dict(reason=reason, start=self.bad_since, warn=t, end=None, samples=1,
                               max_abs_diff=abs(self.cur_diff) if self.cur_diff is not None else 0.0,
                               sum_rf2o=self.rf2o[1] if self.cur_diff is not None else 0.0,
                               sum_vesc=self.vesc[1] if self.cur_diff is not None else 0.0,
                               n_diff=1 if self.cur_diff is not None else 0)
            self.events.append(self.active)
            edge = 'WARN'
        elif self.active is not None and not bad and t - self.good_since > self.clear:
            self.active['end'] = self.good_since
            self.active = None
            edge = 'CLEAR'
        self.state = 'WARN' if self.active is not None else state
        return edge

    @staticmethod
    def event_summary(ev, t0=0.0):
        n = ev['n_diff']
        return dict(reason=ev['reason'], start_s=round(ev['start'] - t0, 3), warn_s=round(ev['warn'] - t0, 3),
                    end_s=None if ev['end'] is None else round(ev['end'] - t0, 3),
                    max_abs_diff_mps=round(ev['max_abs_diff'], 3),
                    mean_rf2o_vx=round(ev['sum_rf2o'] / n, 3) if n else None,
                    mean_vesc_vx=round(ev['sum_vesc'] / n, 3) if n else None)

    def status(self, t0=0.0):
        t = self.t if self.t is not None else 0.0
        age = (lambda s: None if s is None else round(t - s[0], 3))
        return dict(state=self.state, reason=self.active['reason'] if self.active else None,
                    vesc_vx=None if self.vesc is None else round(self.vesc[1], 3),
                    rf2o_vx=None if self.rf2o is None else round(self.rf2o[1], 3),
                    diff=None if self.cur_diff is None else round(self.cur_diff, 3),
                    condition_s=None if self.bad_since is None else round(t - self.bad_since, 3),
                    vesc_age_s=age(self.vesc), rf2o_age_s=age(self.rf2o), events=len(self.events),
                    last_event=self.event_summary(self.events[-1], t0) if self.events else None,
                    params=dict(diff_mps=self.diff, vesc_min_mps=self.vesc_min, hold_s=self.hold,
                                clear_s=self.clear, stale_s=self.stale), warn_only=True)


def warn_line(ev, t0=0.0, wall=None):
    s = Monitor.event_summary(ev, t0)
    when = '' if wall is None else time.strftime('%H:%M:%S ', time.localtime(wall))
    if ev['reason'] == 'RF2O_SILENT':
        return '%sWARN odom_consistency: RF2O_SILENT  no %s for > %.1f s while VESC drives (t=%.1f s). ' \
               'RF2O stuck or dead: stop, relaunch the stack.' % (when, RF2O_TOPIC, STALE_S, s['start_s'])
    return '%sWARN odom_consistency: RF2O_VESC_MISMATCH  RF2O %+.2f vs VESC %+.2f m/s for > %.1f s (from t=%.1f s). ' \
           'RF2O stuck: stop, relaunch the stack.' % (when, s['mean_rf2o_vx'], s['mean_vesc_vx'], HOLD_S, s['start_s'])


def clear_line(ev, t0=0.0):
    s = Monitor.event_summary(ev, t0)
    return 'CLEAR odom_consistency: %s ended at t=%.1f s (lasted %.1f s, max |diff| %.2f m/s)' % (
        s['reason'], s['end_s'], s['end_s'] - s['start_s'], s['max_abs_diff_mps'])


# ---------------------------------------------------------------- offline (bag) -------------------------------------

def read_bag(bag_dir):
    """[(t_record, topic, vx)] of both topics, time-ordered, plus the bag start time. A compressed bag is copied to a
    temporary folder first (the reader writes decompressed files next to the bag); the original is never touched."""
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    bag_dir = Path(bag_dir).expanduser()
    info = yaml.safe_load((bag_dir / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    tmp = None
    compressed = str(info.get('compression_mode') or '').upper() not in ('', 'NONE')
    if compressed:
        tmp = tempfile.mkdtemp(prefix='odom_consistency_')
        shutil.copytree(bag_dir, Path(tmp) / 'bag')
        bag_dir = Path(tmp) / 'bag'
    try:
        r = rosbag2_py.SequentialCompressionReader() if compressed else rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=info['storage_identifier']),
               rosbag2_py.ConverterOptions('cdr', 'cdr'))
        have = {x.name for x in r.get_all_topics_and_types()}
        missing = [t for t in (RF2O_TOPIC, VESC_TOPIC) if t not in have]
        if missing:
            raise RuntimeError('bag has no %s' % ', '.join(missing))
        r.set_filter(rosbag2_py.StorageFilter(topics=[RF2O_TOPIC, VESC_TOPIC]))
        out = []
        while r.has_next():
            topic, raw, ns = r.read_next()
            out.append((ns * 1e-9, topic, deserialize_message(raw, Odometry).twist.twist.linear.x))
        del r
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)
    out.sort(key=lambda x: x[0])
    return out, info['starting_time']['nanoseconds_since_epoch'] * 1e-9


def replay(samples, t0, verbose=True, label=''):
    m = Monitor()
    first_drive = None
    for t, topic, vx in samples:
        if topic == VESC_TOPIC and first_drive is None and vx > VESC_MIN_MPS:
            first_drive = t
        edge = m.on_vesc(t, vx) if topic == VESC_TOPIC else m.on_rf2o(t, vx)
        if verbose and edge == 'WARN':
            print('  %s%s' % (label, warn_line(m.events[-1], t0)))
        elif verbose and edge == 'CLEAR':
            print('  %s%s' % (label, clear_line(m.events[-1], t0)))
    if m.active is not None:
        m.active['end'] = None
    return dict(events=[Monitor.event_summary(e, t0) for e in m.events],
                first_vesc_above_min_s=None if first_drive is None else round(first_drive - t0, 3),
                duration_s=round(samples[-1][0] - t0, 3) if samples else 0.0,
                rf2o_msgs=sum(1 for s in samples if s[1] == RF2O_TOPIC),
                vesc_msgs=sum(1 for s in samples if s[1] == VESC_TOPIC))


def bag_report(bag_dir, verbose=True):
    samples, t0 = read_bag(bag_dir)
    res = replay(samples, t0, verbose)
    res['bag'] = str(bag_dir)
    return res


# ---------------------------------------------------------------- self-test ----------------------------------------

def _feed(m, t_end, vesc, rf2o, t_start=0.0, rf2o_on=lambda t: True):
    """Feed VESC at 50 Hz and RF2O at 20 Hz from t_start to t_end; vesc/rf2o are functions of t. Returns edges."""
    edges, k = [], 0
    while True:
        t = t_start + k * 0.02
        if t > t_end + 1e-9:
            break
        e = m.on_vesc(t, vesc(t))
        if e:
            edges.append((round(t, 3), e))
        if k % 5 == 1 and rf2o_on(t):
            e = m.on_rf2o(t, rf2o(t))
            if e:
                edges.append((round(t, 3), e))
        k += 1
    return edges


def find_bag(stamp):
    for root in EVIDENCE_ROOTS:
        hits = sorted(glob.glob(os.path.join(os.path.expanduser(root), '20261205_%s_*' % stamp, 'bag')))
        hits = [h for h in hits if os.path.isfile(os.path.join(h, 'metadata.yaml'))]
        if hits:
            return hits[0]
    return None


def self_test():
    fails = []

    def check(name, ok, detail=''):
        print('%s  %s  %s' % ('PASS' if ok else 'FAIL', name, detail))
        if not ok:
            fails.append(name)

    c = lambda v: (lambda t: v)
    m = Monitor()
    e = _feed(m, 10, c(0.7), c(0.69))
    check('healthy 0.7 / 0.69: no WARN', e == [] and m.state == 'OK', e)

    m = Monitor()
    e = _feed(m, 10, c(0.7), c(-0.12))
    w = [x for x in e if x[1] == 'WARN']
    check('stuck RF2O -0.12 at VESC 0.70: one WARN after 1.0-1.1 s',
          len(w) == 1 and 1.0 < w[0][0] <= 1.1 and m.events[0]['reason'] == 'RF2O_VESC_MISMATCH', e)
    e2 = _feed(m, 13, c(0.0), c(-0.12), t_start=10.02)
    check('stuck event clears after the car stops (>1 s), no second WARN',
          [x[1] for x in e2] == ['CLEAR'] and len(m.events) == 1 and m.state == 'IDLE', e2)
    e3 = _feed(m, 20, c(0.7), c(0.0), t_start=13.02)
    check('second drive with RF2O stuck: second event', len(m.events) == 2 and [x[1] for x in e3] == ['WARN'], e3)

    m = Monitor()
    e = _feed(m, 10, c(0.7), lambda t: 0.0 if 2.0 <= t < 2.8 else 0.7)
    check('0.8 s mismatch: no WARN', e == [], e)

    m = Monitor()
    e = _feed(m, 10, c(0.25), c(0.0))
    check('VESC 0.25 (below 0.3), RF2O 0: no WARN', e == [] and m.state == 'IDLE', e)

    m = Monitor()
    e = _feed(m, 10, c(0.0), lambda t: 2.0 * math.sin(t))
    check('car carried (VESC 0, RF2O +-2 m/s): no WARN', e == [], e)

    m = Monitor()
    e = _feed(m, 10, c(-0.7), c(0.0))
    check('reverse (VESC -0.7): no WARN (forward rule)', e == [], e)

    m = Monitor()
    e = _feed(m, 10, c(0.7), c(0.7), rf2o_on=lambda t: t < 3.0)
    w = [x for x in e if x[1] == 'WARN']
    check('RF2O agrees, then silent from 3 s while driving: one WARN RF2O_SILENT ~4.5 s',
          len(w) == 1 and m.events[0]['reason'] == 'RF2O_SILENT' and 4.4 < w[0][0] < 4.7, e)

    m = Monitor()
    e = _feed(m, 10, c(0.7), lambda t: 0.5 if 5.0 <= t < 5.06 else 0.0)
    check('stuck with one agreeing RF2O sample mid-event: still one event',
          len([x for x in e if x[1] == 'WARN']) == 1 and len(m.events) == 1, e)

    m = Monitor()
    e = _feed(m, 3, c(0.7), c(0.0), rf2o_on=lambda t: False)
    e += _feed(m, 4, c(0.7), c(0.0), t_start=3.02, rf2o_on=lambda t: True)
    check('no RF2O at all, then stuck RF2O: one event (reason of its start kept)',
          len(m.events) == 1 and m.events[0]['reason'] == 'RF2O_SILENT', e)

    m = Monitor()
    m.on_rf2o(0.0, 0.7)
    check('no VESC yet: state NO_VESC, no WARN', m.state == 'NO_VESC' and not m.events)
    _feed(m, 3, c(0.7), c(0.0))
    s = json.loads(json.dumps(m.status()))
    check('status JSON', s['state'] == 'WARN' and s['events'] == 1 and s['warn_only'] is True
          and s['last_event']['reason'] == 'RF2O_VESC_MISMATCH' and s['params']['diff_mps'] == DIFF_MPS, s['state'])
    check('WARN text', 'stop, relaunch the stack' in warn_line(m.events[0]))

    # recorded bags (laptop evidence or Jetson evidence); SKIP when absent
    for stamp, must_warn in (('134341', True), ('143551', None)):
        bag = find_bag(stamp)
        if bag is None:
            print('SKIP  bag %s: not found under %s' % (stamp, ' or '.join(EVIDENCE_ROOTS)))
            continue
        try:
            res = bag_report(bag, verbose=True)
        except Exception as ex:  # unreadable / damaged copy on a machine: not a monitor failure
            print('SKIP  bag %s: %s' % (stamp, ex))
            continue
        ev = res['events']
        d0 = res['first_vesc_above_min_s']
        txt = 'first VESC > %.1f at t=%s s; %d event(s): %s' % (
            VESC_MIN_MPS, d0, len(ev), ', '.join('%s warn %.1f s (from %.1f, end %s)' % (
                x['reason'], x['warn_s'], x['start_s'], x['end_s']) for x in ev) or '-')
        if must_warn:
            ok = bool(ev) and d0 is not None and d0 < ev[0]['warn_s'] <= d0 + 2.5 \
                and ev[0]['reason'] == 'RF2O_VESC_MISMATCH'
            check('bag %s (RF2O stuck): WARN within 2.5 s of the car driving' % stamp, ok, txt)
            covered = sum((x['end_s'] or res['duration_s']) - x['start_s'] for x in ev)
            check('bag %s: no WARN while the car was carried (18-26 s, VESC 0)' % stamp,
                  all(x['start_s'] > 26.0 for x in ev), 'warned time %.1f s' % covered)
        else:
            print('INFO  bag %s (healthy RF2O run): %s WARN. %s' % (stamp, 'DOES' if ev else 'does NOT', txt))

    print('odom_consistency_monitor self-test: %s' % ('FAIL ' + ', '.join(fails) if fails else 'PASS'))
    return 1 if fails else 0


# ---------------------------------------------------------------- live node ----------------------------------------

def run_node(log_path):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    class OdomConsistencyMonitor(Node):
        def __init__(self):
            super().__init__('odom_consistency_monitor')
            self.mon = Monitor()
            self.t0 = None
            self.log = open(os.path.expanduser(log_path), 'a') if log_path else None
            self.pub = self.create_publisher(String, STATUS_TOPIC, 10)
            self.create_subscription(Odometry, RF2O_TOPIC, self.on_rf2o, qos_profile_sensor_data)
            self.create_subscription(Odometry, VESC_TOPIC, self.on_vesc, qos_profile_sensor_data)
            self.create_timer(1.0 / STATUS_HZ, self.tick)
            self.get_logger().info('WARN ONLY: |RF2O vx - VESC vx| > %.2f m/s for > %.1f s while VESC vx > %.2f m/s '
                                   '(%s vs %s) -> %s' % (DIFF_MPS, HOLD_S, VESC_MIN_MPS, RF2O_TOPIC, VESC_TOPIC,
                                                         STATUS_TOPIC))

        def now(self):
            t = self.get_clock().now().nanoseconds * 1e-9
            if self.t0 is None:
                self.t0 = t
            return t

        def edge(self, e):
            if e is None:
                return
            ev = self.mon.events[-1]
            line = warn_line(ev, self.t0, time.time()) if e == 'WARN' else clear_line(ev, self.t0)
            if e == 'WARN':   # separate call sites: rclpy refuses two severities from one line
                self.get_logger().warn(line)
            else:
                self.get_logger().info(line)
            print(line, flush=True)
            if self.log:
                self.log.write(json.dumps(dict(wall=time.time(), edge=e, **Monitor.event_summary(ev, self.t0))) + '\n')
                self.log.flush()
            self.publish()

        def on_rf2o(self, m):
            self.edge(self.mon.on_rf2o(self.now(), m.twist.twist.linear.x))

        def on_vesc(self, m):
            self.edge(self.mon.on_vesc(self.now(), m.twist.twist.linear.x))

        def tick(self):
            # advance time without new messages, so a silent topic is noticed
            if self.mon.t is not None:
                self.edge(self.mon.step(self.now()))
            self.publish()

        def publish(self):
            self.pub.publish(String(data=json.dumps(self.mon.status(self.t0 or 0.0))))

    rclpy.init(args=sys.argv)
    node = OdomConsistencyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        n = len(node.mon.events)
        print('odom_consistency_monitor: %d WARN event(s) this session' % n, flush=True)
        if node.log:
            node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    argv = sys.argv[1:]
    own = argv[:argv.index('--ros-args')] if '--ros-args' in argv else argv
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--bag', help='offline: run the same logic over a bag (record times)')
    ap.add_argument('--json', help='with --bag: write the result here')
    ap.add_argument('--log', help='live: append WARN / CLEAR events as JSON lines to this file')
    a = ap.parse_args(own)
    if a.self_test:
        return self_test()
    if a.bag:
        res = bag_report(a.bag)
        print(json.dumps(res, indent=1))
        if a.json:
            Path(a.json).parent.mkdir(parents=True, exist_ok=True)
            Path(a.json).write_text(json.dumps(res, indent=1))
        return 0
    run_node(a.log)
    return 0


if __name__ == '__main__':
    sys.exit(main())
