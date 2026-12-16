#!/usr/bin/env python3
"""stand_monitor.py (14 Dec, E): passive measurements for cpp_stand_check.sh, car on the stand. It ONLY subscribes
(never /drive, never /commands/*) and publishes nothing; it never arms or requests a mode. It reuses the supervisor's
own classes, so its verdicts are the supervisor's: auto_supervisor.EkfRate + AutoHold.ekf_trip (EKF watchdog, as if
ARMED), run_test.Ps4Pad + ps4_link_setup (LinkWatch / RosLinkWatch) + ps4_controller_check (controller check).

  stand_monitor.py rates  --seconds S [--topics t1 t2 ...]     message rate / gaps of each topic (default: EKF + inputs)
  stand_monitor.py ekf    --seconds S --out F.json              /ekf/odom + /ekf_shadow/in/* arrival times -> file
  stand_monitor.py ekf-report F.json --kill-wall T              rates before / after a kill at wall time T, max
                                                                gap, recovery time, watchdog verdict (as ARMED)
  stand_monitor.py ps4    --link-source python|cpp [--check] [--seconds S] [--moving]
                                                                (--check: the supervisor's interactive controller
                                                                check first) /ps4/joy rate, gaps, button events, CPU
  stand_monitor.py lost   --link-source python|cpp              user turns the controller off: first problem at the
                                                                supervisor tick (50 Hz) vs the last hidraw report;
                                                                then on again: link back
  stand_monitor.py imu    --seconds S --json F                  /imu/data_raw: rate, period p99 / max, gyro / accel
                                                                mean + std per axis, |g| (E1, one IMU impl at a time)
  stand_monitor.py imu-compare PY.json CPP.json                 E1 verdict: means within 3 std of the python run,
                                                                rate / period not worse
  stand_monitor.py guard  --seconds S [--speed V --decel D]      E3: swept_path_guard python AND cpp on the same live
                                                                /scan (steer 0): wall / thread-CPU ms, identical?
  stand_monitor.py --self-test
"""
import argparse
import json
import math
import resource
import statistics
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(1, str(Path(__file__).resolve().parents[2] / 'src' / 'f1tenth_bringup' / 'scripts'))   # E3 guard
import params as vp  # noqa: E402
import run_test as rt  # noqa: E402
import auto_supervisor as sup  # noqa: E402

EKF_TOPICS = [sup.EKF_TOPIC] + list(sup.EKF_INPUT_TOPICS)


def say(text):
    print(text, flush=True)


def check_topics(topics):
    for t in topics:
        if t == '/drive' or t.startswith('/commands/') or t.endswith('/drive'):
            raise SystemExit('stand_monitor: refusing to subscribe %s (never /drive or /commands/*)' % t)


def cpu_s():
    r = resource.getrusage(resource.RUSAGE_SELF)
    return r.ru_utime + r.ru_stime


def gap_stats(ts):
    """arrival times (s) -> dict(n, rate_hz, median_ms, p99_ms, max_ms)"""
    if len(ts) < 2:
        return dict(n=len(ts), rate_hz=0.0, median_ms=None, p99_ms=None, max_ms=None)
    g = sorted(b - a for a, b in zip(ts, ts[1:]))
    return dict(n=len(ts), rate_hz=(len(ts) - 1) / (ts[-1] - ts[0]), median_ms=1e3 * statistics.median(g),
                p99_ms=1e3 * g[min(len(g) - 1, int(math.ceil(0.99 * len(g))) - 1)], max_ms=1e3 * g[-1])


def fmt_stats(name, s):
    if s['median_ms'] is None:
        return '%-28s n %5d  (fewer than 2 messages)' % (name, s['n'])
    return '%-28s n %5d  %6.1f Hz  gap median %6.1f ms  p99 %6.1f ms  max %7.1f ms' % (
        name, s['n'], s['rate_hz'], s['median_ms'], s['p99_ms'], s['max_ms'])


def topic_type(name):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, Joy
    from std_msgs.msg import String
    if name == '/ekf_shadow/in/imu' or name.startswith('/imu'):
        return Imu
    if name.startswith('/ps4/joy'):
        return Joy
    if name in ('/control/status', rt.PS4_LINK_TOPIC):
        return String
    return Odometry


def record(topics, seconds):
    """-> {topic: [monotonic arrival times]}, cpu of this process over the window"""
    check_topics(topics)

    def factory():
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data

        class Mon(Node):
            def __init__(self):
                super().__init__('stand_monitor')
                self.lock, self.t = threading.Lock(), {t: [] for t in topics}
                for t in topics:
                    self.create_subscription(topic_type(t), t, lambda _m, t=t: self.on(t), qos_profile_sensor_data
                                             if t.startswith('/ps4/joy') or t.startswith('/imu') else 10)

            def on(self, t):
                with self.lock:
                    self.t[t].append(time.monotonic())
        return Mon()

    with rt.RosSession(factory) as node:
        c0, w0 = cpu_s(), time.monotonic()
        time.sleep(seconds)
        c1, w1 = cpu_s(), time.monotonic()
        with node.lock:
            return {t: list(v) for t, v in node.t.items()}, w0, 100.0 * (c1 - c0) / (w1 - w0)


def cmd_rates(a):
    topics = a.topics or EKF_TOPICS
    ts, _, _ = record(topics, a.seconds)
    ok = True
    for t in topics:
        s = gap_stats(ts[t])
        say(fmt_stats(t, s))
        if a.min_hz is not None and s['rate_hz'] < a.min_hz:
            ok = False
    if a.min_hz is not None:
        say('%s: every topic >= %.1f Hz' % ('PASS' if ok else 'FAIL', a.min_hz))
    return 0 if ok else 1


def cmd_ekf(a):
    ts, w0, _ = record(EKF_TOPICS, a.seconds)
    off = time.time() - time.monotonic()                  # monotonic -> wall for the kill time
    Path(a.out).write_text(json.dumps(dict(offset_wall_minus_mono=off, t0=w0, times=ts)))
    say('stand_monitor ekf: %s' % ', '.join('%s %d' % (t, len(v)) for t, v in ts.items()))
    return 0


def ekf_report(d, kill_wall, tick=1.0 / sup.HOLD_HZ):
    """d = cmd_ekf file, kill_wall = wall time of the kill -> dict (pure, testable)"""
    off = d['offset_wall_minus_mono']
    k = kill_wall - off                                   # kill in monotonic time
    ekf = d['times'][sup.EKF_TOPIC]
    out = dict(before={}, after={})
    for t, v in d['times'].items():
        out['before'][t] = gap_stats([x for x in v if x < k])
        out['after'][t] = gap_stats([x for x in v if x > k + 2.0])
    out['gaps'] = {}                                      # topic -> (max gap s, its start rel. to the kill)
    for t, v in d['times'].items():
        win = [x for x in v if x > k - 0.5]
        g = max(((b - a, a - k) for a, b in zip(win, win[1:])), default=(None, None))
        out['gaps'][t] = g
    out['max_gap_s'], out['max_gap_at_s'] = out['gaps'].get(sup.EKF_TOPIC, (None, None))
    # recovery: first tick after the kill where the 1 s rate is back >= EKF_ARM_MIN_HZ (25) for good
    rate, hold = sup.EkfRate(), sup.AutoHold()
    hold.state = 'ARMED'
    i, trip, back, low_seen = 0, None, None, False
    now, end = (ekf[0] if ekf else k), (ekf[-1] if ekf else k)
    while now <= end:
        while i < len(ekf) and ekf[i] <= now:
            rate.add(ekf[i])
            i += 1
        s = rate.sample(now)
        if now > k:
            why = hold.ekf_trip(now, s)
            if why and trip is None:
                trip = (now - k, why)
            if s[0] < sup.EKF_ARM_MIN_HZ:
                low_seen, back = True, None
            elif low_seen and back is None:
                back = now - k
        now += tick
    out['watchdog_trip'] = trip
    out['rate_back_s'] = back if low_seen else 0.0
    return out


def cmd_ekf_report(a):
    d = json.loads(Path(a.file).read_text())
    r = ekf_report(d, a.kill_wall)
    say('E2 rates before the kill (EKF and inputs):')
    for t, s in r['before'].items():
        say('  ' + fmt_stats(t, s))
    say('E2 rates from 2 s after the kill:')
    for t, s in r['after'].items():
        say('  ' + fmt_stats(t, s))
    for t, (g, at) in r['gaps'].items():
        say('E2 %-24s max gap from 0.5 s before the kill: %s' % (
            t, '%.3f s (starts %+.2f s from the kill)' % (g, at) if g is not None else '-'))
    rb = r['rate_back_s']
    say('E2 /ekf/odom 1 s rate back >= %.0f Hz: %s' % (
        sup.EKF_ARM_MIN_HZ, 'never dropped' if rb == 0.0 else ('%.2f s after the kill' % rb if rb is not None
                                                               else 'NOT back')))
    t = r['watchdog_trip']
    say('E2 supervisor EKF watchdog (AutoHold.ekf_trip, as if ARMED): %s' % (
        'would trip EKF_RATE_LOW at %+.2f s: %s' % t if t else 'no trip'))
    inputs = [t for t in sup.EKF_INPUT_TOPICS if t in r['gaps']]
    gap_in = max((r['gaps'][t][0] or 99.0) for t in inputs) if inputs else 99.0
    ok = (r['rate_back_s'] is not None and r['rate_back_s'] <= 2.0 and gap_in < 1.0 and
          r['after'][sup.EKF_TOPIC]['rate_hz'] >= sup.EKF_ARM_MIN_HZ and
          all(r['after'][t]['n'] > 0 for t in inputs))
    say('%s: E2 inputs back after the kill (largest input gap %.3f s < 1.0 s; A8 respawn test 0.55-0.61 s), '
        '/ekf/odom >= %.0f Hz after%s' % ('PASS' if ok else 'FAIL', gap_in, sup.EKF_ARM_MIN_HZ,
                                          '' if ok else ' -- see the numbers above'))
    return 0 if ok else 1


def p99(x):
    return x[min(len(x) - 1, int(math.ceil(0.99 * len(x))) - 1)]


def imu_stats(samples, arrivals):
    """samples = [(ax, ay, az, gx, gy, gz)], arrivals = monotonic times -> dict (pure)"""
    st = gap_stats(arrivals)
    cols = list(zip(*samples)) if samples else [[]] * 6
    mean = [statistics.fmean(c) if c else None for c in cols]
    std = [statistics.pstdev(c) if len(c) > 1 else None for c in cols]
    g = [math.sqrt(a * a + b * b + c * c) for a, b, c, *_ in samples]
    return dict(n=len(samples), rate_hz=st['rate_hz'], p99_ms=st['p99_ms'], max_ms=st['max_ms'],
                mean=mean, std=std, g_mean=statistics.fmean(g) if g else None)


def imu_compare(py, cpp):
    """E1 rule: each gyro / accel mean of cpp within 3 std (python run) of the python mean (std floor: one LSB, so a
    quantised still axis with std 0 is not impossible), |g| as well; rate >= 0.97 x python, p99 / max period not
    worse than python + 2 ms. -> (ok, lines)"""
    lsb = [1 / 8192.0 * 9.80665] * 3 + [math.radians(1 / 32.8)] * 3
    names = ['ax', 'ay', 'az', 'gx', 'gy', 'gz']
    ok, lines = True, []
    for i, n in enumerate(names):
        tol = 3 * max(py['std'][i] or 0.0, lsb[i])
        d = abs(cpp['mean'][i] - py['mean'][i])
        good = d <= tol
        ok &= good
        lines.append('  %-3s python %+.5f (std %.5f)  cpp %+.5f (std %.5f)  |diff| %.5f <= %.5f %s' % (
            n, py['mean'][i], py['std'][i] or 0, cpp['mean'][i], cpp['std'][i] or 0, d, tol, 'ok' if good else 'NO'))
    tol_g = 3 * max(py['std'][2] or 0.0, lsb[2])
    good = abs(cpp['g_mean'] - py['g_mean']) <= tol_g
    ok &= good
    lines.append('  |g| python %.4f cpp %.4f %s' % (py['g_mean'], cpp['g_mean'], 'ok' if good else 'NO'))
    for k, worse in (('rate_hz', cpp['rate_hz'] < 0.97 * py['rate_hz']), ('p99_ms', cpp['p99_ms'] > py['p99_ms'] + 2),
                     ('max_ms', cpp['max_ms'] > py['max_ms'] + 2)):
        ok &= not worse
        lines.append('  %-8s python %7.2f cpp %7.2f %s' % (k, py[k], cpp[k], 'NO (worse)' if worse else 'ok'))
    return ok, lines


def cmd_imu(a):
    def factory():
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu

        class Mon(Node):
            def __init__(self):
                super().__init__('stand_monitor_imu')
                self.lock, self.s, self.t = threading.Lock(), [], []
                self.create_subscription(Imu, '/imu/data_raw', self.on, qos_profile_sensor_data)

            def on(self, m):
                with self.lock:
                    self.t.append(time.monotonic())
                    self.s.append((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
                                   m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
        return Mon()
    with rt.RosSession(factory) as node:
        time.sleep(a.seconds)
        with node.lock:
            r = imu_stats(list(node.s), list(node.t))
    Path(a.json).write_text(json.dumps(r))
    say('E1 /imu/data_raw: n %d, %.1f Hz, period p99 %s ms max %s ms, |g| %s' % (
        r['n'], r['rate_hz'], r['p99_ms'], r['max_ms'], r['g_mean']))
    return 0 if r['n'] > 0 else 1


def cmd_imu_compare(a):
    py, cpp = (json.loads(Path(f).read_text()) for f in (a.py, a.cpp))
    if not py['n'] or not cpp['n']:
        say('FAIL: E1 no IMU samples (python %d, cpp %d)' % (py['n'], cpp['n']))
        return 1
    ok, lines = imu_compare(py, cpp)
    for line in lines:
        say(line)
    say('%s: E1 IMU cpp vs python (means within 3 std, rate / period not worse)' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


def cmd_guard(a):
    import physical_path_guard as g
    from physical_drive_mux import guard_travel_args
    g.load_cpp_guard()
    kw = guard_travel_args(True, a.speed, a.decel)

    def factory():
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan

        class Mon(Node):
            def __init__(self):
                super().__init__('stand_monitor_guard')
                self.lock, self.scan, self.seq = threading.Lock(), None, 0
                self.create_subscription(LaserScan, '/scan', self.on, qos_profile_sensor_data)

            def on(self, m):
                with self.lock:
                    self.scan, self.seq = m, self.seq + 1
        return Mon()
    res = {'python': ([], []), 'cpp': ([], [])}
    same = diff = 0
    with rt.RosSession(factory) as node:
        t_end, last = time.monotonic() + a.seconds, 0
        while time.monotonic() < t_end:
            with node.lock:
                scan, seq = node.scan, node.seq
            if scan is None or seq == last:
                time.sleep(0.005)
                continue
            last = seq
            out = {}
            for impl in ('python', 'cpp'):
                w0, c0 = time.perf_counter(), time.thread_time()
                out[impl] = g.swept_path_guard(scan, a.speed, 0.0, impl=impl, **kw)
                res[impl][1].append((time.thread_time() - c0) * 1e3)
                res[impl][0].append((time.perf_counter() - w0) * 1e3)
            same += out['python'] == out['cpp']
            diff += out['python'] != out['cpp']
    say('E3 guard on live /scan, %.1f m/s (travel %.2f m), %d scans, both impls on each scan:' % (
        a.speed, kw['lookahead_travel_m'], same + diff))
    q = {}
    for impl, (w, c) in res.items():
        if not w:
            say('FAIL: E3 no /scan')
            return 1
        w, c = sorted(w), sorted(c)
        q[impl] = (statistics.median(w), p99(w), statistics.median(c), p99(c))
        say('  %-6s wall median %.2f ms p99 %.2f ms | thread CPU median %.2f ms p99 %.2f ms' % ((impl,) + q[impl]))
    ok = diff == 0 and q['cpp'][0] < q['python'][0] and q['cpp'][2] < q['python'][2]
    say('%s: E3 cpp identical on every live scan (%d differ) and faster (median wall / CPU)' % (
        'PASS' if ok else 'FAIL', diff))
    return 0 if ok else 1


def ps4_session(link_source):
    cfg = vp.load_ps4()

    def factory():
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Joy
        from std_msgs.msg import String

        class Mon(Node):
            def __init__(self):
                super().__init__('stand_monitor_ps4')
                self.pad = rt.Ps4Pad(cfg)
                self.joy_t, self.lock = [], threading.Lock()
                self.create_subscription(Joy, cfg['topic'], self.on_ps4, qos_profile_sensor_data)
                if link_source == 'cpp':
                    self.create_subscription(String, rt.PS4_LINK_TOPIC, self.on_link, 10)

            def on_ps4(self, msg):
                now = time.monotonic()
                ns = int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec)
                lag = (self.get_clock().now().nanoseconds - ns) / 1e9 if ns > 0 else None
                self.pad.update(now, msg.buttons, msg.axes, lag, time.time())
                with self.lock:
                    self.joy_t.append(now)

            def on_link(self, msg):
                if isinstance(self.pad.link, rt.RosLinkWatch):
                    self.pad.link.on_msg(msg.data, time.monotonic(), time.time())
        return Mon()
    return cfg, factory


def cmd_ps4(a):
    cfg, factory = ps4_session(a.link_source)
    with rt.RosSession(factory) as node:
        link = rt.ps4_link_setup(node.pad, cfg, False, source=a.link_source)
        say('PS4 link: %s' % link['link'])
        time.sleep(0.5)
        if a.check:
            info = rt.ps4_controller_check(node.pad, cfg, time.monotonic, time.sleep, say)
            say('PASS: E4 supervisor controller check (ps4_controller_check): %s' % json.dumps(info, default=str)[:300])
        say('E4: %s for %.0f s%s' % ('MOVE BOTH STICKS continuously' if a.moving else 'HANDS OFF the sticks',
                                     a.seconds, '; press R1, options and circle once each' if a.buttons else ''))
        with node.pad.lock:
            nlog = len(node.pad.log)
        with node.lock:
            node.joy_t.clear()
        c0, w0 = cpu_s(), time.monotonic()
        problems = {}
        while time.monotonic() - w0 < a.seconds:
            p = node.pad.problem(time.monotonic())
            if p:
                problems[p.split('(')[0]] = problems.get(p.split('(')[0], 0) + 1
            time.sleep(1.0 / sup.HOLD_HZ)
        c1, w1 = cpu_s(), time.monotonic()
        with node.lock:
            s = gap_stats(list(node.joy_t))
        with node.pad.lock:
            ev = node.pad.log[nlog:]
        say('E4 ' + fmt_stats('/ps4/joy (%s)' % ('sticks moving' if a.moving else 'hands off'), s))
        say('E4 monitor CPU (same Joy callback path as the supervisor): %.1f %% of one core' %
            (100.0 * (c1 - c0) / (w1 - w0)))
        say('E4 button events: %s' % (', '.join('%s @%.2f s' % (e[2], e[1] - w0) for e in ev) or 'none'))
        say('E4 controller problems at 50 Hz ticks: %s' % (problems or 'none'))
        st = node.pad.link.stats() if node.pad.link is not None else {}
        say('E5 link stats: %s' % json.dumps(st, default=str)[:400])
        if a.json:
            Path(a.json).write_text(json.dumps(dict(joy=s, cpu_pct=100.0 * (c1 - c0) / (w1 - w0), events=ev,
                                                    problems=problems, link=st), default=str))
        ok = not problems and (not a.max_hz or s['rate_hz'] <= a.max_hz)
        say('%s: E4 /ps4/joy %.1f Hz%s, no controller problem during the window' % (
            'PASS' if ok else 'FAIL', s['rate_hz'], ' <= %.0f Hz' % a.max_hz if a.max_hz else ''))
        return 0 if ok else 1


def cmd_lost(a):
    cfg, factory = ps4_session(a.link_source)
    with rt.RosSession(factory) as node:
        link = rt.ps4_link_setup(node.pad, cfg, False, source=a.link_source)
        say('PS4 link: %s' % link['link'])
        t_end = time.monotonic() + 10.0
        while node.pad.problem(time.monotonic()) and time.monotonic() < t_end:
            time.sleep(0.02)
        p = node.pad.problem(time.monotonic())
        if p:
            say('FAIL: E5 controller not OK before the test: %s' % p)
            return 1
        lk = node.pad.link
        if lk is not None:
            c0, w0 = lk.count, time.monotonic()
            time.sleep(3.0)
            say('E5 hidraw reports: %.0f /s over 3 s (expect ~600 on Bluetooth), link %s' % (
                (lk.count - c0) / (time.monotonic() - w0), type(lk).__name__))
        if a.link_source == 'cpp':
            m0, w0 = lk.msgs, time.monotonic()
            time.sleep(3.0)
            hz = (lk.msgs - m0) / (time.monotonic() - w0)
            verdict = 'PASS' if hz >= 90.0 else 'FAIL'
            say('%s: E5 %s %.1f Hz (ps4_link_node publish_hz 100)' % (verdict, rt.PS4_LINK_TOPIC, hz))
        say('E5: controller OK. Now turn the controller OFF (hold the PS button ~10 s) ... (waiting up to 60 s)')
        t_end, lost = time.monotonic() + 60.0, None
        while time.monotonic() < t_end:
            now = time.monotonic()
            p = node.pad.problem(now)
            if p:
                lost = (now, p, node.pad.link.at if node.pad.link is not None else None)
                break
            time.sleep(1.0 / sup.HOLD_HZ)
        if lost is None:
            say('FAIL: E5 no CONTROLLER_LOST within 60 s')
            return 1
        ttl = float(cfg['hidraw_ttl_s'])
        dt = lost[0] - lost[2] if lost[2] is not None else None
        ok = dt is not None and dt <= ttl + 1.0 / sup.HOLD_HZ + 0.005
        say('%s: E5 CONTROLLER_LOST %r %.3f s after the last hidraw report (limit ttl %.2f s + one 50 Hz tick)' % (
            'PASS' if ok else 'FAIL', lost[1], dt if dt is not None else float('nan'), ttl))
        say('E5: now turn the controller ON again (PS button) ... (waiting up to 60 s)')
        t_end, back = time.monotonic() + 60.0, None
        while time.monotonic() < t_end:
            if not node.pad.problem(time.monotonic()):
                back = time.monotonic() - lost[0]
                break
            time.sleep(0.02)
        if back is None:
            say('E5 link NOT back within 60 s: %s%s' % (node.pad.problem(time.monotonic()),
                                                        ' (python LinkWatch latches a closed device: expected; '
                                                        'the supervisor is restarted anyway)'
                                                        if a.link_source == 'python' else ''))
            return 0 if (ok and a.link_source == 'python') else 1
        say('PASS: E5 link back %.1f s after the loss (controller on)' % back)
        return 0 if ok else 1


def self_test():
    # ekf_report on a synthetic 30 Hz /ekf/odom with a 0.55 s hole after the kill
    ekf = [i / 30.0 for i in range(0, 300)]
    ekf = [t for t in ekf if not (5.0 < t < 5.55)]
    times = {sup.EKF_TOPIC: ekf, '/ekf_shadow/in/vesc': [i / 50.0 for i in range(500)]}
    d = dict(offset_wall_minus_mono=1000.0, t0=0.0, times=times)
    r = ekf_report(d, 1005.0)
    assert r['gaps']['/ekf_shadow/in/vesc'][0] < 0.021, r['gaps']
    assert abs(r['max_gap_s'] - 0.5667) < 0.01 and 0.0 <= r['max_gap_at_s'] < 0.05, r
    assert r['watchdog_trip'] is not None and r['watchdog_trip'][1].startswith('no /ekf/odom for'), r
    assert r['rate_back_s'] is not None and 1.0 < r['rate_back_s'] < 1.7, r
    assert abs(r['before'][sup.EKF_TOPIC]['rate_hz'] - 30.0) < 0.1
    r = ekf_report(dict(d, times={sup.EKF_TOPIC: [i / 30.0 for i in range(300)]}), 1005.0)
    assert r['watchdog_trip'] is None and r['rate_back_s'] == 0.0, r
    s = gap_stats([0.0, 0.01, 0.02, 0.05])
    assert s['n'] == 4 and abs(s['max_ms'] - 30.0) < 1e-9 and abs(s['median_ms'] - 10.0) < 1e-9
    for bad in ('/drive', '/commands/motor/speed', '/exploration/drive'):
        try:
            check_topics([bad])
        except SystemExit:
            continue
        raise AssertionError(bad)
    check_topics(EKF_TOPICS + ['/ps4/joy', rt.PS4_LINK_TOPIC])
    # E1 rule: identical runs pass; a 4-std offset in gz fails; a slower rate fails
    smp = [(0.1, 0.2, 9.8 + 0.01 * (i % 3), 0.001 * (i % 5), 0.0, 0.0) for i in range(200)]
    st = imu_stats(smp, [i * 0.01 for i in range(200)])
    assert imu_compare(st, st)[0] and abs(st['rate_hz'] - 100.0) < 1e-6
    lsb_gz = 4 * math.radians(1 / 32.8)
    off = imu_stats([s_[:5] + (s_[5] + lsb_gz,) for s_ in smp], [i * 0.01 for i in range(200)])
    assert not imu_compare(st, off)[0]
    slow = imu_stats(smp, [i * 0.012 for i in range(200)])
    assert not imu_compare(st, slow)[0]
    src = Path(__file__).read_text()
    assert 'create_publisher' not in src.replace("'create_publisher' not in", ''), 'stand_monitor must not publish'
    print('PASS: stand_monitor: E1 IMU rule (same run passes; 4 LSB gz offset / 83 Hz fail),')
    print('      ekf_report (0.57 s hole -> watchdog trip "no /ekf/odom", rate back in 1.0-1.7 s; '
          'no hole -> no trip), gap stats, /drive and /commands/* refused, no publisher in the file.')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--self-test', action='store_true')
    sp = ap.add_subparsers(dest='cmd')
    p = sp.add_parser('rates')
    p.add_argument('--seconds', type=float, default=10.0)
    p.add_argument('--topics', nargs='*')
    p.add_argument('--min-hz', type=float)
    p = sp.add_parser('ekf')
    p.add_argument('--seconds', type=float, default=12.0)
    p.add_argument('--out', required=True)
    p = sp.add_parser('ekf-report')
    p.add_argument('file')
    p.add_argument('--kill-wall', type=float, required=True)
    p = sp.add_parser('imu')
    p.add_argument('--seconds', type=float, default=20.0)
    p.add_argument('--json', required=True)
    p = sp.add_parser('imu-compare')
    p.add_argument('py')
    p.add_argument('cpp')
    p = sp.add_parser('guard')
    p.add_argument('--seconds', type=float, default=30.0)
    p.add_argument('--speed', type=float, default=2.0)
    p.add_argument('--decel', type=float, default=2.2)
    for name in ('ps4', 'lost'):
        p = sp.add_parser(name)
        p.add_argument('--link-source', choices=rt.PS4_LINK_SOURCES, default='python')
        if name == 'ps4':
            p.add_argument('--check', action='store_true')
            p.add_argument('--seconds', type=float, default=10.0)
            p.add_argument('--moving', action='store_true')
            p.add_argument('--buttons', action='store_true')
            p.add_argument('--max-hz', type=float)
            p.add_argument('--json')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    fn = {'rates': cmd_rates, 'ekf': cmd_ekf, 'ekf-report': cmd_ekf_report, 'ps4': cmd_ps4, 'lost': cmd_lost,
          'imu': cmd_imu, 'imu-compare': cmd_imu_compare, 'guard': cmd_guard}.get(a.cmd)
    if fn is None:
        ap.print_help()
        return 2
    return fn(a)


if __name__ == '__main__':
    sys.exit(main())
