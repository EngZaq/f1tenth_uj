#!/usr/bin/env python3
"""compare_bags.py (14 Dec, item D4 / D5): physical_path_guard.swept_path_guard impl python vs cpp on every /scan of
recorded runs (decompressed bag_0.db3), each scan with the latest /exploration/drive (speed, steer) before it:
  - at the recorded speed (guard_travel_args(True, v, decel of the run): 2.2 for the 2.0 m/s runs, else 1.0)
  - at 2.5 / 3.0 / 3.5 / 4.0 m/s with guard_travel_args(True, v, 2.2) and the recorded steer
Mismatch = the whole result dict differs, or any per-ray farthest / hit of the matrix core differs (exact).
--bench: wall (perf_counter) and thread CPU (thread_time) per call, python vs cpp, at 1.5 / 2.0 / 3.0 / 4.0 m/s on
N scans each.
    compare_bags.py RUN.db3[:decel] ... [--bench N] [--json out.json]"""
import argparse
import json
import sqlite3
import statistics
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[3] / 'f1tenth_bringup' / 'scripts'))
sys.path.insert(0, str(HERE.parent))
import physical_path_guard as g  # noqa: E402
from physical_drive_mux import guard_travel_args  # noqa: E402
from gen_vectors import numpy_sweep  # noqa: E402

SPEEDS = (2.5, 3.0, 3.5, 4.0)


def read(db):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from ackermann_msgs.msg import AckermannDriveStamped
    con = sqlite3.connect(db)
    topics = {n: i for i, n in con.execute('SELECT id, name FROM topics')}
    rows = con.execute('SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN (?, ?) ORDER BY timestamp, id',
                       (topics['/scan'], topics.get('/exploration/drive', -1))).fetchall()
    out, cmd = [], None
    for tid, ts, data in rows:
        if tid == topics['/scan']:
            out.append((ts, deserialize_message(data, LaserScan), cmd))
        else:
            m = deserialize_message(data, AckermannDriveStamped)
            cmd = (float(m.drive.speed), float(m.drive.steering_angle))
    return out


def core_mismatch(scan, v, steer, kw):
    """per-ray farthest / hit of the matrix: numpy lines vs the C++ core (only when the guard gets that far)"""
    amin, da = float(scan.angle_min), float(scan.angle_increment)
    rr = np.asarray(scan.ranges, dtype=np.float64)
    aa = amin + np.arange(rr.size) * da
    sec = np.abs(aa) <= np.pi / 2
    angles, ranges = aa[sec], rr[sec]
    if angles.size < 40 or abs(steer) > .5:
        return 0, 0
    travel = kw.get('lookahead_travel_m', g.LOOKAHEAD_TRAVEL_M)
    ue = kw.get('unknown_end_m', g.UNKNOWN_END_M)
    ref = numpy_sweep(steer, travel, angles, ranges, g.EXTRA_MARGIN_M, ue)
    cx, cy, co, si = g._trajectory(steer, travel)
    ox = co * (g.LIDAR_X_M - cx) + si * (g.LIDAR_Y_M - cy)
    oy = -si * (g.LIDAR_X_M - cx) + co * (g.LIDAR_Y_M - cy)
    b = ref['box']
    far, hit = g._sweep_cpp(ox, oy, co, si, angles, ranges, b[0], b[1], b[2], b[3], ue)
    bad = int(np.count_nonzero((far != ref['farthest']) | (hit != ref['hit'].astype(bool))))
    return bad, angles.size


def compare(path, decel):
    scans = read(path)
    res = dict(run=Path(path).stem, scans=len(scans), decel=decel, rows={})
    for label in ['recorded'] + ['%.1f' % v for v in SPEEDS]:
        res['rows'][label] = dict(calls=0, dict_mismatch=0, ray_mismatch=0, rays=0, reasons={})
    for _, scan, cmd in scans:
        if cmd is None:
            continue
        v_rec, steer = max(0.0, cmd[0]), cmd[1]
        for label, v, dec in [('recorded', v_rec, decel)] + [('%.1f' % s, s, 2.2) for s in SPEEDS]:
            kw = guard_travel_args(True, v, dec)
            a = g.swept_path_guard(scan, v, steer, **kw)
            b = g.swept_path_guard(scan, v, steer, impl='cpp', **kw)
            row = res['rows'][label]
            row['calls'] += 1
            row['dict_mismatch'] += int(a != b)
            row['reasons'][a['reason']] = row['reasons'].get(a['reason'], 0) + 1
            bad, n = core_mismatch(scan, v, steer, kw)
            row['ray_mismatch'] += bad
            row['rays'] += n
    return res, scans


def bench(scans, n):
    usable = [(s, c) for _, s, c in scans if c is not None][:n]
    out = {}
    for v in (1.5, 2.0, 3.0, 4.0):
        kw = guard_travel_args(True, v, 2.2)
        for impl in ('python', 'cpp'):
            w, c = [], []
            for s, cmd in usable:
                t0, c0 = time.perf_counter(), time.thread_time()
                g.swept_path_guard(s, v, cmd[1], impl=impl, **kw)
                c.append((time.thread_time() - c0) * 1e3)
                w.append((time.perf_counter() - t0) * 1e3)
            w.sort()
            c.sort()
            out['%.1f %s' % (v, impl)] = dict(n=len(w), travel_m=round(kw['lookahead_travel_m'], 3),
                                              wall_median=statistics.median(w), wall_p99=w[int(.99 * (len(w) - 1))],
                                              cpu_median=statistics.median(c), cpu_p99=c[int(.99 * (len(c) - 1))])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+', help='bag_0.db3[:decel]')
    ap.add_argument('--bench', type=int, default=0)
    ap.add_argument('--json')
    a = ap.parse_args()
    g.load_cpp_guard()
    allres, total, first = [], 0, None
    for spec in a.runs:
        path, _, dec = spec.partition(':')
        res, scans = compare(path, float(dec or 1.0))
        first = first or scans
        allres.append(res)
        for label, row in res['rows'].items():
            total += row['dict_mismatch'] + row['ray_mismatch']
            print('%-58s %-8s calls %5d  dict mismatches %d  ray mismatches %d / %8d  reasons %s' % (
                res['run'], label, row['calls'], row['dict_mismatch'], row['ray_mismatch'], row['rays'],
                json.dumps(row['reasons'], sort_keys=True)), flush=True)
    out = dict(compare=allres, total_mismatches=total)
    if a.bench:
        out['bench'] = bench(first, a.bench)
        for k, r in out['bench'].items():
            print('bench %-11s n %d travel %.2f m  wall median %.2f ms p99 %.2f ms | cpu median %.2f ms p99 %.2f ms'
                  % (k, r['n'], r['travel_m'], r['wall_median'], r['wall_p99'], r['cpu_median'], r['cpu_p99']))
    print('%s: %d mismatches in total' % ('PASS' if total == 0 else 'FAIL', total))
    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1))
    return 0 if total == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
