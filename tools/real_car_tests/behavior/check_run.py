#!/usr/bin/env python3
"""check_run.py (22 Dec): pass / fail numbers of one behaviour-driver run, read from its bag on the Jetson.

    python3 tools/real_car_tests/behavior/check_run.py <run folder or .db3> [--gate s1|lap|box] [--v <race speed>]

Reads the behaviour status topic (/behavior_driver/status, or /behavior_shadow/status for S1) and prints:
  states while moving, pose age p95, tick gap max, top speed, NO_POSE / DEAD_END / FALLBACK counts, and for box runs
  the distance at which the box was first seen, the speed at 1 m from it, the closest passing gap and the order of
  states (FOLLOW -> AVOID -> RETURN -> FOLLOW). Ends with PASS or FAIL per line of the gate.
25 Dec: s1 and lap are gates for a track WITHOUT a box, so they now fail on any STOP / BLOCKED while the mux is in
AUTO_ACTIVE (also when the car stopped and never moved again) and lap also needs FOLLOW >= 99 %. Before, lap said PASS for
20261223_174729 (117 of 178 active ticks in STOP). Boxes that did not change the drive are printed, not failed.
Reads .db3 and .db3.zstd (unpacked to a temporary folder, the run folder is not changed; needs the zstd program or the zstandard module).
Standard library + numpy only; no ROS needed.
"""
import argparse
import glob
import json
import os
import sqlite3
import shutil
import struct
import subprocess
import sys
import tempfile
from collections import Counter

import numpy as np


def rows(path):
    if path.endswith(('.db3', '.db3.zstd')):
        files = [path]
    else:
        files = sorted(glob.glob(os.path.join(path, '**', '*.db3'), recursive=True))
        files += [f for f in sorted(glob.glob(os.path.join(path, '**', '*.db3.zstd'), recursive=True))
                  if f[:-len('.zstd')] not in files]
    if not files:
        sys.exit('no .db3 or .db3.zstd under %s' % path)
    tmp = tempfile.mkdtemp(prefix='check_run_') if any(f.endswith('.zstd') for f in files) else None
    try:
        return read_rows(path, [unpack(f, tmp, i) if f.endswith('.zstd') else f for i, f in enumerate(files)])
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)


def unpack(f, tmp, i):
    out = os.path.join(tmp, '%d.db3' % i)
    if shutil.which('zstd'):
        p = subprocess.run(['zstd', '-dqf', f, '-o', out], capture_output=True, text=True)
        if p.returncode:
            sys.exit('%s: cannot unpack: %s' % (f, p.stderr.strip()))
        return out
    try:
        import zstandard
    except ImportError:
        sys.exit('%s: needs the zstd program (sudo apt install zstd) or the Python module zstandard' % f)
    with open(f, 'rb') as a, open(out, 'wb') as b:
        r = zstandard.ZstdDecompressor().stream_reader(a, read_across_frames=True)      # rosbag2 writes several frames
        shutil.copyfileobj(r, b, 1 << 20)
    return out


def read_rows(path, files):
    out, topic = [], None
    for f in files:
        db = sqlite3.connect(f)
        names = [n for (n,) in db.execute('select name from topics')]
        cand = [n for n in names if n in ('/behavior_driver/status', '/behavior_shadow/status')]
        if not cand:
            continue
        topic = cand[0]
        tid = db.execute('select id from topics where name=?', (topic,)).fetchone()[0]
        for t, b in db.execute('select timestamp, data from messages where topic_id=? order by timestamp', (tid,)):
            n = struct.unpack('<I', b[4:8])[0]
            try:
                d = json.loads(b[8:8 + n - 1].decode())
            except ValueError:
                continue
            d['_t'] = t * 1e-9
            out.append(d)
    if not out:
        sys.exit('no behaviour status topic in %s' % path)
    return topic, files, out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('--gate', choices=('s1', 'lap', 'box'), default='lap')
    ap.add_argument('--v', type=float, default=None, help='race speed of the run (lap/box: top speed shown against it)')
    ap.add_argument('--want', choices=('around', 'stop'), default=None,
                    help='box gate: the car must go around the box / must stop before it (default: either)')
    a = ap.parse_args()
    topic, files, S = rows(a.run)
    mv = [d for d in S if (d.get('v_meas') or 0) > 0.3]
    print('bag %s (%d file(s)), topic %s, %d status rows, %d while moving' % (a.run, len(files), topic, len(S), len(mv)))
    if not mv:
        print('FAIL: the car never moved above 0.3 m/s')
        return 1
    c = Counter(d.get('state') for d in mv)
    print('states while moving: %s' % ', '.join('%s %.1f %%' % (k, 100.0 * v / len(mv)) for k, v in c.most_common()))
    age = np.array([d['pose_age_s'] for d in mv if d.get('pose_age_s') is not None])
    gap = np.array([d['tick_gap_s'] for d in S if d.get('tick_gap_s') is not None])
    vmax = max(d.get('v_meas') or 0 for d in S)
    no_pose = sum(1 for d in mv if 'NO_POSE' in str(d.get('reason')) or 'POSE_STALE' in str(d.get('reason')))
    dead = sum(1 for d in mv if 'DEAD_END' in str(d.get('reason')) or d.get('state') == 'DEAD_END')
    fb = c.get('FALLBACK', 0)
    print('pose age p95 %s s, max %s s' % (('%.3f' % np.percentile(age, 95)) if age.size else '-',
                                           ('%.3f' % age.max()) if age.size else '-'))
    print('tick gap max %s s' % (('%.3f' % gap.max()) if gap.size else '-'))
    print('top speed %.2f m/s; NO_POSE/POSE_STALE while moving %d, DEAD_END %d, FALLBACK %d' % (vmax, no_pose, dead, fb))
    act = [d for d in S if d.get('mux_mode') == 'AUTO_ACTIVE']
    halt = sum(1 for d in act if d.get('state') in ('STOP', 'BLOCKED'))
    boxed = sum(1 for d in act if (d.get('n_boxes') or 0) > 0)
    print('AUTO_ACTIVE: %d ticks, STOP / BLOCKED in %d, a box in memory in %d (%.1f %%)' % (
        len(act), halt, boxed, 100.0 * boxed / max(1, len(act))))
    if a.gate != 'box' and boxed:
        print('note: boxes on a track without a box. Harmless only if no line below fails; keep the run for Ahmad')
    checks = []
    if a.gate != 'box':
        need = 95.0 if a.gate == 's1' else 99.0      # lap: R2 and R2F2 (23 Dec) slowed down for nothing at FOLLOW 97 %
        checks += [('FOLLOW >= %.0f %%' % need, 100.0 * c.get('FOLLOW', 0) / len(mv) >= need),
                   ('no STOP / BLOCKED while AUTO_ACTIVE', bool(act) and halt == 0)]
    if a.gate != 's1':
        checks += [('no FALLBACK while moving', fb == 0)]
    checks += [('pose age p95 <= 0.10 s', age.size > 0 and np.percentile(age, 95) <= 0.10),
               ('tick gap max < 0.20 s', gap.size > 0 and gap.max() < 0.20),
               ('no NO_POSE / POSE_STALE while moving', no_pose == 0), ('no DEAD_END', dead == 0)]
    if a.v and a.gate != 's1':      # information only: short straights cap the profile below the race speed
        print('top speed %.2f m/s = %.0f %% of the race speed %.1f m/s (compare with the team PP lap at %.1f)' % (
            vmax, 100.0 * vmax / a.v, a.v, a.v))
    if a.gate == 'box':
        seen = [d for d in S if d.get('box_gap_m') is not None]
        order = []
        for d in S:
            st = d.get('state')
            if st and (not order or order[-1] != st):
                order.append(st)
        print('state order: %s' % ' -> '.join(order[:12]))
        went_around = any(order[i:i + 3] == ['AVOID', 'RETURN', 'FOLLOW'] for i in range(len(order)))   # 23 Dec: anywhere
        i_box = next((i for i, d in enumerate(S) if (d.get('n_boxes') or 0) > 0 and (d.get('v_meas') or 0) > 0.1), None)
        # stopped = standing with a STOP state after the car had been driving with a box in view (23 Dec: a STOP
        # anywhere in the bag, e.g. before arming, counted before)
        stopped = i_box is not None and any(d.get('state') == 'STOP' and abs(d.get('v_meas') or 0) < 0.05
                                            for d in S[i_box:])
        if seen:
            first = seen[0]
            near = [d for d in seen if d['box_gap_m'] <= 1.0]
            v_near = min((d.get('v_meas') or 0) for d in near) if near else None
            v_at_1 = near[0].get('v_meas') if near else None
            print('box first seen at %.2f m (speed then %.2f m/s); speed at 1 m from it %s m/s; lowest cap %.2f m/s' % (
                first['box_gap_m'], first.get('v_meas') or 0, '%.2f' % v_at_1 if v_at_1 is not None else '-',
                min(d.get('box_cap_mps') or 9 for d in seen)))
            print('went around: %s; stopped before the box: %s' % (went_around, stopped))
            checks += [('box seen', True), ('slowed to <= 1.0 m/s within 1 m of the box',
                                             v_at_1 <= 1.0 + 1e-6 if v_at_1 is not None else stopped)]
        else:
            # 23 Dec: without --profile there is no box_gap_m; n_boxes says whether the planner had a box
            print('no box_gap_m in the status (run without --profile); went around: %s; stopped before the box: %s' % (
                went_around, stopped))
            checks.append(('box seen (n_boxes while moving)', i_box is not None))
        checks.append({'around': ('went around and back to FOLLOW', went_around), 'stop': ('stopped before the box', stopped),
                       None: ('went around and back to FOLLOW, or stopped', went_around or stopped)}[a.want])
    print()
    for name, ok in checks:
        print('%s  %s' % ('PASS' if ok else 'FAIL', name))
    allok = all(ok for _, ok in checks)
    print('\n%s: %s gate' % ('PASS' if allok else 'FAIL', a.gate))
    return 0 if allok else 1


if __name__ == '__main__':
    sys.exit(main())
