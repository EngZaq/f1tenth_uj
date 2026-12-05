#!/usr/bin/env python3
"""AMCL shadow vs the live poses, offline (Moatasem, 5 Dec; session step 7). Reads the bag that
amcl_shadow.launch.py record:=<dir> writes (/amcl_shadow/pose, /tf, /tf_static, /odom_rf2o); no ROS graph.

References, both from the recorded /tf:
  slam = live slam_toolbox map -> odom -> base_link (this launch's map frame)
  odom = odom -> base_link (the C1 EKF with odom_source:=ekf, else RF2O): drifts, no map
AMCL is in the SAVED map's frame (amcl_map). The frames differ by where each SLAM started, so each reference is
aligned to AMCL with one rigid 2D transform (least squares over the moving part); the fitted offset is reported
(it should be about the tape-mark placement error when both laps start on the same mark, same heading).
Reported: residual position RMS / p95 / max and yaw RMS after the fit; AMCL jumps (one update moving > 0.30 m or
turning > 15 deg); AMCL xy std (covariance) median / max; convergence = the first time after motion start from which
the residual to slam stays < 0.15 m for 2 s.
Proposed judgement (Moatasem decides): residual to slam RMS <= 0.10 m, max <= 0.25 m, yaw RMS <= 3 deg, no jump,
converged within 5 s of motion start.

6 Dec: --same-mark / --expect-offset X Y YAW_DEG (default: off = unchanged). The rigid fit can hide a wrong AMCL
frame (5 Dec 143551: seed 0.59 m / 175 deg off, residual looked small). When the live stack was started with the car on
the tape mark that is the saved map's origin (6 Dec: final/clean/map_clean.yaml), the slam -> AMCL offset must be ~0:
--same-mark expects (0, 0, 0); --expect-offset gives another expected offset. Beyond OFFSET_TOL_M / OFFSET_TOL_DEG:
FRAME MISMATCH and the judgement FAILs.
  python3 amcl_compare.py <amcl record dir> [--out DIR] [--same-mark | --expect-offset X Y YAW_DEG]
  python3 amcl_compare.py --self-test
"""
import argparse
import bisect
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

JUMP_M, JUMP_DEG = 0.30, 15.0
CONVERGED_M, CONVERGED_HOLD_S = 0.15, 2.0
JUDGE = dict(rms_m=0.10, max_m=0.25, yaw_rms_deg=3.0, converge_s=5.0)
OFFSET_TOL_M, OFFSET_TOL_DEG = 0.15, 5.0     # 6 Dec --same-mark / --expect-offset: tape-mark placement tolerance


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    """2D poses (x, y, yaw): a then b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


class Series:
    """Time-sorted 2D transforms; value at t = the latest at or before t (None before the first)."""

    def __init__(self):
        self.t, self.v = [], []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def finish(self):
        order = sorted(range(len(self.t)), key=lambda i: self.t[i])
        self.t, self.v = [self.t[i] for i in order], [self.v[i] for i in order]

    def at(self, t, max_age=0.5):
        i = bisect.bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 and t - self.t[i] <= max_age else None


def tracks_from(data):
    """read_bag dict -> (amcl [(t, x, y, yaw, xy_std)], slam / odom [(t, x, y, yaw)] at the AMCL times)."""
    m2o, o2b = Series(), Series()
    for _, msg in data.get('/tf') or []:
        for tr in msg.transforms:
            p = (tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation))
            t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            pair = (tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/'))
            if pair == ('map', 'odom'):
                m2o.add(t, p)
            elif pair == ('odom', 'base_link'):
                o2b.add(t, p)
    m2o.finish()
    o2b.finish()
    amcl, slam, odom = [], [], []
    for _, m in data.get('/amcl_shadow/pose') or []:
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        c = m.pose.covariance
        p = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        ob = o2b.at(t, 0.2)
        mo = m2o.at(t, 10.0)                     # slam_toolbox publishes map -> odom slowly; it holds between updates
        if ob is None:
            continue
        amcl.append((t,) + p + (math.sqrt(max(0.0, 0.5 * (c[0] + c[7]))),))
        odom.append((t,) + ob)
        slam.append((t,) + compose(mo, ob) if mo is not None else None)
    return amcl, slam, odom


def fit_rigid(src, dst):
    """Least-squares 2D rotation + translation taking src points (N, 2) onto dst (N, 2) -> (yaw, tx, ty)."""
    ms, md = src.mean(axis=0), dst.mean(axis=0)
    a, b = src - ms, dst - md
    yaw = math.atan2(float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])), float(np.sum(a[:, 0] * b[:, 0] +
                                                                                       a[:, 1] * b[:, 1])))
    c, s = math.cos(yaw), math.sin(yaw)
    t = md - np.array([c * ms[0] - s * ms[1], s * ms[0] + c * ms[1]])
    return yaw, float(t[0]), float(t[1])


def compare(amcl, ref, motion_start=None):
    """amcl / ref: matched lists (ref entries may be None). -> dict of residual statistics after the rigid fit."""
    pairs = [(a, r) for a, r in zip(amcl, ref) if r is not None]
    if len(pairs) < 5:
        return None
    A = np.array([[a[1], a[2]] for a, _ in pairs])
    R = np.array([[r[1], r[2]] for _, r in pairs])
    yaw, tx, ty = fit_rigid(R, A)
    c, s = math.cos(yaw), math.sin(yaw)
    Rt = np.column_stack([c * R[:, 0] - s * R[:, 1] + tx, s * R[:, 0] + c * R[:, 1] + ty])
    err = np.hypot(*(A - Rt).T)
    dyaw = np.degrees([wrap(a[3] - (r[3] + yaw)) for a, r in pairs])
    ts = [a[0] for a, _ in pairs]
    conv = None
    t0 = motion_start if motion_start is not None else ts[0]
    for i, t in enumerate(ts):
        if t < t0:
            continue
        hold = [e for tt, e in zip(ts[i:], err[i:]) if tt <= t + CONVERGED_HOLD_S]
        if ts[-1] >= t + CONVERGED_HOLD_S and max(hold) < CONVERGED_M:
            conv = t - t0
            break
    after = err if conv is None else err[[t >= t0 + conv for t in ts]]
    return dict(n=len(pairs), offset=dict(x=round(tx, 3), y=round(ty, 3), yaw_deg=round(math.degrees(yaw), 2)),
                rms_m=round(float(np.sqrt(np.mean(after ** 2))), 3), p95_m=round(float(np.percentile(after, 95)), 3),
                max_m=round(float(np.max(after)), 3), yaw_rms_deg=round(float(np.sqrt(np.mean(dyaw ** 2))), 2),
                converged_s=None if conv is None else round(conv, 2))


def jumps(amcl):
    out = []
    for a, b in zip(amcl, amcl[1:]):
        d, dy = math.hypot(b[1] - a[1], b[2] - a[2]), abs(math.degrees(wrap(b[3] - a[3])))
        if d > JUMP_M or dy > JUMP_DEG:
            out.append(dict(t=round(b[0] - amcl[0][0], 2), step_m=round(d, 3), turn_deg=round(dy, 1)))
    return out


def motion_start(odom, still_m=0.05):
    if not odom:
        return None
    x0, y0 = odom[0][1], odom[0][2]
    for o in odom:
        if math.hypot(o[1] - x0, o[2] - y0) > still_m:
            return o[0]
    return None


def offset_problem(fit, expect):
    """fit = compare() result; expect = (x, y, yaw_deg) or None. -> text or None."""
    if expect is None or not fit:
        return None
    o = fit['offset']
    d = math.hypot(o['x'] - expect[0], o['y'] - expect[1])
    dy = abs(math.degrees(wrap(math.radians(o['yaw_deg'] - expect[2]))))
    if d > OFFSET_TOL_M or dy > OFFSET_TOL_DEG:
        return ('FRAME MISMATCH: slam -> AMCL offset (%.3f, %.3f, %.1f deg) is %.2f m / %.1f deg from the expected '
                '(%.3f, %.3f, %.1f deg): AMCL is in a wrong frame (seed?) even if the residual is small'
                % (o['x'], o['y'], o['yaw_deg'], d, dy, expect[0], expect[1], expect[2]))
    return None


def analyse(amcl, slam, odom, expect_offset=None):
    ms = motion_start(odom)
    res = dict(amcl_poses=len(amcl), motion_start_s=None if ms is None or not amcl else round(ms - amcl[0][0], 2),
               slam=compare(amcl, slam, ms), odom=compare(amcl, odom, ms), jumps=jumps(amcl),
               xy_std_median_m=round(float(np.median([a[4] for a in amcl])), 3) if amcl else None,
               xy_std_max_m=round(float(np.max([a[4] for a in amcl])), 3) if amcl else None)
    s = res['slam']
    res['judgement'] = 'NO DATA' if s is None else (
        'PASS (proposed rule)' if (s['rms_m'] <= JUDGE['rms_m'] and s['max_m'] <= JUDGE['max_m'] and
                                   s['yaw_rms_deg'] <= JUDGE['yaw_rms_deg'] and not res['jumps'] and
                                   s['converged_s'] is not None and s['converged_s'] <= JUDGE['converge_s'])
        else 'FAIL (proposed rule): see the numbers')
    if expect_offset is not None:
        res['expected_offset'] = dict(x=expect_offset[0], y=expect_offset[1], yaw_deg=expect_offset[2])
        res['frame_check'] = offset_problem(s, expect_offset) or 'OK (within %.2f m / %.0f deg)' % (
            OFFSET_TOL_M, OFFSET_TOL_DEG)
        if res['frame_check'].startswith('FRAME MISMATCH'):
            res['judgement'] = 'FAIL (proposed rule): ' + res['frame_check']
    return res


def self_test():
    rng = np.random.default_rng(5)
    # a 20 m lap at 0.5 m/s: oval; AMCL in the saved map = truth; live SLAM frame rotated 2 deg and shifted 0.1 m;
    # odom drifts 1 % in scale and 0.5 deg/min in yaw
    T = np.arange(0.0, 50.0, 0.2)
    truth = []
    for t in T:
        s = max(0.0, 0.5 * (t - 5.0))                         # still 5 s, then 0.5 m/s
        a = 2 * math.pi * s / 20.0
        truth.append((t, 3.18 * math.sin(a), 3.18 * (1 - math.cos(a)), wrap(a)))
    off = (0.1, -0.05, math.radians(2.0))
    slam = [(t,) + compose(off, (x, y, yw)) for t, x, y, yw in truth]
    odom = [(t, 1.01 * x, 1.01 * y, wrap(yw + math.radians(0.5 / 60.0) * t)) for t, x, y, yw in truth]
    amcl = [(t, x + rng.normal(0, 0.03), y + rng.normal(0, 0.03), wrap(yw + rng.normal(0, 0.01)), 0.05)
            for t, x, y, yw in truth]
    r = analyse(amcl, slam, odom)
    assert r['slam']['rms_m'] < 0.06 and r['jumps'] == [] and r['judgement'].startswith('PASS'), r
    assert abs(abs(r['slam']['offset']['yaw_deg']) - 2.0) < 0.3, r['slam']
    assert r['odom']['rms_m'] < 0.2 and abs(r['motion_start_s'] - 5.2) < 0.3, r
    # a 1.5 m jump for 3 s in the middle: jumps found, FAIL
    bad = [(a[0], a[1] + (1.5 if 25 <= a[0] < 28 else 0.0)) + a[2:] for a in amcl]
    rb = analyse(bad, slam, odom)
    assert len(rb['jumps']) == 2 and rb['judgement'].startswith('FAIL') and rb['slam']['max_m'] > 1.0, rb
    # lost at the start (2 m off for 8 s of motion): converged late -> FAIL; no slam -> NO DATA
    late = [(a[0], a[1] + (2.0 * max(0.0, 1 - (a[0] - 5.0) / 8.0) if a[0] < 13 else 0.0)) + a[2:] for a in amcl]
    rl = analyse(late, slam, odom)
    assert rl['slam']['converged_s'] is not None and rl['slam']['converged_s'] > 5.0, rl['slam']
    assert rl['judgement'].startswith('FAIL')
    assert analyse(amcl, [None] * len(amcl), odom)['judgement'] == 'NO DATA'
    # 6 Dec frame check: the self-test slam frame is offset (0.1, -0.05, 2 deg) from AMCL's
    assert 'frame_check' not in r
    fit_off = r['slam']['offset']
    ok = analyse(amcl, slam, odom, (fit_off['x'], fit_off['y'], fit_off['yaw_deg']))
    assert ok['frame_check'].startswith('OK') and ok['judgement'].startswith('PASS'), ok
    assert analyse(amcl, slam, odom, (0.0, 0.0, 0.0))['frame_check'].startswith('OK')      # 0.11 m / 2 deg
    mis = analyse(amcl, slam, odom, (0.6, 0.0, 175.0))
    assert mis['frame_check'].startswith('FRAME MISMATCH') and mis['judgement'].startswith('FAIL'), mis
    y, tx, ty = fit_rigid(np.array([[0, 0], [1, 0], [0, 1.0]]), np.array([[1, 1], [1, 2], [0, 1.0]]))
    assert abs(math.degrees(y) - 90) < 1e-6 and abs(tx - 1) < 1e-9 and abs(ty - 1) < 1e-9
    print('PASS: AMCL vs live SLAM / odom after a rigid fit (frame offset 2 deg / 0.1 m recovered), residual RMS / '
          'max / yaw, jumps (> %.2f m or > %.0f deg per update), convergence (< %.2f m for %.0f s), proposed '
          'judgement PASS on a clean lap, FAIL with a jump or late convergence, NO DATA without SLAM. No ROS.'
          % (JUMP_M, JUMP_DEG, CONVERGED_M, CONVERGED_HOLD_S))
    print('PASS: 6 Dec frame check (--same-mark / --expect-offset): offset within %.2f m / %.0f deg OK; 0.6 m / 175 deg '
          'off -> FRAME MISMATCH -> FAIL; not asked -> no check (unchanged).' % (OFFSET_TOL_M, OFFSET_TOL_DEG))


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('record')
    ap.add_argument('--out')
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--same-mark', action='store_true',
                   help='live stack started on the saved map origin mark: expect offset (0, 0, 0)')
    g.add_argument('--expect-offset', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'))
    a = ap.parse_args()
    expect = (0.0, 0.0, 0.0) if a.same_mark else (tuple(a.expect_offset) if a.expect_offset else None)
    import analyze as A
    rec = Path(a.record).expanduser()
    amcl, slam, odom = tracks_from(A.read_bag(rec))
    res = analyse(amcl, slam, odom, expect)
    txt = json.dumps(res, indent=1)
    print(txt)
    out = Path(a.out).expanduser() if a.out else rec.parent / (rec.name + '_compare')
    out.mkdir(parents=True, exist_ok=True)
    (out / 'amcl_compare.json').write_text(txt + '\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, (ax, bx) = plt.subplots(1, 2, figsize=(13, 5.5))
        ax.plot([p[1] for p in amcl], [p[2] for p in amcl], '-', lw=1.2, label='AMCL (saved map)')
        for name, ref in (('slam', slam), ('odom', odom)):
            fit = res[name]
            if not fit:
                continue
            yw, tx, ty = math.radians(fit['offset']['yaw_deg']), fit['offset']['x'], fit['offset']['y']
            pts = [(math.cos(yw) * r[1] - math.sin(yw) * r[2] + tx, math.sin(yw) * r[1] + math.cos(yw) * r[2] + ty)
                   for r in ref if r is not None]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], '--', lw=1.0, label='%s (fitted onto AMCL)' % name)
        ax.set_aspect('equal')
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
        ax.set_title(res['judgement'], fontsize=9)
        t0 = amcl[0][0] if amcl else 0.0
        bx.plot([p[0] - t0 for p in amcl], [p[4] for p in amcl], label='AMCL xy std (m)')
        for j in res['jumps']:
            bx.axvline(j['t'], color='r', lw=0.8)
        bx.set_xlabel('s')
        bx.legend(fontsize=8)
        bx.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(out / 'amcl_compare.png', dpi=110)
    except ImportError:
        pass
    print('-> %s/amcl_compare.json / .png' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
