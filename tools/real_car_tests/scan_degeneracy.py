#!/usr/bin/env python3
"""Corridor degeneracy detector for laser odometry (6 Dec, overnight Task 6). Pure functions + an offline report.

Scan matching (RF2O, slam_toolbox) constrains motion along the surface normals it sees. Each beam with a locally
straight neighbourhood adds n n^T to a 2x2 information matrix (base_link; translation part only):
    I = (1/N) sum n n^T     N = beams with a valid normal
The forward share fx = I_xx / trace(I) is how much of the scan constrains motion along base_link x. In a straight
corridor every normal is +-y: fx -> 0 and the forward speed from the scan is unobservable (RF2O vx then reads ~0
or noise while the car moves). A scan is DEGENERATE (forward) when fx < FX_DEGENERATE and the weakest direction of I
points within WEAK_AXIS_DEG of base_link x. Calibrated on hall_loop_20261123_172534 and 20261205_134341 (report doc).

Used by ekf_shadow_inputs.py (degeneracy_mode, default OFF: RF2O vx variance x DEWEIGHT while degenerate).
Observation only: reads bags, publishes nothing.
  scan_degeneracy.py <bag dir> [--track odom|<trajectory.csv t,x,y,yaw>] [--out DIR] [--label NAME]
  scan_degeneracy.py --self-test
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

FX_DEGENERATE = 0.06      # forward share of the normal information below which the scan is forward-degenerate
WEAK_AXIS_DEG = 30.0      # weakest eigen-direction within this of base_link x (else the weak axis is lateral)
HALF_WIN = 3              # neighbours each side for the local line fit (7 beams)
MAX_GAP_M = 0.08          # a neighbour farther than this from the beam's point (x window) is not on the same surface
LINE_RATIO = 0.05         # smallest / largest eigenvalue of the local scatter: below = straight enough for a normal
MAX_RANGE_M = 12.0        # beyond: ignored (RF2O uses the full scan; far returns are sparse and noisy)
MIN_NORMALS = 30          # fewer valid normals: no verdict (flag False, 'n' reported)


def scan_points(ranges, angle_min, angle_inc, range_min=0.05, range_max=MAX_RANGE_M, laser_yaw=0.0):
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_inc * np.arange(len(r)) + laser_yaw
    ok = np.isfinite(r) & (r > range_min) & (r < min(range_max, MAX_RANGE_M))
    r = np.where(ok, r, np.nan)
    return r * np.cos(a), r * np.sin(a)


def normals(x, y, half=HALF_WIN, max_gap=MAX_GAP_M, line_ratio=LINE_RATIO):
    """Per-beam unit normal (nx, ny) from a PCA line fit over 2*half+1 neighbours; NaN where not a line."""
    n = len(x)
    sx, sy, sxx, syy, sxy, cnt = (np.zeros(n) for _ in range(6))
    for k in range(-half, half + 1):
        xs, ys = np.roll(x, k), np.roll(y, k)
        if k > 0:
            xs[:k] = np.nan
        elif k < 0:
            xs[k:] = np.nan
        near = np.isfinite(xs) & np.isfinite(x) & ((xs - x) ** 2 + (ys - y) ** 2 <= (max_gap * max(abs(k), 1)) ** 2)
        xs, ys = np.where(near, xs, 0.0), np.where(near, ys, 0.0)
        sx += xs
        sy += ys
        sxx += xs * xs
        syy += ys * ys
        sxy += xs * ys
        cnt += near
    with np.errstate(invalid='ignore', divide='ignore'):
        mx, my = sx / cnt, sy / cnt
        cxx, cyy, cxy = sxx / cnt - mx * mx, syy / cnt - my * my, sxy / cnt - mx * my
        tr, det = cxx + cyy, cxx * cyy - cxy * cxy
        disc = np.sqrt(np.maximum(tr * tr / 4 - det, 0.0))
        lmax, lmin = tr / 2 + disc, tr / 2 - disc
        # normal = eigenvector of the smallest eigenvalue: (cxy, lmin - cxx) or (lmin - cyy, cxy)
        nx1, ny1 = cxy, lmin - cxx
        nx2, ny2 = lmin - cyy, cxy
        use2 = nx2 * nx2 + ny2 * ny2 > nx1 * nx1 + ny1 * ny1
        nx, ny = np.where(use2, nx2, nx1), np.where(use2, ny2, ny1)
        nn = np.hypot(nx, ny)
        good = (cnt >= half + 2) & (lmax > 1e-6) & (lmin <= line_ratio * lmax) & (nn > 1e-12)
        return np.where(good, nx / nn, np.nan), np.where(good, ny / nn, np.nan)


def information(nx, ny):
    """2x2 normal information matrix (per normal), eigenvalues, weakest direction (deg from base_link x)."""
    ok = np.isfinite(nx) & np.isfinite(ny)
    n = int(ok.sum())
    if n == 0:
        return dict(n=0)
    a, b = nx[ok], ny[ok]
    ixx, iyy, ixy = float((a * a).mean()), float((b * b).mean()), float((a * b).mean())
    w, v = np.linalg.eigh(np.array([[ixx, ixy], [ixy, iyy]]))
    weak = math.degrees(math.atan2(v[1, 0], v[0, 0]))
    weak = (weak + 90.0) % 180.0 - 90.0           # direction, not orientation: [-90, 90)
    return dict(n=n, ixx=ixx, iyy=iyy, ixy=ixy, lam_min=float(w[0]), lam_max=float(w[1]),
                fx=ixx / max(ixx + iyy, 1e-12), weak_deg=weak)


def is_degenerate(info, fx_thr=FX_DEGENERATE, weak_axis_deg=WEAK_AXIS_DEG, min_normals=MIN_NORMALS):
    if info.get('n', 0) < min_normals:
        return False
    return info['fx'] < fx_thr and abs(info['weak_deg']) <= weak_axis_deg


def scan_info(ranges, angle_min, angle_inc, range_min=0.05, range_max=MAX_RANGE_M, laser_yaw=0.0):
    x, y = scan_points(ranges, angle_min, angle_inc, range_min, range_max, laser_yaw)
    info = information(*normals(x, y))
    info['degenerate'] = is_degenerate(info)
    return info


def scan_msg_info(m, laser_yaw=0.0):
    return scan_info(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, laser_yaw)


class DegeneracyState:
    """Latest verdict for the EKF input node; stale (> max_age_s) counts as not degenerate (today's behaviour)."""

    def __init__(self, max_age_s=0.3):
        self.max_age_s, self.t, self.flag = max_age_s, None, False

    def update(self, t, flag):
        self.t, self.flag = t, bool(flag)

    def at(self, t):
        return self.flag if self.t is not None and 0.0 <= t - self.t <= self.max_age_s else False


# ---------------------------------------------------------------- self-test

def _synthetic(walls, n=1081, fov=math.radians(270)):
    """Ray-cast a scan from the origin against segments [(x0,y0,x1,y1)]."""
    a0, inc = -fov / 2, fov / (n - 1)
    rs = []
    for i in range(n):
        a = a0 + inc * i
        dx, dy = math.cos(a), math.sin(a)
        best = float('inf')
        for x0, y0, x1, y1 in walls:
            ex, ey = x1 - x0, y1 - y0
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = (x0 * ey - y0 * ex) / den
            u = (x0 * dy - y0 * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        rs.append(best)
    return rs, a0, inc


def self_test():
    corridor = [(-30, 0.8, 30, 0.8), (-30, -0.9, 30, -0.9)]
    rs, a0, inc = _synthetic(corridor)
    i = scan_info(rs, a0, inc)
    assert i['degenerate'] and i['fx'] < 0.01 and abs(i['weak_deg']) < 1, i
    room = corridor[:1] + [(-30, -0.9, 30, -0.9), (2.5, -0.9, 2.5, 0.8)]          # end wall 2.5 m ahead
    i2 = scan_info(*_synthetic(room))
    assert not i2['degenerate'] and i2['fx'] > 0.10, i2
    side = [(0.5, -30, 0.5, 30), (-0.6, -30, -0.6, 30)]                              # corridor across: lateral weak
    i3 = scan_info(*_synthetic(side))
    assert not i3['degenerate'] and i3['fx'] > 0.9 and abs(abs(i3['weak_deg']) - 90) < 1, i3
    rs4, a4, inc4 = _synthetic(corridor)
    i4 = scan_info([float('inf')] * len(rs4), a4, inc4)
    assert i4['n'] == 0 and not i4['degenerate']
    rng = np.random.default_rng(1)
    i5 = scan_info(list(np.array(rs) + rng.normal(0, 0.01, len(rs))), a0, inc)     # 1 cm range noise
    assert i5['degenerate'], i5
    st = DegeneracyState(0.3)
    assert not st.at(1.0)
    st.update(1.0, True)
    assert st.at(1.2) and not st.at(1.4) and not st.at(0.9)
    print('PASS: corridor (fx %.3f) DEGENERATE, weak axis %+.1f deg; corridor + end wall 2.5 m ahead fx %.2f not; '
          'transverse corridor (weak axis lateral) not; no returns: no verdict; 1 cm range noise still degenerate; '
          'verdict ages out after 0.3 s.' % (i['fx'], i['weak_deg'], i2['fx']))


# ---------------------------------------------------------------- offline report

def read_topics(bag_dir, topics):
    import rosbag2_py
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    info = yaml.safe_load((Path(bag_dir) / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if str(info.get('compression_mode') or '').upper() not in ('', 'NONE'):
        raise SystemExit('compressed bag: copy it to a scratch folder first (the reader writes .db3 files next to it)')
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=info['storage_identifier']),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {x.name: get_message(x.type) for x in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while r.has_next():
        t, raw, ns = r.read_next()
        out[t].append((ns * 1e-9, deserialize_message(raw, types[t])))
    del r
    return out


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def report(bag, track, out, label, laser_yaw=0.0):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d = read_topics(bag, ['/scan', '/odom_rf2o', '/sensors/core'])
    rows = []
    for t, m in d['/scan']:
        i = scan_msg_info(m, laser_yaw)
        rows.append((t, i.get('fx', float('nan')), i['degenerate'], i.get('n', 0)))
    t0 = rows[0][0]
    rf = [(t, m.twist.twist.linear.x, m.pose.pose.position.x, m.pose.pose.position.y) for t, m in d['/odom_rf2o']]
    if track and track != 'odom':
        import csv
        with open(track) as fp:
            tr = [(float(r['t']), float(r['x']), float(r['y'])) for r in csv.DictReader(fp)]
    else:
        tr = [(t, x, y) for t, _, x, y in rf]
    import params as vp
    gain = float(vp.get(vp.load(), 'drivetrain.speed_to_erpm_gain'))
    core = [(t, m.state.speed / gain) for t, m in d['/sensors/core']]
    ct = np.array([c[0] for c in core]) if core else np.array([0.0])
    cv = np.array([c[1] for c in core]) if core else np.array([0.0])
    rt = np.array([r[0] for r in rf])
    rv = np.array([r[1] for r in rf])
    st = np.array([r[0] for r in rows])
    sfx = np.array([r[1] for r in rows])
    sdg = np.array([r[2] for r in rows])
    moving = np.interp(st, ct, np.abs(cv)) > 0.15 if core else np.ones(len(st), bool)
    n_mov = int(moving.sum())
    # RF2O vx vs VESC vx while moving, split by the flag
    vesc_at_rf = np.interp(rt, ct, cv) if core else np.zeros(len(rt))
    flag_at_rf = np.array([sdg[max(0, np.searchsorted(st, t) - 1)] for t in rt]) if len(st) else np.zeros(len(rt), bool)
    mov_rf = np.abs(vesc_at_rf) > 0.15
    err = rv - vesc_at_rf

    def stat(mask):
        e = err[mask]
        return dict(n=int(mask.sum()), rf2o_minus_vesc_mean=float(e.mean()) if len(e) else None,
                    rf2o_minus_vesc_rms=float(np.sqrt((e ** 2).mean())) if len(e) else None,
                    abs_err_gt_0p15_frac=float((np.abs(e) > 0.15).mean()) if len(e) else None)

    # flagged segments (moving)
    segs, cur = [], None
    for t, fl, mv in zip(st, sdg, moving):
        if fl and mv:
            cur = [t, t] if cur is None else [cur[0], t]
        elif cur is not None:
            segs.append(cur)
            cur = None
    if cur:
        segs.append(cur)
    res = dict(bag=str(bag), label=label, scans=len(rows), scans_moving=n_mov,
               degenerate_moving=int((sdg & moving).sum()),
               degenerate_moving_frac=float((sdg & moving).sum() / max(n_mov, 1)),
               fx_moving_p05_p50_p95=[float(np.nanpercentile(sfx[moving], p)) for p in (5, 50, 95)] if n_mov else None,
               segments_moving=[dict(t0=round(a - t0, 2), dur=round(b - a, 2)) for a, b in segs],
               rf2o_vs_vesc_flagged=stat(mov_rf & flag_at_rf), rf2o_vs_vesc_unflagged=stat(mov_rf & ~flag_at_rf),
               thresholds=dict(FX_DEGENERATE=FX_DEGENERATE, WEAK_AXIS_DEG=WEAK_AXIS_DEG, MIN_NORMALS=MIN_NORMALS))
    out.mkdir(parents=True, exist_ok=True)
    (out / ('degeneracy_%s.json' % label)).write_text(json.dumps(res, indent=1))
    # plot: track coloured by fx (left), fx + flags and RF2O vs VESC speed over time (right)
    trt = np.array([p[0] for p in tr])
    fx_tr = np.interp(trt, st, np.nan_to_num(sfx, nan=1.0))
    dg_tr = np.array([sdg[max(0, np.searchsorted(st, t) - 1)] for t in trt])
    fig = plt.figure(figsize=(14, 6.2))
    ax = fig.add_subplot(1, 2, 1)
    xs, ys = np.array([p[1] for p in tr]), np.array([p[2] for p in tr])
    sc = ax.scatter(xs, ys, c=np.clip(fx_tr, 0, 0.5), cmap='Blues_r', s=6, vmin=0, vmax=0.5)
    ax.scatter(xs[dg_tr], ys[dg_tr], s=26, facecolors='none', edgecolors='#ec4647', linewidths=0.9,
               label='degenerate (fx < %.2f)' % FX_DEGENERATE)
    if np.ptp(ys) > 0.2 * np.ptp(xs) and np.ptp(xs) > 0.2 * np.ptp(ys):
        ax.set_aspect('equal')                     # a lap; a straight corridor stays readable without it
    ax.set_title('%s: forward information share fx along the track' % label, fontsize=10, color='#191919')
    ax.legend(loc='best', fontsize=8, frameon=False)
    fig.colorbar(sc, ax=ax, shrink=0.8, label='fx = I_xx / trace')
    ax2 = fig.add_subplot(2, 2, 2)
    ax2.plot(st - t0, sfx, color='#257de0', lw=1.0, label='fx')
    ax2.axhline(FX_DEGENERATE, color='#666666', lw=0.8, ls='--')
    ax2.fill_between(st - t0, 0, 1, where=sdg, color='#ec4647', alpha=0.15, step='mid', label='degenerate')
    ax2.set_ylim(0, 1)
    ax2.set_ylabel('fx')
    ax2.legend(loc='upper right', fontsize=8, frameon=False)
    ax3 = fig.add_subplot(2, 2, 4, sharex=ax2)
    ax3.plot(ct - t0, cv, color='#666666', lw=1.0, label='VESC vx')
    ax3.plot(rt - t0, rv, color='#f47230', lw=1.0, label='RF2O vx')
    ax3.fill_between(st - t0, -2, 2, where=sdg, color='#ec4647', alpha=0.12, step='mid')
    ax3.set_ylim(min(-0.2, float(np.nanmin(rv)) - 0.1 if len(rv) else -0.2), max(1.0, float(np.nanmax(cv)) + 0.1))
    ax3.set_xlabel('t [s]')
    ax3.set_ylabel('m/s')
    ax3.legend(loc='upper right', fontsize=8, frameon=False)
    for a in (ax, ax2, ax3):
        for s in ('top', 'right'):
            a.spines[s].set_visible(False)
    fig.tight_layout()
    fig.savefig(out / ('degeneracy_%s.png' % label), dpi=130)
    print(json.dumps({k: v for k, v in res.items() if k != 'segments_moving'}, indent=1))
    print('segments (moving):', res['segments_moving'][:20])
    print('-> %s/degeneracy_%s.{json,png}' % (out, label))
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', nargs='?')
    ap.add_argument('--track', default='odom', help="'odom' (= /odom_rf2o) or a trajectory CSV with t,x,y,yaw")
    ap.add_argument('--out', default='.')
    ap.add_argument('--label', default=None)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if not a.bag:
        ap.error('bag or --self-test')
    bag = Path(a.bag).expanduser().resolve()
    report(bag, a.track, Path(a.out).expanduser(), a.label or bag.parent.name[:15])
    return 0


if __name__ == '__main__':
    sys.exit(main())
