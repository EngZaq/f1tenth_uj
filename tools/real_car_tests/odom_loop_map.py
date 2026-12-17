#!/usr/bin/env python3
"""Map from the EKF odometry + ONE scan-verified loop closure (17 Dec, offline, no ROS graph). Fallback when
slam_toolbox bends a lap that the odometry already closes.

Why (17 Dec, track v2/v3, 0.5 m/s): the start and end of every lap were registered scan-to-scan (submaps of the first
and the last SUBMAP_M of the lap, multi-start ICP, residual ~4 cm). The live C1 EKF (/ekf/odom) closes each lap within
0.06-0.43 m and 3 deg of that truth; slam_toolbox loop closing on (ekf_map_rebuild.py) ends 1.0-2.8 m off it, so its
map has doubled walls and race_path/map_checks find no lap even though every car passed 0.03-0.12 m from the start pose.

1. Poses: the odometry topic (default /ekf/odom) at every /scan stamp, expressed in the still start pose
   (map origin = start pose, as build_map.sh expects; AMCL seed (0, 0, 0) on the taped footprint).
2. Loop closure: submap A = the still scans before motion + the first SUBMAP_M m driven, submap B = the last SUBMAP_M
   m before the car stops (both drawn at the odometry poses, 5 cm voxels). B is registered onto A (2-D ICP, starts
   every 10 deg within +-20 deg and every 0.5 m within +-2 m x +-1 m) -> correction T_c -> the true lap-end pose.
   Accepted when rms <= MAX_RMS_M and inliers >= MIN_INLIERS (else REFUSED: no map). The yaw error is spread over the
   driven increments by arc length and the track re-integrated; the translation left at the lap end is then spread
   linearly by arc length. Poses before motion are unchanged. LIMIT: one closure cannot undo a distance-scale error
   (it cancels round a loop but peaks mid-lap); map_checks' doubled walls and race_path's match rms show it.
3. Grid (map_saver trinary, 5 cm): every scan whose pose moved >= 0.05 m / 2 deg since the last one used; each beam
   (every BEAM_STRIDE-th, 0.12..HIT_MAX_M) marks a hit at its end and passes along it (FREE_MAX_M at most).
   slam_toolbox's rule: occupied when hits / (hits + passes) >= OCC_RATIO (0.1, its occupancy_threshold) and seen
   >= MIN_PASS (2, its min_pass_through) times; free when seen >= MIN_PASS times otherwise; unknown else.
4. --refine N (default 2): every scan from the first moving one is tracked in the grid just built (race_path.track:
   scan match + VESC / gyro motion prior, from the loop-corrected pose) and the grid rebuilt from the tracked poses.
   A pass is kept only when the mean wall thickness (map_checks.wall_checks) goes down; each pass is in the json.
Outputs in DIR: map_odom.pgm/.yaml, map_odom_trajectory.csv (t,x,y,yaw: map_checks --traj), odom_loop_map.json.
  odom_loop_map.py <run folder or bag dir> --out DIR [--odom /ekf/odom] [--submap-m 4.0] [--refine 2]
  odom_loop_map.py --self-test
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

SUBMAP_M = 4.0
MAX_RMS_M = 0.07
MIN_INLIERS = 0.6
BEAM_STRIDE = 2
HIT_MAX_M = 10.0
FREE_MAX_M = 8.0
OCC_RATIO = 0.1
MIN_PASS = 2
RES = 0.05
LASER_X = 0.215
MOVE_MPS = 0.15


def se2(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([[c, -s, p[0]], [s, c, p[1]], [0.0, 0.0, 1.0]])


def pose_of(T):
    return np.array([T[0, 2], T[1, 2], math.atan2(T[1, 0], T[0, 0])])


def scan_points(r, a0, da, laser_x, rmax=HIT_MAX_M, stride=1):
    a = a0 + da * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.12) & (r < rmax)
    ok[np.arange(len(r)) % stride != 0] = False
    return np.c_[r[ok] * np.cos(a[ok]) + laser_x, r[ok] * np.sin(a[ok])]


def icp(src, dst, x0, iters=30):
    """2-D point-to-point ICP, gate 1.0 -> 0.15 m -> ((x, y, yaw), rms within 0.15 m, inlier fraction) or None"""
    from scipy.spatial import cKDTree
    tree = cKDTree(dst)
    x, y, th = x0
    c, s = math.cos(th), math.sin(th)
    for it in range(iters):
        gate = max(0.15, 1.0 * (1 - it / 25))
        c, s = math.cos(th), math.sin(th)
        q = src @ np.array([[c, s], [-s, c]]) + [x, y]
        d, j = tree.query(q, distance_upper_bound=gate)
        ok = np.isfinite(d)
        if ok.sum() < 30:
            return None
        A, B = src[ok], dst[j[ok]]
        ma, mb = A.mean(0), B.mean(0)
        H = (A - ma).T @ (B - mb)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c, s = math.cos(th), math.sin(th)
        x, y = mb - ma @ np.array([[c, s], [-s, c]])
    q = src @ np.array([[c, s], [-s, c]]) + [x, y]
    d, _ = tree.query(q, distance_upper_bound=0.15)
    ok = np.isfinite(d)
    return (float(x), float(y), float(th)), float(np.sqrt(np.mean(d[ok] ** 2))) if ok.any() else 9.0, float(ok.mean())


def voxel(P, res=0.05):
    k = np.unique(np.floor(P / res).astype(np.int64), axis=0, return_index=True)[1]
    return P[k]


def submap(poses, scans, idx, laser_x):
    st, R, a0, da = scans
    P = [scan_points(R[k], a0, da, laser_x, stride=3) @ se2(poses[k])[:2, :2].T + poses[k][:2] for k in idx]
    return voxel(np.vstack(P))


def register(B, A):
    best = None
    for dth in np.radians(np.arange(-20, 21, 10)):
        for dx in np.arange(-2.0, 2.01, 0.5):
            for dy in np.arange(-1.0, 1.01, 0.5):
                r = icp(B, A, (dx, dy, dth))
                if r and (best is None or r[2] - 3 * r[1] > best[2] - 3 * best[1]):
                    best = r
    return best


def loop_correct(poses, arc, i_on, i_off, scans, laser_x, submap_m=SUBMAP_M):
    """-> (corrected poses, info dict). Raises SystemExit when the registration is not trusted."""
    st = scans[0]
    a = np.r_[np.arange(max(0, i_on - 30), i_on), np.nonzero((arc >= arc[i_on]) & (arc <= arc[i_on] + submap_m))[0]][::2]
    b = np.nonzero((arc >= arc[i_off] - submap_m) & (np.arange(len(arc)) <= i_off))[0][::2]
    A, B = submap(poses, scans, a, laser_x), submap(poses, scans, b, laser_x)
    best = register(B, A)
    if best is None:
        raise SystemExit('loop closure: no registration of the lap end onto the lap start')
    (cx, cy, cth), rms, inl = best
    info = dict(correction=[round(cx, 4), round(cy, 4), round(math.degrees(cth), 3)], rms_m=round(rms, 4),
                inliers=round(inl, 3), submap_m=submap_m, points_start=len(A), points_end=len(B))
    if rms > MAX_RMS_M or inl < MIN_INLIERS:
        raise SystemExit('loop closure REFUSED (rms %.3f m > %.2f or inliers %.2f < %.2f): %s'
                         % (rms, MAX_RMS_M, inl, MIN_INLIERS, json.dumps(info)))
    Tc = se2((cx, cy, cth))
    end = pose_of(Tc @ se2(poses[i_off]))
    info['odom_end'] = [round(v, 3) for v in poses[i_off][:2]] + [round(math.degrees(poses[i_off][2]), 2)]
    info['true_end'] = [round(v, 3) for v in end[:2]] + [round(math.degrees(end[2]), 2)]
    info['odom_lap_error_m'] = round(float(np.hypot(*(end[:2] - poses[i_off][:2]))), 3)
    # 1. the yaw error is spread over the driven increments (a heading-rate error bends the whole lap: re-integrate)
    span = arc[i_off] - arc[i_on]
    dth = math.atan2(math.sin(end[2] - poses[i_off][2]), math.cos(end[2] - poses[i_off][2]))
    out = poses.copy()
    for k in range(i_on + 1, len(poses)):
        inc = pose_of(np.linalg.inv(se2(poses[k - 1])) @ se2(poses[k]))
        f = (arc[k] - arc[k - 1]) / span if k <= i_off else 0.0
        out[k] = pose_of(se2(out[k - 1]) @ se2((inc[0], inc[1], inc[2] + f * dth)))
    # 2. the translation left at the lap end is spread linearly over the arc length
    rem = end[:2] - out[i_off][:2]
    for k in range(i_on, len(poses)):
        out[k][:2] += min(1.0, (arc[k] - arc[i_on]) / span) * rem
    info['yaw_spread_deg'] = round(math.degrees(dth), 3)
    info['translation_spread_m'] = [round(float(v), 3) for v in rem]
    return out, info


def build_grid(poses, scans, laser_x, keep):
    st, R, a0, da = scans
    pts_all, hit_all = [], []
    for k in keep:
        r = R[k]
        a = a0 + da * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.12) & (r < HIT_MAX_M) & (np.arange(len(r)) % BEAM_STRIDE == 0)
        rr, aa = r[ok], a[ok]
        T = se2(poses[k])
        ends = np.c_[rr * np.cos(aa) + laser_x, rr * np.sin(aa)] @ T[:2, :2].T + T[:2, 2]
        hit_all.append(ends)
        n = int(FREE_MAX_M / (RES * 0.5))
        t = (np.arange(n) + 0.5) * RES * 0.5
        lim = np.minimum(rr, FREE_MAX_M) - RES
        m = t[None, :] < lim[:, None]
        px = laser_x + t[None, :] * np.cos(aa)[:, None]
        py = t[None, :] * np.sin(aa)[:, None]
        P = np.c_[px[m], py[m]] @ T[:2, :2].T + T[:2, 2]
        pts_all.append(P)
    H = np.vstack(hit_all)
    lo = np.floor(H.min(0) / RES) * RES - 1.0
    hi = np.ceil(H.max(0) / RES) * RES + 1.0
    w, h = int(round((hi[0] - lo[0]) / RES)), int(round((hi[1] - lo[1]) / RES))
    hits = np.zeros(w * h, np.int64)
    passes = np.zeros(w * h, np.int64)

    def acc(arr, P):
        ij = np.floor((P - lo) / RES).astype(np.int64)
        ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < w) & (ij[:, 1] < h)
        lin = ij[ok, 1] * w + ij[ok, 0]
        arr += np.bincount(lin, minlength=w * h)
    acc(hits, H)
    for P in pts_all:
        # one pass per cell per scan
        ij = np.unique(np.floor((P - lo) / RES).astype(np.int64), axis=0)
        acc(passes, (ij + 0.5) * RES + lo)
    hits, passes = hits.reshape(h, w), passes.reshape(h, w)
    passes = np.maximum(passes - hits, 0)
    seen = hits + passes
    occ = (seen >= MIN_PASS) & (hits >= 1) & (hits >= OCC_RATIO * seen)
    free = (seen >= MIN_PASS) & ~occ
    return occ, free, (float(lo[0]), float(lo[1]))


def write_map(out, stem, occ, free, origin):
    img = np.full(occ.shape, 205, np.uint8)
    img[free] = 254
    img[occ] = 0
    img = img[::-1]
    with open(out / (stem + '.pgm'), 'wb') as fp:
        fp.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        fp.write(img.tobytes())
    (out / (stem + '.yaml')).write_text('image: %s.pgm\nmode: trinary\nresolution: %.4f\norigin: [%.4f, %.4f, 0.0000]\n'
                                        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n' % (stem, RES, origin[0], origin[1]))


def read_run(path, odom_topic):
    import analyze as A
    p = Path(path).expanduser()
    bag = p / 'bag' if (p / 'bag' / 'metadata.yaml').exists() else p
    data = A.read_bag(bag)

    def st(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    sc = data.get('/scan') or []
    od = data.get(odom_topic) or []
    core = data.get('/sensors/core') or []
    if not sc or not od or not core:
        raise SystemExit('need /scan, %s and /sensors/core in %s' % (odom_topic, bag))
    m0 = sc[0][1]
    scans = (np.array([st(m.header) for _, m in sc]), np.array([np.asarray(m.ranges, np.float32) for _, m in sc]),
             float(m0.angle_min), float(m0.angle_increment))
    O = np.array([(st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))
                  for _, m in od])
    C = np.array([(st(m.header), float(m.state.speed)) for _, m in core])
    lx = LASER_X
    for _, m in data.get('/tf_static') or []:
        for tr in m.transforms:
            if tr.child_frame_id.lstrip('/') == 'laser':
                lx = float(tr.transform.translation.x)
    return scans, O, C, lx


def run(folder, out, odom_topic='/ekf/odom', submap_m=SUBMAP_M, gain=None, refine=2):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import params as vp
    gain = gain or float(vp.get(vp.load(), 'drivetrain.speed_to_erpm_gain'))
    scans, O, C, lx = read_run(folder, odom_topic)
    st = scans[0]
    mv = np.nonzero(np.abs(C[:, 1]) / gain > MOVE_MPS)[0]
    if not mv.size:
        raise SystemExit('the car never drove')
    t_on, t_off = C[mv[0], 0], C[mv[-1], 0]
    yaw_u = np.unwrap(O[:, 3])
    raw = np.c_[np.interp(st, O[:, 0], O[:, 1]), np.interp(st, O[:, 0], O[:, 2]), np.interp(st, O[:, 0], yaw_u)]
    i_on = max(0, int(np.searchsorted(st, t_on)) - 1)
    i_off = min(len(st) - 1, int(np.searchsorted(st, t_off + 1.0)))
    T0 = np.linalg.inv(se2(raw[max(0, i_on - 3)]))
    poses = np.array([pose_of(T0 @ se2(p)) for p in raw])
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])))])
    fixed, info = loop_correct(poses, arc, i_on, i_off, scans, lx, submap_m)
    keep, last = [], None
    for k in range(len(st)):
        if last is None or np.hypot(*(fixed[k][:2] - fixed[last][:2])) >= 0.05 or abs(fixed[k][2] - fixed[last][2]) >= math.radians(2):
            keep.append(k)
            last = k
    occ, free, origin = build_grid(fixed, scans, lx, keep)
    import map_checks as mc
    thick = mc.wall_checks(occ, RES, free)[0]['mean_thickness_m']
    info['passes'] = [dict(pass_=0, source='odometry + loop closure', mean_thickness_m=thick)]
    if refine:
        import race_path as rp
        rscans, core, imu, _ = rp.load_run(folder)
        odo = rp.odometry(core, imu, gain)
        i0 = int(np.searchsorted(rscans[0], t_on))
        for k in range(refine):
            gm = rp.GridMap(occ=occ, res=RES, origin=origin)
            tr = rp.track(gm, rscans, odo, tuple(fixed[i0]), i0, len(rscans[0]) - 1, lx)
            cand = fixed.copy()
            cand[i0:i0 + len(tr)] = tr[:, 1:4]
            occ2, free2, origin2 = build_grid(cand, scans, lx, keep)
            th2 = mc.wall_checks(occ2, RES, free2)[0]['mean_thickness_m']
            kept = th2 < thick
            info['passes'].append(dict(pass_=k + 1, source='scans tracked in the previous grid', mean_thickness_m=th2,
                                       match_rms_median_m=round(float(np.median(tr[:, 4])), 4), kept=bool(kept)))
            if not kept:
                break
            fixed, occ, free, origin, thick = cand, occ2, free2, origin2, th2
    out = Path(out).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    write_map(out, 'map_odom', occ, free, origin)
    with open(out / 'map_odom_trajectory.csv', 'w', newline='') as fp:
        w = csv.writer(fp)
        w.writerow(['t', 'x', 'y', 'yaw'])
        for k in range(len(st)):
            w.writerow(['%.6f' % st[k], '%.5f' % fixed[k][0], '%.5f' % fixed[k][1], '%.6f' % fixed[k][2]])
    info.update(run=str(folder), odom=odom_topic, scans=len(st), scans_used=len(keep), motion_s=round(t_off - t_on, 1),
                path_m=round(float(arc[i_off] - arc[i_on]), 2), map=str(out / 'map_odom.yaml'),
                known_m2=round(float((occ | free).sum()) * RES * RES, 1))
    (out / 'odom_loop_map.json').write_text(json.dumps(info, indent=1))
    print(json.dumps(info, indent=1))
    return info


def self_test():
    """Synthetic: a 10 x 4 m loop corridor, odometry with a 6 deg/lap yaw bias (time-type error: exactly what the
    arc-length spread undoes),
    360 deg scans from the true poses -> the loop correction brings the end back within 10 cm / 1 deg of the truth and
    the grid's walls are thin (occupied cells near a true wall)."""
    rng = np.random.default_rng(1)
    segs = np.array([(-1, -1, 11, -1), (11, -1, 11, 5), (11, 5, -1, 5), (-1, 5, -1, -1),
                     (1, 1, 9, 1), (9, 1, 9, 3), (9, 3, 1, 3), (1, 3, 1, 1)], float)
    walls = [np.c_[np.linspace(a, c, 600), np.linspace(b, d, 600)] for a, b, c, d in segs]
    W = np.vstack(walls)
    # true lap: rounded rectangle through the corridor centre (y = 0 and y = 4, x = 0 and x = 10), 1.1 laps
    pts = []
    for s in np.arange(0, 1.1 * 28.0, 0.05):
        u = s % 28.0
        if u < 10:
            pts.append((u, 0.0, 0.0))
        elif u < 14:
            pts.append((10.0, u - 10, math.pi / 2))
        elif u < 24:
            pts.append((10 - (u - 14), 4.0, math.pi))
        else:
            pts.append((0.0, 4 - (u - 24), -math.pi / 2))
    true = np.array(pts)
    # smooth the yaw (corners) for a drivable heading
    yaw_u = np.unwrap(true[:, 2])
    k = np.ones(15) / 15
    yaw_s = np.convolve(np.pad(yaw_u, 7, mode='edge'), k, mode='valid')
    true[:, 2] = yaw_s
    n_still = 30
    true = np.vstack([np.repeat(true[:1], n_still, 0), true])
    # odometry: integrate the true increments with a 2 % distance error and a 2 deg per lap yaw bias
    odo = [true[0].copy()]
    for i in range(1, len(true)):
        Ti = np.linalg.inv(se2(true[i - 1])) @ se2(true[i])
        d = pose_of(Ti)
        if i > n_still:
            d[2] += math.radians(6.0) / (28.0 / 0.05)
        odo.append(pose_of(se2(odo[-1]) @ se2(d)))
    odo = np.array(odo)
    from scipy.spatial import cKDTree
    tree = cKDTree(W)
    ang = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    R = []
    for p in true:
        c, s_ = math.cos(p[2]), math.sin(p[2])
        o = p[:2] + [c * LASER_X, s_ * LASER_X]
        dx, dy = np.cos(ang + p[2])[:, None], np.sin(ang + p[2])[:, None]
        ex, ey = (segs[:, 2] - segs[:, 0])[None], (segs[:, 3] - segs[:, 1])[None]
        wx, wy = (segs[:, 0] - o[0])[None], (segs[:, 1] - o[1])[None]
        den = dx * ey - dy * ex
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (wx * ey - wy * ex) / den
            u = (wx * dy - wy * dx) / den
        t[(den == 0) | (u < 0) | (u > 1) | (t < 0.12)] = np.inf
        rs = t.min(1)
        rs[rs > 8.0] = np.inf
        R.append(rs + rng.normal(0, 0.01, len(rs)))
    R = np.array(R, np.float32)
    st = np.arange(len(true)) * 0.1
    scans = (st, R, -math.pi, 2 * math.pi / 720)
    arc = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(odo[:, 0]), np.diff(odo[:, 1])))])
    i_on, i_off = n_still, len(true) - 1
    err0 = np.hypot(*(odo[i_off][:2] - true[i_off][:2]))
    fixed, info = loop_correct(odo, arc, i_on, i_off, scans, LASER_X)
    err1 = np.hypot(*(fixed[i_off][:2] - true[i_off][:2]))
    dyaw = abs(math.degrees(math.atan2(math.sin(fixed[i_off][2] - true[i_off][2]), math.cos(fixed[i_off][2] - true[i_off][2]))))
    assert err0 > 0.1, err0
    assert err1 < 0.10 and dyaw < 1.0, (err1, dyaw, info)
    keep = list(range(0, len(true), 2))
    occ, free, origin = build_grid(fixed, scans, LASER_X, keep)
    jj, ii = np.nonzero(occ)
    P = np.c_[origin[0] + (ii + 0.5) * RES, origin[1] + (jj + 0.5) * RES]
    dist = tree.query(P)[0]
    occ0, _, origin0 = build_grid(odo, scans, LASER_X, keep)
    jj, ii = np.nonzero(occ0)
    d0 = tree.query(np.c_[origin0[0] + (ii + 0.5) * RES, origin0[1] + (jj + 0.5) * RES])[0]
    assert np.percentile(dist, 95) < 0.08, np.percentile(dist, 95)
    assert np.percentile(dist, 95) < 0.5 * np.percentile(d0, 95) or np.percentile(d0, 95) < 0.08
    print('odom_loop_map self-test PASS: lap-end error %.2f m -> %.3f m (%.2f deg); walls p95 %.3f m (uncorrected %.3f m)'
          % (err0, err1, dyaw, np.percentile(dist, 95), np.percentile(d0, 95)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', nargs='?')
    ap.add_argument('--out')
    ap.add_argument('--odom', default='/ekf/odom')
    ap.add_argument('--submap-m', type=float, default=SUBMAP_M)
    ap.add_argument('--refine', type=int, default=2, help='scan-to-grid refinement passes (0 = off)')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    if not a.run or not a.out:
        ap.error('run folder and --out are required')
    run(a.run, a.out, a.odom, a.submap_m, refine=a.refine)


if __name__ == '__main__':
    main()
