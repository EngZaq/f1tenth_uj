#!/usr/bin/env python3
"""Map checks for a freshly built map (Moatasem, 10 Dec; build_map.sh step 3). Offline, no ROS.

  map_checks.py <map.yaml> [--traj <slam trajectory csv t,x,y,yaw>] [--ref <reference map.yaml>] [--out DIR]
  map_checks.py --self-test

1. Origin = start pose: the first trajectory pose must be within ORIGIN_M / ORIGIN_DEG of (0, 0, 0). The map frame is
   the odometry frame at the bag start, so a lap that starts on the taped footprint has the footprint at (0, 0, 0)
   and AMCL's seed (0, 0, 0) is right by construction.
2. Lap closure: the trajectory leaves the start (> 3 m), turns >= 300 deg, and comes back; at its closest approach to
   the start: distance and heading difference to the start pose. Only a pointer: the car does not drive back over the
   footprint exactly.
3. Walls: occupied cells -> one-cell skeleton (Zhang-Suen). Mean wall thickness = occupied cells / skeleton cells x
   resolution (one clean wall = 1-2 cells = 5-10 cm). Doubled walls: skeleton cells with a parallel (<= 20 deg)
   skeleton segment 10-25 cm away on the wall normal and only SEEN-FREE cells in between = the same wall drawn twice
   INFO only, not a flag: on 5 Dec a narrow island seen from both faces scores the same (slam_toolbox marks its
   inside free). The wall flag is the mean thickness > THICK_FLAG_M (12 cm): map_clean 0.082, distorted 0.098 m.
4. --ref: rigid 2-D ICP of the occupied cells onto the reference map's (start rotations every 15 deg) -> transform
   (x, y, yaw) and the distance of every occupied cell to the nearest reference wall after it (median / p95 /
   share within 5 and 10 cm). Same room: expect walls within ~5 cm.
5. 11 Dec --despeck N (build_map.sh: 8): occupied 8-connected blobs of <= N cells (not connected to a wall:
   race_path.speck_mask) are set free IN THE PGM before the checks (and so before race_path.py); 'specks' in the
   output lists each (cells, x, y). The 10 Dec map has 20. --stamp: writes <pgm stem>.sha256 next to the map
   ("<sha256>  map_clean.pgm", sha256sum -c format) AFTER the despeck: the route loader compares it on the Jetson.
Output: JSON on stdout (and DIR/map_checks.json + map_checks.png with --out).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ORIGIN_M, ORIGIN_DEG = 0.05, 2.0
THICK_FLAG_M = 0.12


def load_map(yaml_path):
    """map_saver yaml + pgm -> (occupied bool array [row 0 = top], resolution, origin (x, y))"""
    occ, _, res, org = load_map_full(yaml_path)
    return occ, res, org


def load_map_full(yaml_path):
    """-> (occupied, free, resolution, origin); unknown = neither"""
    import yaml
    y = yaml.safe_load(open(yaml_path))
    pgm = Path(yaml_path).parent / y['image']
    raw = open(pgm, 'rb').read()
    tok, pos = [], 0
    while len(tok) < 4:                       # P5 header: magic, width, height, maxval (comments allowed)
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            while raw[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        s = pos
        while not raw[pos:pos + 1].isspace():
            pos += 1
        tok.append(raw[s:pos])
    pos += 1
    w, h = int(tok[1]), int(tok[2])
    img = np.frombuffer(raw[pos:pos + w * h], np.uint8).reshape(h, w)
    occ_t = float(y.get('occupied_thresh', 0.65))
    p = (255.0 - img) / 255.0 if not y.get('negate', 0) else img / 255.0
    free_t = float(y.get('free_thresh', 0.25))
    return p > occ_t, p < free_t, float(y['resolution']), (float(y['origin'][0]), float(y['origin'][1]))


def _pgm_split(raw):
    """binary PGM bytes -> (header bytes, width, height, pixel offset)"""
    tok, pos = [], 0
    while len(tok) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            while raw[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        s0 = pos
        while not raw[pos:pos + 1].isspace():
            pos += 1
        tok.append(raw[s0:pos])
    if tok[0] != b'P5' or int(tok[3]) > 255:
        raise ValueError('only 8-bit binary PGM (P5)')
    return raw[:pos + 1], int(tok[1]), int(tok[2]), pos + 1


def despeck_file(yaml_path, max_cells=8):
    """11 Dec: occupied blobs of <= max_cells cells set to free in the map's PGM (in place) -> [dict(cells, x, y)]"""
    import yaml
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from race_path import speck_mask
    y = yaml.safe_load(open(yaml_path))
    pgm = Path(yaml_path).parent / y['image']
    raw = pgm.read_bytes()
    head, w, h, off = _pgm_split(raw)
    img = np.frombuffer(raw[off:off + w * h], np.uint8).reshape(h, w).copy()
    occ, _, res, origin = load_map_full(yaml_path)
    mask, blobs = speck_mask(occ, max_cells)
    if not mask.any():
        return []
    img[mask] = 0 if y.get('negate', 0) else 254          # map_saver's free value
    pgm.write_bytes(head + img.tobytes() + raw[off + w * h:])
    return [dict(cells=c, x=round(origin[0] + (cc + 0.5) * res, 3), y=round(origin[1] + (h - 1 - r + 0.5) * res, 3))
            for c, r, cc in blobs]


def write_stamp(yaml_path):
    """11 Dec: <pgm stem>.sha256 next to the map, sha256sum format -> (path, hex digest)"""
    import hashlib
    import yaml
    y = yaml.safe_load(open(yaml_path))
    pgm = Path(yaml_path).parent / y['image']
    digest = hashlib.sha256(pgm.read_bytes()).hexdigest()
    out = pgm.with_suffix('.sha256')
    out.write_text('%s  %s\n' % (digest, pgm.name))
    return out, digest


def cells_to_xy(mask, res, origin):
    r, c = np.nonzero(mask)
    h = mask.shape[0]
    return np.c_[origin[0] + (c + 0.5) * res, origin[1] + (h - 1 - r + 0.5) * res]


def skeleton(mask):
    """Zhang-Suen thinning (numpy, vectorised per sub-iteration)"""
    img = np.pad(mask.astype(np.uint8), 1)
    changed = True
    while changed:
        changed = False
        for step in (0, 1):
            P = img
            p2, p3, p4 = P[:-2, 1:-1], P[:-2, 2:], P[1:-1, 2:]
            p5, p6, p7 = P[2:, 2:], P[2:, 1:-1], P[2:, :-2]
            p8, p9 = P[1:-1, :-2], P[:-2, :-2]
            nb = [p2, p3, p4, p5, p6, p7, p8, p9]
            B = sum(n.astype(int) for n in nb)
            A = sum(((nb[i] == 0) & (nb[(i + 1) % 8] == 1)).astype(int) for i in range(8))
            if step == 0:
                c1, c2 = p2 * p4 * p6, p4 * p6 * p8
            else:
                c1, c2 = p2 * p4 * p8, p2 * p6 * p8
            rm = (P[1:-1, 1:-1] == 1) & (B >= 2) & (B <= 6) & (A == 1) & (c1 == 0) & (c2 == 0)
            if rm.any():
                img[1:-1, 1:-1][rm] = 0
                changed = True
    return img[1:-1, 1:-1].astype(bool)


def wall_checks(occ, res, free=None):
    from scipy.spatial import cKDTree
    sk = skeleton(occ)
    n_occ, n_sk = int(occ.sum()), int(sk.sum())
    out = dict(occupied_cells=n_occ, skeleton_cells=n_sk, occupied_m2=round(n_occ * res * res, 2),
               wall_length_m=round(n_sk * res, 1),
               mean_thickness_m=round(n_occ / max(n_sk, 1) * res, 3))
    pts = np.c_[np.nonzero(sk)].astype(float)            # (row, col)
    if len(pts) < 10:
        out.update(doubled_fraction=0.0)
        return out, sk, np.zeros(0, bool)
    tree = cKDTree(pts)
    dirs = np.zeros((len(pts), 2))
    for i, nb in enumerate(tree.query_ball_point(pts, 3.0)):
        q = pts[nb] - pts[nb].mean(0)
        if len(nb) >= 3:
            w, v = np.linalg.eigh(q.T @ q)
            dirs[i] = v[:, 1]
    lo, hi = 0.10 / res, 0.25 / res
    doubled = np.zeros(len(pts), bool)
    for i in range(len(pts)):
        d = dirs[i]
        if not d.any():
            continue
        nrm = np.array([-d[1], d[0]])
        for j in tree.query_ball_point(pts[i], hi):
            v = pts[j] - pts[i]
            dist = np.hypot(*v)
            if dist < lo or abs(v @ nrm) < 0.9 * dist:      # must lie on the normal
                continue
            if abs(dirs[j] @ d) < math.cos(math.radians(20)):
                continue
            m = int(math.ceil(dist)) - 1                     # nothing occupied strictly in between
            k = np.arange(1, m + 1) / (m + 1)
            rr = np.round(pts[i][0] + k * v[0]).astype(int)
            cc = np.round(pts[i][1] + k * v[1]).astype(int)
            inner = (np.hypot(rr - pts[i][0], cc - pts[i][1]) >= 0.99) & (np.hypot(rr - pts[j][0], cc - pts[j][1]) >= 0.99)
            # the cells in between must have been SEEN free: a wall drawn twice (lidar rays pass the inner ghost
            # line); a narrow island seen from both sides has never-observed (unknown) cells inside instead
            seen_free = free[rr[inner], cc[inner]].all() if free is not None else True
            if inner.any() and not occ[rr[inner], cc[inner]].any() and seen_free:
                doubled[i] = True
                break
    out.update(doubled_fraction=round(float(doubled.mean()), 3), doubled_cells=int(doubled.sum()))
    return out, sk, doubled


def origin_check(traj):
    x, y, yaw = traj[0, 1], traj[0, 2], traj[0, 3]
    d, a = math.hypot(x, y), math.degrees(abs(math.atan2(math.sin(yaw), math.cos(yaw))))
    return dict(first_pose=[round(x, 3), round(y, 3), round(math.degrees(yaw), 2)], distance_m=round(d, 3),
                heading_deg=round(a, 2), ok=bool(d <= ORIGIN_M and a <= ORIGIN_DEG))


def closure_check(traj):
    x, y, yaw = traj[:, 1], traj[:, 2], np.unwrap(traj[:, 3])
    r = np.hypot(x - x[0], y - y[0])
    away = np.nonzero(r > 3.0)[0]
    if not len(away):
        return dict(ok=None, note='never more than 3 m from the start')
    turned = np.abs(yaw - yaw[0])
    cand = np.nonzero((np.arange(len(r)) > away[0]) & (turned >= math.radians(300)))[0]
    if not len(cand):
        return dict(ok=None, note='no full turn after leaving the start')
    seg = cand[: max(1, np.searchsorted(cand, cand[0] + 2000))]
    k = seg[np.argmin(r[seg])]
    dh = math.degrees(math.atan2(math.sin(traj[k, 3] - traj[0, 3]), math.cos(traj[k, 3] - traj[0, 3])))
    return dict(closest_return_m=round(float(r[k]), 3), heading_diff_deg=round(dh, 2), t_s=round(float(traj[k, 0] - traj[0, 0]), 1),
                ok=bool(r[k] <= 0.6))


def icp(src, dst, yaw0_deg=0.0, iters=60):
    """point-to-plane ICP (dst normals from 7 neighbours, linearised small-angle step), gate shrinking 1.0 -> 0.15 m
    -> (R, t, point-to-point distance of every src point after the fit)"""
    from scipy.spatial import cKDTree
    tree = cKDTree(dst)
    _, nb = tree.query(dst, k=min(7, len(dst)))
    nrm = np.zeros_like(dst)
    for i in range(len(dst)):
        q = dst[nb[i]] - dst[nb[i]].mean(0)
        w, v = np.linalg.eigh(q.T @ q)
        nrm[i] = v[:, 0]
    th = math.radians(yaw0_deg)
    t = np.zeros(2)
    for it in range(iters):
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        p = src @ R.T + t
        d, j = tree.query(p)
        m = d < max(0.15, 1.0 * 0.93 ** it)
        if m.sum() < 20:
            break
        n, q, pm = nrm[j[m]], dst[j[m]], p[m]
        # residual r = n . (p + dth * perp(p - c) + dt - q), c = rotation centre (mean of p)
        c = pm.mean(0)
        perp = np.c_[-(pm[:, 1] - c[1]), pm[:, 0] - c[0]]
        A = np.c_[(n * perp).sum(1), n]
        b = -(n * (pm - q)).sum(1)
        x, *_ = np.linalg.lstsq(A, b, rcond=None)
        dth, dt = x[0], x[1:]
        # apply the rotation about c: p' = Rd (p - c) + c + dt
        Rd = np.array([[math.cos(dth), -math.sin(dth)], [math.sin(dth), math.cos(dth)]])
        th += dth
        t = Rd @ (t - c) + c + dt
        if abs(dth) < 1e-7 and np.hypot(*dt) < 1e-7:
            break
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    d, _ = tree.query(src @ R.T + t)
    return R, t, d


def ref_check(occ, res, origin, ref_yaml):
    ro, rres, rorg = load_map(ref_yaml)
    src, dst = cells_to_xy(occ, res, origin), cells_to_xy(ro, rres, rorg)
    best = None
    for y0 in range(-180, 180, 15):
        R, t, d = icp(src, dst, y0)
        score = float(np.mean(np.minimum(d, 0.3)))
        if best is None or score < best[0]:
            best = (score, R, t, d)
    _, R, t, d = best
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    ov = d < 0.30                                     # overlap: cells of walls present in both maps
    return dict(ref=str(ref_yaml), transform=dict(x=round(float(t[0]), 3), y=round(float(t[1]), 3), yaw_deg=round(yaw, 2)),
                overlap_share=round(float(ov.mean()), 3),
                median_m=round(float(np.median(d[ov])), 3), p95_m=round(float(np.percentile(d[ov], 95)), 3),
                within_5cm=round(float((d[ov] <= 0.05).mean()), 3), within_10cm=round(float((d[ov] <= 0.10).mean()), 3),
                ok=bool(np.median(d[ov]) <= 0.05))


def check(map_yaml, traj_csv=None, ref_yaml=None, out_dir=None, despeck=0, stamp=False):
    specks = despeck_file(map_yaml, despeck) if despeck > 0 else None     # 11 Dec: before every check
    stamp_info = None
    if stamp:
        sp, dg = write_stamp(map_yaml)
        stamp_info = dict(file=str(sp), sha256=dg)
    occ, free, res, origin = load_map_full(map_yaml)
    walls, sk, dbl = wall_checks(occ, res, free)
    # doubled-wall candidates are INFO only: on the 5 Dec maps a narrow island seen from both sides scores like a
    # doubled wall (map_clean 0.158 vs the distorted map_lc_on 0.137); the thickness separates them (0.082 / 0.098)
    walls['ok'] = bool(walls['mean_thickness_m'] <= THICK_FLAG_M)
    walls['doubled_note'] = 'INFO only (narrow islands score too); look at map_checks.png'
    out = dict(map=str(map_yaml), resolution=res, size_m=[round(occ.shape[1] * res, 2), round(occ.shape[0] * res, 2)],
               walls=walls)
    if specks is not None:
        out['specks'] = dict(max_cells=despeck, removed=len(specks), list=specks)
    if stamp_info:
        out['stamp'] = stamp_info
    traj = None
    if traj_csv:
        traj = np.loadtxt(traj_csv, delimiter=',', skiprows=1, usecols=(0, 1, 2, 3))
        out['origin'] = origin_check(traj)
        out['closure'] = closure_check(traj)
    if ref_yaml:
        out['reference'] = ref_check(occ, res, origin, ref_yaml)
    flags = [k for k in ('walls', 'origin', 'reference') if k in out and out[k].get('ok') is False]
    out['verdict'] = 'PASS' if not flags else 'FLAG: ' + ', '.join(flags)
    if out_dir:
        Path(out_dir).mkdir(parents=True, exist_ok=True)
        (Path(out_dir) / 'map_checks.json').write_text(json.dumps(out, indent=1))
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(10, 6))
        h, w = occ.shape
        ext = [origin[0], origin[0] + w * res, origin[1], origin[1] + h * res]
        ax.imshow(np.where(occ, 0.0, 1.0), cmap='gray', extent=ext, vmin=0, vmax=1)
        sx = cells_to_xy(sk, res, origin)
        ax.plot(sx[:, 0], sx[:, 1], ',', color='#257de0')
        if dbl.any():
            r_, c_ = np.nonzero(sk)
            dx = np.c_[origin[0] + (c_[dbl] + 0.5) * res, origin[1] + (h - 1 - r_[dbl] + 0.5) * res]
            ax.plot(dx[:, 0], dx[:, 1], '.', color='#ec4647', ms=3, label='doubled-wall candidates')
        if traj is not None:
            ax.plot(traj[:, 1], traj[:, 2], color='#00b894', lw=0.8, label='SLAM trajectory')
            ax.plot(0, 0, 'o', color='#00b894', ms=8)
            ax.arrow(0, 0, 0.4, 0, width=0.03, color='#00b894')
        ax.set_aspect('equal')
        ax.set_title('%s: %s' % (Path(map_yaml).name, out['verdict']))
        ax.legend(fontsize=8, loc='best')
        fig.tight_layout()
        fig.savefig(Path(out_dir) / 'map_checks.png', dpi=110)
    return out


def self_test():
    import tempfile
    # synthetic room: 6 x 4 m box, one wall drawn twice 15 cm apart on the right side
    res = 0.05
    occ = np.zeros((100, 140), bool)
    occ[10, 10:130] = occ[90, 10:130] = True
    occ[10:91, 10] = occ[10:91, 130] = True
    w, sk, dbl = wall_checks(occ, res)
    assert w['doubled_fraction'] == 0.0 and w['mean_thickness_m'] <= 0.06, w
    occ2 = occ.copy()
    occ2[10:91, 127] = True                          # the right wall again, 15 cm inside
    w2, _, _ = wall_checks(occ2, res)
    w2f, _, _ = wall_checks(occ2, res, np.ones_like(occ2))
    assert w2f['doubled_fraction'] > 0.1, w2f
    thick = occ.copy()
    thick[9:12, 10:130] = True
    assert skeleton(thick).sum() <= occ.sum() + 5, (skeleton(thick).sum(), occ.sum())
    # ICP recovers a 0.1 m / 3 deg offset on an irregular polygon (walls in many directions)
    poly = np.array([[0, 0], [6, 0.5], [7, 3], [4, 4.5], [1, 3.5], [0, 0]])
    src = np.vstack([np.c_[np.linspace(a[0], b[0], 80), np.linspace(a[1], b[1], 80)] for a, b in zip(poly[:-1], poly[1:])])
    th = math.radians(3.0)
    R0 = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    dst = src @ R0.T + np.array([0.1, -0.05])
    R, t, d = icp(src, dst, 0.0)
    assert abs(math.degrees(math.atan2(R[1, 0], R[0, 0])) - 3.0) < 0.3 and np.median(d) < 0.02, (R, t, np.median(d))
    # origin / closure
    a = np.linspace(0, 2 * math.pi, 400)
    traj = np.c_[np.arange(400) * 0.1, 2 * np.sin(a), 2 - 2 * np.cos(a), a]
    assert origin_check(traj)['ok'] and closure_check(traj)['ok'] is not False
    traj[:, 1] += 0.2
    assert not origin_check(traj)['ok']
    # map file round trip
    with tempfile.TemporaryDirectory() as td:
        img = np.where(occ, 0, 254).astype(np.uint8)
        (Path(td) / 'm.pgm').write_bytes(b'P5\n# x\n140 100\n255\n' + img.tobytes())
        (Path(td) / 'm.yaml').write_text('image: m.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\nnegate: 0\n'
                                         'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
        o, r_, org = load_map(Path(td) / 'm.yaml')
        assert (o == occ).all() and r_ == 0.05 and org == (-1.0, -2.0)
        c = check(Path(td) / 'm.yaml', ref_yaml=Path(td) / 'm.yaml')
        assert c['reference']['median_m'] < 0.01 and c['verdict'] == 'PASS', c
    # 11 Dec: --despeck 8 / --stamp: 1-, 3- and 8-cell blobs removed from the PGM (a 9-cell blob and the walls stay),
    # positions reported, idempotent; sha256 file = hashlib of the despecked PGM, sha256sum format
    import hashlib
    with tempfile.TemporaryDirectory() as td:
        sp_occ = occ.copy()
        sp_occ[50, 50] = True                                         # 1 cell
        sp_occ[30, 60:63] = True                                      # 3 cells
        sp_occ[70:72, 80:84] = True                                   # 8 cells
        sp_occ[40:43, 100:103] = True                                 # 9 cells: kept
        img = np.where(sp_occ, 0, 254).astype(np.uint8)
        img[0:3, 0:3] = 128                                           # unknown corner stays unknown
        (Path(td) / 'map_clean.pgm').write_bytes(b'P5\n# CREATOR: test\n140 100\n255\n' + img.tobytes())
        (Path(td) / 'map_clean.yaml').write_text('image: map_clean.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\n'
                                                 'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        c = check(Path(td) / 'map_clean.yaml', despeck=8, stamp=True)
        assert c['specks']['removed'] == 3 and sorted(q['cells'] for q in c['specks']['list']) == [1, 3, 8], c['specks']
        one = [q for q in c['specks']['list'] if q['cells'] == 1][0]
        assert abs(one['x'] - (-1.0 + 50.5 * 0.05)) < 1e-6 and abs(one['y'] - (-2.0 + (99 - 50 + 0.5) * 0.05)) < 1e-6, one
        raw2 = (Path(td) / 'map_clean.pgm').read_bytes()
        hdr = b'P5\n# CREATOR: test\n140 100\n255\n'
        assert raw2.startswith(hdr) and len(raw2) == len(hdr) + 14000
        new_img = np.frombuffer(raw2[len(hdr):], np.uint8).reshape(100, 140)
        changed = new_img != img
        speck = np.zeros_like(sp_occ)
        speck[50, 50] = True
        speck[30, 60:63] = True
        speck[70:72, 80:84] = True
        assert (changed == speck).all() and (new_img[speck] == 254).all()   # only the specks, now free; the rest
        o2 = load_map_full(Path(td) / 'map_clean.yaml')[0]                   # (walls, 9-cell blob, unknown corner)
        assert (o2 == (sp_occ & ~speck)).all()                               # byte-identical
        want = hashlib.sha256(raw2).hexdigest()
        assert (Path(td) / 'map_clean.sha256').read_text() == '%s  map_clean.pgm\n' % want and c['stamp']['sha256'] == want
        assert despeck_file(Path(td) / 'map_clean.yaml', 8) == []      # idempotent
        assert 'specks' not in check(Path(td) / 'map_clean.yaml')        # default: no despeck (unchanged)
    print('PASS: map_checks 11 Dec: --despeck 8 removes 1 / 3 / 8-cell blobs from the PGM (9-cell blob, walls, unknown')
    print('      kept; header kept; positions in map x, y), idempotent; --stamp = sha256 of the despecked PGM.')
    print('PASS: map_checks: skeleton (1-cell walls, thick wall thinned), mean thickness <= 6 cm on a clean box, a wall '
          'drawn twice 15 cm apart flagged, ICP recovers 0.1 m / 3 deg, origin / closure checks, PGM round trip. No ROS.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml', nargs='?')
    ap.add_argument('--traj')
    ap.add_argument('--ref')
    ap.add_argument('--out')
    ap.add_argument('--despeck', type=int, default=0, metavar='N',
                    help='11 Dec: set occupied blobs of <= N cells free in the PGM (in place) before the checks')
    ap.add_argument('--stamp', action='store_true', help='11 Dec: write <pgm stem>.sha256 next to the map')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if not a.map_yaml:
        ap.error('map_yaml or --self-test')
    print(json.dumps(check(a.map_yaml, a.traj, a.ref, a.out, a.despeck, a.stamp), indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
