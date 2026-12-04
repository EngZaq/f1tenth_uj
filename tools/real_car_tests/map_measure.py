#!/usr/bin/env python3
"""Map scale check against tape measurements (Moatasem, 5 Dec; session step 5). Offline, no ROS.

Reads a saved map (.yaml + trinary .pgm, as hall_loop_map.py / map_saver write it), fits the straight walls
(odom_map_compare.fit_lines: RANSAC on the occupied cells, >= --min-len m) and lists:
  walls: id, length, direction, end points (map frame, m)
  lane widths: pairs of facing walls (parallel within 5 deg, 0.5-4 m apart, overlapping >= 1 m) and their distance
  --points x1,y1,x2,y2 (repeatable): the distance between two map points (read off the PNG grid)
and writes <out>/map_measure.png (walls numbered, 1 m grid) + map_measure.json.
Compare with the tape: a lane width taped at a marked spot vs the matching pair; a straight wall taped corner to
corner vs that wall's length. Rule used in the session plan: |map - tape| <= max(0.10 m, 2 % of the tape).

  python3 map_measure.py <map.yaml> [--out DIR] [--min-len 1.0] [--points x1,y1,x2,y2 ...] [--tape NAME=M ...]
  python3 map_measure.py --self-test
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

OCCUPIED_MAX = 100          # trinary PGM: occupied 0, free 254, unknown 205


def load_map(yaml_path):
    import yaml
    import map_render as mr
    y = yaml.safe_load(Path(yaml_path).read_text())
    w, h, pix = mr.read_pgm(Path(yaml_path).parent / y['image'])
    img = np.frombuffer(pix, dtype=np.uint8).reshape(h, w)
    if int(y.get('negate', 0)):
        img = 255 - img
    res, org = float(y['resolution']), [float(v) for v in y['origin']]
    rows, cols = np.nonzero(img <= OCCUPIED_MAX)
    # PGM row 0 = top = the largest y (map_saver flips rows)
    pts = np.column_stack([org[0] + (cols + 0.5) * res, org[1] + (h - 1 - rows + 0.5) * res])
    return img, res, org, pts


def measure(pts, min_len=1.0):
    import odom_map_compare as omc
    lines = omc.fit_lines(pts, max_lines=12, min_len=min_len)
    for ln in lines:                 # extent over ALL occupied cells on the line (fit_lines gives corner cells to the
        rel = pts - ln['p0']         # first wall it finds: a wall meeting another one came out ~0.2 m short)
        s_, o_ = rel @ ln['d'], rel @ ln['n']
        ss = np.sort(s_[np.abs(o_) < 0.06])
        if len(ss) < 2:
            continue
        k0 = int(np.searchsorted(ss, 0.5 * ln['length']))
        k0 = min(max(k0, 0), len(ss) - 1)
        lo, hi = k0, k0
        while lo > 0 and ss[lo] - ss[lo - 1] <= 0.35:
            lo -= 1
        while hi < len(ss) - 1 and ss[hi + 1] - ss[hi] <= 0.35:
            hi += 1
        ln['p0'] = ln['p0'] + ss[lo] * ln['d']
        ln['length'] = float(ss[hi] - ss[lo])
    walls = [dict(id=i, length_m=round(ln['length'], 3),
                  direction_deg=round(math.degrees(math.atan2(ln['d'][1], ln['d'][0])), 1),
                  start=[round(float(v), 3) for v in ln['p0']],
                  end=[round(float(v), 3) for v in ln['p0'] + ln['length'] * ln['d']]) for i, ln in enumerate(lines)]
    lanes = []
    for i, j, sep, ov in omc.parallel_pairs(lines):
        wdt = omc.lane_width(pts, lines, (i, j))
        lanes.append(dict(walls=[i, j], width_m=round(wdt if wdt is not None else sep, 3), overlap_m=round(ov, 2)))
    return lines, walls, lanes


def tape_check(map_m, tape_m):
    tol = max(0.10, 0.02 * tape_m)
    return dict(map_m=round(map_m, 3), tape_m=tape_m, diff_m=round(map_m - tape_m, 3), tol_m=round(tol, 3),
                verdict='OK' if abs(map_m - tape_m) <= tol else 'OUT OF TOLERANCE')


def plot(png, img, res, org, lines, points):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    h, w = img.shape
    ext = [org[0], org[0] + w * res, org[1], org[1] + h * res]
    fig, ax = plt.subplots(figsize=(10, 10 * h / max(w, 1) + 0.5))
    ax.imshow(img, cmap='gray', extent=ext, origin='upper')
    for i, ln in enumerate(lines):
        a, b = ln['p0'], ln['p0'] + ln['length'] * ln['d']
        ax.plot([a[0], b[0]], [a[1], b[1]], '-', lw=2, color='tab:red', alpha=0.7)
        m = 0.5 * (a + b)
        ax.text(m[0], m[1], 'W%d %.2f m' % (i, ln['length']), color='tab:blue', fontsize=8)
    for p in points:
        ax.plot([p[0], p[2]], [p[1], p[3]], 'o-', color='tab:green')
    ax.set_xticks(np.arange(math.floor(ext[0]), ext[1] + 1, 1.0))
    ax.set_yticks(np.arange(math.floor(ext[2]), ext[3] + 1, 1.0))
    ax.grid(alpha=0.4)
    ax.set_xlabel('map x (m)')
    ax.set_ylabel('map y (m)')
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)


def write_map(folder, segs, res=0.05, size=(8.0, 5.0), origin=(-1.0, -1.0)):
    """Synthetic trinary map (self-test): free everywhere, walls = segments ((x0, y0, x1, y1)) drawn as occupied."""
    w, h = int(size[0] / res), int(size[1] / res)
    img = np.full((h, w), 254, dtype=np.uint8)
    for x0, y0, x1, y1 in segs:
        n = int(math.hypot(x1 - x0, y1 - y0) / (res / 3)) + 1
        for t in np.linspace(0, 1, n):
            c = int((x0 + t * (x1 - x0) - origin[0]) / res)
            r = h - 1 - int((y0 + t * (y1 - y0) - origin[1]) / res)
            if 0 <= r < h and 0 <= c < w:
                img[r, c] = 0
    folder = Path(folder)
    (folder / 'm.pgm').write_bytes(b'P5\n%d %d\n255\n' % (w, h) + img.tobytes())
    (folder / 'm.yaml').write_text('image: m.pgm\nmode: trinary\nresolution: %.4f\norigin: [%.4f, %.4f, 0.0]\n'
                                   'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n' % (res, origin[0], origin[1]))
    return folder / 'm.yaml'


def self_test():
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        # a 6 m lane, 1.70 m wide, plus a 2.5 m end wall
        y = write_map(td, [(0.0, 0.0, 6.0, 0.0), (0.0, 1.7, 6.0, 1.7), (6.0, 0.0, 6.0, 2.5)])
        img, res, org, pts = load_map(y)
        lines, walls, lanes = measure(pts)
        L = sorted(w_['length_m'] for w_ in walls)
        assert len(walls) == 3 and abs(L[-1] - 6.0) < 0.06 and abs(L[-2] - 6.0) < 0.06 and abs(L[0] - 2.5) < 0.06, walls
        assert len(lanes) == 1 and abs(lanes[0]['width_m'] - 1.70) < 0.03, lanes
        assert tape_check(lanes[0]['width_m'], 1.70)['verdict'] == 'OK'
        assert tape_check(5.80, 6.0)['verdict'] == 'OUT OF TOLERANCE' and tape_check(5.90, 6.0)['verdict'] == 'OK'
        assert abs(tape_check(5.0, 5.0)['tol_m'] - 0.10) < 1e-9 and abs(tape_check(10.0, 10.0)['tol_m'] - 0.2) < 1e-9
        wall_end = [w_ for w_ in walls if abs(w_['length_m'] - 2.5) < 0.1][0]
        assert abs(abs(wall_end['direction_deg']) - 90) < 2 and abs(wall_end['start'][0] - 6.0) < 0.06, wall_end
        assert min(wall_end['start'][1], wall_end['end'][1]) < 0.06, wall_end      # the corner cells counted
        plot(Path(td) / 'p.png', img, res, org, lines, [(0, 0, 6, 0)])
        assert (Path(td) / 'p.png').stat().st_size > 1000
    print('PASS: synthetic map (6 m lane 1.70 m wide + 2.5 m end wall meeting both): wall lengths within 6 cm (corner '
          'cells counted for every wall), lane width within '
          '3 cm, end wall direction / position, tape rule max(0.10 m, 2 %), PNG written. No ROS.')


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_yaml')
    ap.add_argument('--out')
    ap.add_argument('--min-len', type=float, default=1.0)
    ap.add_argument('--points', action='append', default=[], metavar='x1,y1,x2,y2')
    ap.add_argument('--tape', action='append', default=[], metavar='NAME=M',
                    help='a taped distance, e.g. W3=6.12 (wall 3 length) or L0=1.71 (lane pair 0) or P0=4.0 (points 0)')
    a = ap.parse_args()
    img, res, org, pts = load_map(a.map_yaml)
    lines, walls, lanes = measure(pts, a.min_len)
    pp = [tuple(float(v) for v in p.split(',')) for p in a.points]
    for p in pp:
        if len(p) != 4:
            raise SystemExit('--points needs x1,y1,x2,y2')
    dists = [round(math.hypot(p[2] - p[0], p[3] - p[1]), 3) for p in pp]
    checks = {}
    for t in a.tape:
        name, _, val = t.partition('=')
        kind, idx = name[:1].upper(), int(name[1:])
        m = (walls[idx]['length_m'] if kind == 'W' else lanes[idx]['width_m'] if kind == 'L' else dists[idx])
        checks[name] = tape_check(m, float(val))
    out = Path(a.out).expanduser() if a.out else Path(a.map_yaml).expanduser().parent / 'map_measure'
    out.mkdir(parents=True, exist_ok=True)
    res_ = dict(map=str(a.map_yaml), resolution=res, walls=walls, lanes=lanes, points=dict(zip(a.points, dists)),
                tape=checks)
    (out / 'map_measure.json').write_text(json.dumps(res_, indent=1))
    plot(out / 'map_measure.png', img, res, org, lines, pp)
    print('walls (id: length, direction, start -> end):')
    for w_ in walls:
        print('  W%d: %.2f m, %+.0f deg, %s -> %s' % (w_['id'], w_['length_m'], w_['direction_deg'], w_['start'],
                                                   w_['end']))
    print('lane widths (L#: walls, width, overlap):')
    for k, ln in enumerate(lanes):
        print('  L%d: W%d / W%d, %.2f m (overlap %.1f m)' % (k, ln['walls'][0], ln['walls'][1], ln['width_m'],
                                                            ln['overlap_m']))
    for p, d in zip(a.points, dists):
        print('  points %s: %.3f m' % (p, d))
    for k, c in checks.items():
        print('tape %s: map %.3f m vs tape %.3f m, diff %+.3f (tol %.2f): %s' % (k, c['map_m'], c['tape_m'],
                                                                               c['diff_m'], c['tol_m'], c['verdict']))
    print('-> %s/map_measure.png / .json' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
