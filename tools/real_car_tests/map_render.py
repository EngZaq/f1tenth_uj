#!/usr/bin/env python3
"""Map render + live-SLAM checks of a mapping run (2 Dec, Moatasem). Reads a saved map (map_saver .yaml/.pgm) and
the run's bag (/tf); writes a PNG and a JSON into --out only (never into the run / evidence folder).

From the recorded /tf (the LIVE slam_toolbox map -> odom and RF2O odom -> base_link):
- driven path in the map frame (map -> odom o odom -> base_link) drawn on the map, colour = time, start / end marked;
- SLAM correction jumps: map -> odom moving more than 5 cm between samples (hall_loop_map.correction_jumps);
- lap closure at the start mark, per driving segment of the runner (runner_events DRIVE_START .. ZERO_COMMAND,
  segment --segment, default the longest): start = median map pose in the 1 s before its start, end = median pose
  after its stop (until the next segment); distance + heading between them (includes how precisely the car was
  put back on the mark), in the map frame (SLAM) and in the odom frame (RF2O alone).
Map facts: size, known / occupied area.
  map_render.py <run folder> [--map map_live_lc_off.yaml] [--out DIR] [--segment N]
  map_render.py --self-test
Needs the workspace sourced (bag message types). The bag reader decompresses next to the bag: run it on a COPY of
the run folder (evidence folders are never edited).
"""
import argparse
import bisect
import csv
import json
import math
import os
import statistics
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import hall_loop_map as hlm  # noqa: E402


def read_pgm(path):
    """Binary PGM (P5, maxval 255) -> (width, height, bytes); comments allowed."""
    raw = Path(path).read_bytes()
    tokens, i = [], 0
    while len(tokens) < 4:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while raw[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        tokens.append(raw[i:j])
        i = j
    if tokens[0] != b'P5' or int(tokens[3]) != 255:
        raise ValueError('%s: only binary PGM with maxval 255' % path)
    w, h = int(tokens[1]), int(tokens[2])
    data = raw[i + 1:i + 1 + w * h]
    if len(data) != w * h:
        raise ValueError('%s: %d pixels, expected %d' % (path, len(data), w * h))
    return w, h, data


def map_stats(w, h, data, res):
    """map_saver trinary: 0 occupied, 254 free, 205 unknown -> areas in m^2."""
    occ = sum(1 for v in data if v < 50)
    free = sum(1 for v in data if v > 250)
    return dict(width=w, height=h, resolution=res, size_m=(w * res, h * res), occupied_m2=occ * res * res,
                free_m2=free * res * res, known_m2=(occ + free) * res * res)


def compose(a, b):
    """Pose a (x, y, yaw) o pose b -> pose."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], hlm.wrap(a[2] + b[2]))


def at_or_before(track, t):
    """Latest sample of [(t, x, y, yaw)] at or before t (else the first) -> (x, y, yaw)."""
    i = bisect.bisect_right([p[0] for p in track], t) - 1
    return track[max(i, 0)][1:]


def map_track(odom, corr):
    """odom [(t, x, y, yaw)] (odom -> base_link) + corr [(t, x, y, yaw)] (map -> odom) -> map-frame track."""
    if not corr:
        return []
    ts = [p[0] for p in corr]
    out = []
    for t, x, y, yaw in odom:
        i = max(bisect.bisect_right(ts, t) - 1, 0)
        out.append((t,) + compose(corr[i][1:], (x, y, yaw)))
    return out


def segments(events_csv):
    """runner_events.csv -> [(t_start, t_zero)] wall times of DRIVE_START .. next ZERO_COMMAND."""
    out, start = [], None
    with open(events_csv) as fp:
        for row in csv.reader(fp):
            if len(row) < 5:
                continue
            if row[4] == 'DRIVE_START':
                start = float(row[0])
            elif row[4] == 'ZERO_COMMAND' and start is not None:
                out.append((start, float(row[0])))
                start = None
    return out


def segment_closure(track, segs, k, pad=hlm.STILL_PAD_S):
    """Closure of segment k: start pose = median in the 1 s before its start, end pose = median from its stop
    (+1 s settle) to the next segment's start (or the track end)."""
    if not track or not segs:
        return None
    ts, te = segs[k]
    t_next = segs[k + 1][0] if k + 1 < len(segs) else track[-1][0]
    p0 = hlm.median_pose(track, ts - 1.0 - pad, ts - pad)
    p1 = hlm.median_pose(track, te + 1.0, t_next - pad)
    if p0 is None or p1 is None:
        return None
    return dict(start=[round(v, 4) for v in p0[:3]], end=[round(v, 4) for v in p1[:3]],
                distance_m=math.hypot(p1[0] - p0[0], p1[1] - p0[1]),
                heading_deg=math.degrees(hlm.wrap(p1[2] - p0[2])), n_start=p0[3], n_end=p1[3])


def tf_tracks(data, map_frame='map', odom_frame='odom', base='base_link'):
    odom, corr = [], []
    for t, msg in data.get('/tf', []):
        for tr in msg.transforms:
            p, q = tr.transform.translation, tr.transform.rotation
            pose = (t, p.x, p.y, hlm.yaw_of(q))
            if tr.header.frame_id == odom_frame and tr.child_frame_id == base:
                odom.append(pose)
            elif tr.header.frame_id == map_frame and tr.child_frame_id == odom_frame:
                corr.append(pose)
    return sorted(odom), sorted(corr)


def render(png, w, h, data, res, origin, track, segs, jumps, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    img = np.frombuffer(data, dtype=np.uint8).reshape(h, w)
    ext = (origin[0], origin[0] + w * res, origin[1], origin[1] + h * res)
    fig, ax = plt.subplots(figsize=(max(6.0, w / 40.0), max(4.0, h / 40.0)), dpi=110)
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=ext, origin='upper', interpolation='nearest')
    if track:
        t0 = track[0][0]
        xs, ys, cs = [p[1] for p in track], [p[2] for p in track], [p[0] - t0 for p in track]
        sc = ax.scatter(xs, ys, c=cs, s=2, cmap='viridis', zorder=3)
        fig.colorbar(sc, ax=ax, fraction=0.03, pad=0.01, label='time since bag start (s)')
        for k, (ts, te) in enumerate(segs):
            p0, p1 = at_or_before(track, ts), at_or_before(track, te)
            ax.plot(p0[0], p0[1], 'o', ms=7, mfc='none', mec='tab:green', mew=2, zorder=4)
            ax.plot(p1[0], p1[1], 's', ms=7, mfc='none', mec='tab:red', mew=2, zorder=4)
            ax.annotate('S%d' % k, (p0[0], p0[1]), xytext=(4, 4), textcoords='offset points', color='tab:green')
            ax.annotate('E%d' % k, (p1[0], p1[1]), xytext=(4, -10), textcoords='offset points', color='tab:red')
            ax.arrow(p0[0], p0[1], 0.3 * math.cos(p0[2]), 0.3 * math.sin(p0[2]), width=0.02, color='tab:green',
                     zorder=4)
        for tj, step in jumps:
            pj = at_or_before(track, tj)
            ax.plot(pj[0], pj[1], 'x', ms=9, mew=2, color='tab:orange', zorder=5)
    x0, y0 = ext[0] + 0.3, ext[2] + 0.3
    ax.plot([x0, x0 + 1.0], [y0, y0], '-', lw=3, color='tab:blue')
    ax.text(x0, y0 + 0.12, '1 m', color='tab:blue')
    ax.set_aspect('equal')
    ax.set_xlabel('map x (m)')
    ax.set_ylabel('map y (m)')
    ax.set_title(title, fontsize=9)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(png)
    plt.close(fig)


def render_panels(png, panels, suptitle=''):
    """Several maps side by side (2 Dec, map rebuild comparison). panels = [dict(title, yaml = map yaml path,
    track = [(t, x, y, yaw)] in that map's frame, closure = hall_loop_map closure dict or None)]. Start (green o)
    and end (red s) still poses of the closure are marked; path coloured by time; 1 m scale bar."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    import yaml
    cols = 3 if len(panels) > 4 else 2 if len(panels) > 1 else 1
    rows = (len(panels) + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(6.2 * cols, 4.6 * rows), dpi=100, squeeze=False)
    for ax in axes.flat[len(panels):]:
        ax.axis('off')
    for ax, pn in zip(axes.flat, panels):
        my = yaml.safe_load(Path(pn['yaml']).read_text())
        w, h, pix = read_pgm(Path(pn['yaml']).parent / my['image'])
        res, origin = float(my['resolution']), [float(v) for v in my['origin']]
        img = np.frombuffer(pix, dtype=np.uint8).reshape(h, w)
        ext = (origin[0], origin[0] + w * res, origin[1], origin[1] + h * res)
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=ext, origin='upper', interpolation='nearest')
        tr = pn.get('track') or []
        if tr:
            t0 = tr[0][0]
            ax.scatter([p[1] for p in tr], [p[2] for p in tr], c=[p[0] - t0 for p in tr], s=1.5, cmap='viridis',
                       zorder=3)
        c = pn.get('closure')
        if c:
            (x0, y0, a0), (x1, y1, _) = c['start'], c['end']
            ax.plot(x0, y0, 'o', ms=8, mfc='none', mec='tab:green', mew=2, zorder=4)
            ax.arrow(x0, y0, 0.4 * math.cos(a0), 0.4 * math.sin(a0), width=0.03, color='tab:green', zorder=4)
            ax.plot(x1, y1, 's', ms=8, mfc='none', mec='tab:red', mew=2, zorder=4)
        bx, by = ext[0] + 0.3, ext[2] + 0.3
        ax.plot([bx, bx + 1.0], [by, by], '-', lw=3, color='tab:blue')
        ax.text(bx, by + 0.15, '1 m', color='tab:blue', fontsize=8)
        ax.set_aspect('equal')
        ax.set_title(pn['title'], fontsize=9)
        ax.tick_params(labelsize=7)
        ax.grid(alpha=0.2)
    if suptitle:
        fig.suptitle(suptitle, fontsize=10)
    fig.tight_layout()
    fig.savefig(png)
    plt.close(fig)


def self_test():
    import tempfile
    a = compose((1.0, 2.0, math.pi / 2), (1.0, 0.0, 0.0))
    assert abs(a[0] - 1.0) < 1e-12 and abs(a[1] - 3.0) < 1e-12 and abs(a[2] - math.pi / 2) < 1e-12, a
    odom = [(t * 0.1, t * 0.1, 0.0, 0.0) for t in range(11)]
    corr = [(0.0, 0.0, 0.0, 0.0), (0.55, 0.0, 0.5, 0.0)]
    mt = map_track(odom, corr)
    assert mt[5][1:3] == (0.5, 0.0) and abs(mt[6][2] - 0.5) < 1e-12, mt[5:7]       # correction from t 0.55 on
    assert at_or_before(odom, 0.25) == (0.2, 0.0, 0.0) and at_or_before(odom, -1.0) == (0.0, 0.0, 0.0)
    # closure: still at (0, 0) before 2.0, moves, still at (0.1, 0.05, 5 deg) after 6.0
    tr = [(t * 0.05, 0.0, 0.0, 0.0) for t in range(40)] + [(2.0 + t * 0.05, 1.0, 1.0, 1.0) for t in range(80)] + \
         [(6.0 + t * 0.05, 0.1, 0.05, math.radians(5)) for t in range(60)]
    c = segment_closure(tr, [(2.0, 6.0)], 0)
    assert abs(c['distance_m'] - math.hypot(0.1, 0.05)) < 1e-9 and abs(c['heading_deg'] - 5.0) < 1e-9, c
    assert segment_closure([], [(0, 1)], 0) is None
    with tempfile.TemporaryDirectory() as td:
        f = Path(td) / 'e.csv'
        f.write_text('wall,mono,rep,state,event,detail\n1.0,0,0,X,DRIVE_START,a\n2.0,0,0,X,ZERO_COMMAND,b\n'
                     '3.0,0,1,X,DRIVE_START,c\n9.0,0,1,X,ZERO_COMMAND,d\n')
        assert segments(f) == [(1.0, 2.0), (3.0, 9.0)]
        g = Path(td) / 'm.pgm'
        g.write_bytes(b'P5\n# c\n3 2\n255\n' + bytes([0, 254, 205, 254, 254, 0]))
        w, h, d = read_pgm(g)
        assert (w, h, d) == (3, 2, bytes([0, 254, 205, 254, 254, 0]))
        s = map_stats(w, h, d, 0.05)
        assert abs(s['occupied_m2'] - 2 * 0.0025) < 1e-12 and abs(s['known_m2'] - 5 * 0.0025) < 1e-12, s
    print('PASS: pose compose, map track (correction applied from its time), closure per segment, runner')
    print('      segments, PGM read (comment) and map areas. No ROS imported.')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('folder', nargs='?')
    ap.add_argument('--map', default='map_live_lc_off.yaml', help='map yaml in the run folder (default %(default)s)')
    ap.add_argument('--out', help='output folder (default <folder>/../map_render_<run>)')
    ap.add_argument('--segment', type=int, help='runner segment for the lap closure (default: the longest)')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return
    import yaml
    import analyze
    run = Path(args.folder).resolve()
    out = Path(args.out) if args.out else run.parent / ('map_render_' + run.name[:15])
    out.mkdir(parents=True, exist_ok=True)
    my = yaml.safe_load((run / args.map).read_text())
    w, h, pix = read_pgm(run / my['image'])
    res, origin = float(my['resolution']), [float(v) for v in my['origin']]
    data = analyze.read_bag(run / 'bag')
    odom, corr = tf_tracks(data)
    track = map_track(odom, corr)
    segs = segments(run / 'runner_events.csv')
    k = args.segment if args.segment is not None else max(range(len(segs)), key=lambda i: segs[i][1] - segs[i][0])
    jumps = hlm.correction_jumps(corr)
    lap_map, lap_odom = segment_closure(track, segs, k), segment_closure(odom, segs, k)
    sel = [p for p in odom if segs[k][0] - 0.5 <= p[0] <= segs[k][1] + 0.5]
    pstats = hlm.path_stats(sel, None)
    corr_d = [math.hypot(p[1] - corr[0][1], p[2] - corr[0][2]) for p in corr] if corr else []
    summary = dict(run=run.name, map=my['image'], map_stats=map_stats(w, h, pix, res), origin=origin,
                   segments=[dict(start=a, stop=b, duration_s=round(b - a, 2)) for a, b in segs], lap_segment=k,
                   lap_path=pstats, lap_closure_map=lap_map, lap_closure_odom_rf2o=lap_odom,
                   tf_samples=dict(odom=len(odom), map_odom=len(corr)),
                   correction=dict(max_from_start_m=max(corr_d) if corr_d else None,
                                   final_yaw_deg=math.degrees(corr[-1][3]) if corr else None,
                                   jumps_over_5cm=[dict(t=round(t - odom[0][0], 2), step_m=round(s, 3))
                                                   for t, s in jumps]))
    (out / 'map_render.json').write_text(json.dumps(summary, indent=2))
    title = '%s  %s  (%dx%d @ %.2f m)  lap S%d: closure %s  jumps>5cm: %d' % (
        run.name[:15], my['image'], w, h, res, k,
        '%.2f m / %+.1f deg' % (lap_map['distance_m'], lap_map['heading_deg']) if lap_map else 'n/a', len(jumps))
    render(out / 'map_render.png', w, h, pix, res, origin, track, segs, jumps, title)
    print(json.dumps(summary, indent=2))
    print('wrote %s/map_render.png and map_render.json' % out)


if __name__ == '__main__':
    main()
