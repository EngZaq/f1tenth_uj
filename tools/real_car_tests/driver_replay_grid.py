#!/usr/bin/env python3
"""Reactive-driver parameter grid on recorded runs (Moatasem, 5 Dec; session step 2). Offline, no ROS graph.

Reads each run's bag ONCE, then replays reactive_driver.py's decision logic (the same Driver object as the node) with
every parameter case, and tabulates per case and run, over the counted scans (recorded AUTO_ACTIVE, or teleop moving):
  lost   = scans where the driver would stop (WALLS_LOST in wall mode, NO_GAP in gap mode)
  dead   = scans with DEAD_END (a measured return on every steering candidate)
  far    = scans with a fitted wall further than --far-wall-m at lookahead_m (suspect: hall wall, person, chair)
  both   = share of scans with both walls fitted
  tgt95  = 95th percentile of |lane-centre target y| at lookahead_m (how far off centre the car would be steered)
  mae    = mean |replayed steer - recorded AUTO steer| while the car moved (defaults should give ~0: sanity check)
CANDIDATE = the first case, in the order given, with lost = 0, dead = 0 and far = 0 on every run. List the cases
from the smallest change to the largest; Moatasem approves the candidate before it is used on the car.

  python3 driver_replay_grid.py RUN [RUN ...] [--root DIR] [--out DIR] [--every 2] [--far-wall-m 1.5] [--jobs 3] \\
      --case default --case w085 wall_distance_m=0.85 --case l25_75 lane_width_m=2.5 side_wall_max_angle_deg=75 \\
      --case gap mode=gap
  python3 driver_replay_grid.py --self-test
RUN = a run folder, or a prefix (e.g. 20261203_144421) matched under --root.
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import reactive_driver as RD  # noqa: E402


def resolve(run, root):
    p = Path(run).expanduser()
    if p.is_dir():
        return p
    hits = sorted(d for d in Path(root).expanduser().glob(run + '*') if d.is_dir() and (
        (d / 'bag' / 'metadata.yaml').exists() or (d / 'metadata.yaml').exists()))
    if len(hits) != 1:
        raise SystemExit('run %r: %d matches under %s (%s)' % (run, len(hits), root, ', '.join(h.name for h in hits)))
    return hits[0]


def parse_case(tokens):
    """['name', 'k=v', ...] -> (name, params dict with the DEFAULTS types)."""
    if not tokens or '=' in tokens[0]:
        raise SystemExit('--case needs a name first, then k=v pairs: %r' % tokens)
    params = RD.parse_sets(tokens[1:])
    RD.validate(params)                      # refuse a bad case before reading any bag
    return tokens[0], params


_DATA = {}


def _one(job):
    name, params, run, every, far_wall_m = job
    rows, drv = RD.replay_rows(_DATA[run], params, every, counted_only=True)
    if not rows:
        return name, run, dict(counted=0, source='none', lost=0, dead=0, far=0, both=None, tgt95=None, mae=None)
    s = RD.summarize(rows, drv, run, far_wall_m)
    return name, run, dict(counted=s['moving_scans'], source=s['counted_source'],
                           lost=s['walls_lost_while_moving'], dead=s['dead_end_while_moving'],
                           far=s['far_wall_scans'], both=s['both_walls_share'],
                           tgt95=s['target_abs_y_p50_p95'][1], mae=s['steer_mae_vs_recorded_auto_rad'])


def grid(datasets, cases, every=2, far_wall_m=1.5, jobs=1):
    """datasets: {run: analyze.read_bag dict}; cases: [(name, params)] -> {case: {run: summary subset}}. Only the
    counted scans are replayed. jobs > 1: worker processes (fork; the bags are shared, not copied)."""
    _DATA.clear()
    _DATA.update(datasets)
    work = [(name, params, run, every, far_wall_m) for name, params in cases for run in datasets]
    if jobs > 1:
        import multiprocessing as mp
        with mp.get_context('fork').Pool(jobs) as pool:
            got = pool.map(_one, work, chunksize=1)
    else:
        got = [_one(w) for w in work]
    out = {name: {} for name, _ in cases}
    for name, run, v in got:
        out[name][run] = v
    return out


def pick(res, order):
    for name in order:
        if all(v['lost'] == 0 and v['dead'] == 0 and v['far'] == 0 and v['counted'] > 0 for v in res[name].values()):
            return name
    return None


def table(res, cases, far_wall_m):
    runs = list(next(iter(res.values())))
    short = {r: Path(r).name[:15] for r in runs}
    lines = ['far = fitted wall > %.2f m; cell = lost / dead / far / both / tgt95 / mae (counted scans)' % far_wall_m, '',
             '| case | params | ' + ' | '.join(short[r] for r in runs) + ' | total lost / dead / far |',
             '|---|---|' + '---|' * len(runs) + '---|']
    for name, params in cases:
        cells, tl, td, tf = [], 0, 0, 0
        for r in runs:
            v = res[name][r]
            tl, td, tf = tl + v['lost'], td + v['dead'], tf + v['far']
            cells.append('%d / %d / %d / %s / %s / %s (%d)' % (v['lost'], v['dead'], v['far'], v['both'], v['tgt95'],
                                                               v['mae'], v['counted']))
        lines.append('| %s | %s | %s | %d / %d / %d |' % (
            name, ' '.join('%s=%s' % kv for kv in sorted(params.items())) or 'defaults', ' | '.join(cells), tl, td, tf))
    c = pick(res, [n for n, _ in cases])
    lines += ['', 'CANDIDATE (first case with lost = dead = far = 0 on every run): %s. Moatasem approves before use.'
              % (c or 'NONE')]
    return '\n'.join(lines), c


def synthetic_data(half_widths, n=60, auto=True):
    """Fake read_bag dict: the car driving straight along a corridor whose walls are half_widths[i] each side
    (one segment per entry, 3 m long), with /control/status AUTO_ACTIVE (or /manual/drive at 0.3 m/s)."""
    import math
    from types import SimpleNamespace
    import numpy as np
    segs, x0 = [], 0.0
    for hw in half_widths:
        segs += [(x0, hw, x0 + 3.0, hw), (x0, -hw, x0 + 3.0, -hw)]
        x0 += 3.0
    segs = np.array(segs)
    data = {'/scan': [], '/control/status': [], '/manual/drive': []}
    for i in range(n):
        x, t = 0.5 + i * (x0 - 2.5) / n, i * 0.1
        data['/scan'].append((t, RD.raycast(segs, (x, 0.0, 0.0))))
        if auto:
            data['/control/status'].append((t, SimpleNamespace(data=json.dumps(
                dict(mode='AUTO_ACTIVE', speed_mps=0.3, steer_rad=0.0)))))
        else:
            data['/manual/drive'].append((t, SimpleNamespace(drive=SimpleNamespace(speed=0.3, steering_angle=0.0))))
    assert not math.isnan(x)
    return data


def self_test():
    narrow = synthetic_data([0.85, 0.85])                 # the 3 Dec straight lane (~0.85 m each side)
    wide = synthetic_data([1.3, 1.3])                     # walls beyond the default per-side search 1.1 m
    tele = synthetic_data([0.85, 0.85], auto=False)
    blank = synthetic_data([0.85], n=10)
    blank['/control/status'] = []
    # the replay now counts recorded AUTO_ACTIVE scans (was: teleop only -> 0 on every AUTO run)
    rows, drv = RD.replay_rows(wide, {}, 1)
    s = RD.summarize(rows, drv)
    assert s['counted_source'] == 'auto' and s['moving_scans'] == s['auto_active_scans'] == 60, s
    assert s['walls_lost_while_moving'] == 60 and s['steer_mae_vs_recorded_auto_rad'] is not None, s
    rows, drv = RD.replay_rows(tele, {}, 1)
    s = RD.summarize(rows, drv)
    assert s['counted_source'] == 'teleop' and s['teleop_moving_scans'] == 60 and s['walls_lost_while_moving'] == 0
    assert s['both_walls_share'] == 1.0 and abs(s['wall_left_abs_y_p05_p50_p95_max'][1] - 0.85) < 0.03, s
    rows, drv = RD.replay_rows(blank, {}, 1)
    assert RD.summarize(rows, drv)['moving_scans'] == 0
    cases = [parse_case(['default']), parse_case(['w085', 'wall_distance_m=0.85']),
             parse_case(['l15', 'lane_width_m=1.5', 'wall_distance_m=0.85']),
             parse_case(['l25_75', 'lane_width_m=2.5', 'side_wall_max_angle_deg=75'])]
    for bad in (['k=v'], ['x', 'nosuch=1'], ['x', 'side_wall_max_angle_deg=90'], []):
        try:
            parse_case(bad)
        except (SystemExit, ValueError):
            continue
        raise AssertionError('case %r accepted' % bad)
    res = grid({'narrow': narrow, 'wide': wide}, cases, every=2)
    assert res['default']['narrow']['lost'] == 0 and res['default']['wide']['lost'] == 30, res['default']
    assert res['l15']['wide']['lost'] == 0 and res['l15']['wide']['far'] == 0, res['l15']
    txt, cand = table(res, cases, 1.5)
    assert cand == 'l15' and 'CANDIDATE' in txt and '| default |' in txt, txt
    assert grid({'narrow': narrow, 'wide': wide}, cases, every=2, jobs=2) == res        # parallel = serial
    res2 = grid({'wide': wide}, cases, every=2, far_wall_m=1.2)     # 1.3 m walls now count as "far"
    assert res2['l15']['wide']['far'] == 30 and pick(res2, [n for n, _ in cases]) is None, res2
    print(txt)
    print('PASS: replay counts recorded AUTO_ACTIVE scans (and teleop moving; none without either); WALLS_LOST, far '
          'walls, both-walls share and wall distances per run; grid picks the first case with no lost / dead / far '
          'scan (l15 here), none when the walls count as far; bad cases refused before reading a bag.')


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--root', default='~/f1tenth_hw_evidence/real_car_tests')
    ap.add_argument('--out', default=None)
    ap.add_argument('--every', type=int, default=2, help='use every Nth scan (default 2)')
    ap.add_argument('--far-wall-m', type=float, default=1.5)
    ap.add_argument('--jobs', type=int, default=3, help='worker processes (default 3)')
    ap.add_argument('--case', action='append', nargs='+', required=True, metavar='NAME [K=V ...]')
    a = ap.parse_args()
    import analyze as A
    cases = [parse_case(c) for c in a.case]
    folders = [resolve(r, a.root) for r in a.runs]
    datasets = {}
    for f in folders:
        bag = f / 'bag' if (f / 'bag' / 'metadata.yaml').exists() else f
        print('reading %s ...' % f.name, flush=True)
        datasets[str(f)] = A.read_bag(bag)
    res = grid(datasets, cases, a.every, a.far_wall_m, a.jobs)
    txt, cand = table(res, cases, a.far_wall_m)
    print(txt)
    out = Path(a.out or Path(a.root).expanduser() / 'driver_replay_grid').expanduser()
    out.mkdir(parents=True, exist_ok=True)
    (out / 'grid.md').write_text(txt + '\n')
    (out / 'grid.json').write_text(json.dumps(dict(cases=cases, far_wall_m=a.far_wall_m, every=a.every,
                                                   candidate=cand, results=res), indent=1, default=str))
    print('-> %s/grid.md / grid.json' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
