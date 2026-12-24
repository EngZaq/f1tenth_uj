#!/usr/bin/env python3
"""AI project, simulation: a neural network steers (ann_steer.py) and a fuzzy system sets the speed (fuzzy_speed.py),
against the MPC and a fixed speed plan. numpy only, under a minute.

  python3 sim_ann_fuzzy.py                         # the 22 Dec GA line, 6 conditions, 5 runs of 3 laps each
  python3 sim_ann_fuzzy.py --line <path.csv> --seeds 3 --csv out.csv
"""
import argparse
import csv
import os
import sys
import time
from multiprocessing import Pool
from pathlib import Path

for _k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_k, '1')
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pure_pursuit_driver as ppd  # noqa: E402
import steer_nn  # noqa: E402

WB = 0.26
SYSTEMS = {                       # name: (steering, speed); base a_lat 2.5 m/s^2, max 3 m/s, in all of them
    'MPC + fixed speed': ('mpc', 'off'),
    'MPC + fuzzy speed': ('mpc', 'on'),
    'ANN + fixed speed': ('ann', 'off'),
    'ANN + fuzzy speed': ('ann', 'on'),
}
CONDITIONS = {                    # name: (car model, pose noise, AMCL std)
    'normal (learned car)': ('nn', (0.015, 0.3, 0.3), None),
    'normal (hand-fitted car)': ('hand', (0.015, 0.3, 0.3), None),
    'slippery floor (grip 3.0)': ('slip', (0.015, 0.3, 0.3), None),
    'poor localisation': ('nn', (0.045, 0.9, 0.3), (0.15, 4.0)),
    'steering 0.03 rad off': ('offset', (0.015, 0.3, 0.3), None),
    'start 0.25 m, 15 deg off': ('start', (0.015, 0.3, 0.3), None),
}


def race(a):
    line, system, cond, seed, laps, trace = a
    steer, speed = SYSTEMS[system]
    car, noise, amcl = CONDITIONS[cond]
    path = ppd.load_path(line)
    q = dict(controller=steer, fuzzy_speed=speed, speed_mps=3.0, accel_mps2=1.5, speed_profile=True, v_max_mps=3.0,
             a_lat_mps2=2.5, a_accel_mps2=1.5, max_xte_m=0.6, max_heading_err_deg=45.0, mpc_steer_gain=1.15,
             lookahead_gain_s=0.8, lookahead_max_m=2.2)
    fitted = steer_nn.PhysPlant.FITTED_20261223
    kw = {'nn': lambda: dict(plant=steer_nn.NNPlant(wheelbase=WB)),
          'hand': lambda: dict(steer_delay_s=0.18, steer_tau_s=0.12, steer_gain=1.15),
          'slip': lambda: dict(plant=steer_nn.PhysPlant(**dict(fitted, grip_mps2=3.0))),
          'offset': lambda: dict(plant=steer_nn.PhysPlant(**dict(fitted, offset_rad=0.03))),
          'start': lambda: dict(plant=steer_nn.NNPlant(wheelbase=WB), start=(0.0, 0.25, 15.0))}[car]()
    o, _ = ppd.simulate(path, q, WB, laps=laps, noise=noise, amcl_std=amcl, seed=seed, **kw)
    L = path['length']
    m = o['s'] >= 0.3 * L
    e = np.abs(o['xte_true'][m])
    ay = (np.abs(o['v'] ** 2 * np.tan(o['delta'])) / WB)[m]
    lt = [float(o['t'][np.nonzero(o['s'] >= n * L)[0][0]]) for n in range(1, int(laps) + 1) if np.any(o['s'] >= n * L)]
    r = dict(condition=cond, system=system, seed=seed, finished=bool(o['s'][-1] >= (laps - 0.01) * L),
             lap_s=float(np.mean(np.diff(lt))) if len(lt) > 1 else float('nan'),
             rms_m=float(np.sqrt(np.mean(e ** 2))), max_m=float(e.max()), a_lat_p995=float(np.percentile(ay, 99.5)),
             steer_rate=float(np.mean(np.abs(np.diff(o['cmd_steer'][m]))) / 0.05))
    if trace:
        r['trace'] = {k: o[k] for k in ('t', 'x', 'y', 'v', 's', 'xte_true', 'cmd_steer')}
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--line', default=str(HERE / 'testdata/path_20261222_ga.csv'))
    ap.add_argument('--seeds', type=int, default=5)
    ap.add_argument('--laps', type=float, default=3.0)
    ap.add_argument('--csv', default='')
    a = ap.parse_args()
    t0 = time.time()
    jobs = [(a.line, s, c, k, a.laps, False) for c in CONDITIONS for s in SYSTEMS for k in range(a.seeds)]
    with Pool() as pool:
        rows = pool.map(race, jobs, chunksize=2)
    print('%s: %d runs of %g laps (%.0f s)' % (Path(a.line).name, len(rows), a.laps, time.time() - t0))
    for c in CONDITIONS:
        print('\n%-28s %9s %9s %10s %10s %12s' % (c, 'finished', 'lap (s)', 'RMS (m)', 'max (m)', 'worst (m)'))
        for s in SYSTEMS:
            g = [r for r in rows if r['condition'] == c and r['system'] == s]
            f = [np.mean([r[k] for r in g]) for k in ('lap_s', 'rms_m', 'max_m')]
            print('  %-26s %6d/%-2d %9.2f %10.3f %10.3f %12.3f' % (s, sum(r['finished'] for r in g), len(g), *f,
                                                                    max(r['max_m'] for r in g)))
    if a.csv:
        with open(a.csv, 'w', newline='') as fh:
            w = csv.DictWriter(fh, list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == '__main__':
    main()
