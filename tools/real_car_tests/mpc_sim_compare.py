#!/usr/bin/env python3
"""mpc_sim_compare.py (21 Dec): predicted XTE of PP vs the MPC on a race line, before driving it.

Uses this folder's pure_pursuit_driver.simulate() (kinematic bicycle, the driver's own Tracker, PP or MPC, pose noise),
which on the 20 Dec line reproduced the car's PP-1, MPC-2 and MPC-2b runs (see the 20 Dec comment above the MPC
defaults in pure_pursuit_driver.py). Two steering chains are run, the two fits from the 20 Dec bags: 0.20 s dead +
0.08 s lag and 0.10 s dead + 0.12 s lag. Race lookahead 0.8 / 2.2 as session.sh race.

    python3 tools/real_car_tests/mpc_sim_compare.py <path.csv> [--speeds 1.0,1.5p,2.0p] [--mpc-args "mpc_r_du=30"]

Speeds: '1.0' = constant speed (session.sh race 1.0), '1.5p' = speed profile with v_max 1.5 (race 1.5 --profile).
Prints XTE RMS / max (m) from lap 2 on, for PP and for the MPC with the driver's defaults (plus --mpc-args).
LIMIT: no tyre grip in this model; above ~1.5 m/s the car's real grip is not in these numbers. No ROS needed.
"""
import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pure_pursuit_driver as pp  # noqa: E402

CHAINS = ((0.20, 0.08), (0.10, 0.12))


def run(path, v, profile, prm, late, tau, seed=0):
    q = dict(speed_mps=v, lookahead_gain_s=0.8, lookahead_max_m=2.2, max_xte_m=0.6, max_heading_err_deg=60.0)
    if profile:
        q.update(speed_profile=True, v_max_mps=v)
    q.update(prm)
    o, _ = pp.simulate(path, q, 0.26, T=300.0, laps=3.0, steer_delay_s=late, steer_tau_s=tau, steer_offset=0.005,
                       noise=(0.015, 0.3, 0.3), seed=seed)
    m = pp.metrics(o, dict(pp.DEFAULTS, **{k: x for k, x in q.items() if k in pp.DEFAULTS}), settle_m=path['length'])
    done = o['s'][-1] >= 2.99 * path['length']
    return done, m['xte_rms'], m['xte_max']


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('path_csv')
    ap.add_argument('--speeds', default='1.0,1.5p,2.0p')
    ap.add_argument('--mpc-args', default='', help='extra MPC parameters, e.g. "mpc_r_du=30,mpc_delay_s=0.10"')
    a = ap.parse_args()
    path = pp.load_path(a.path_csv)
    mpc = dict(controller='mpc')
    for kv in filter(None, a.mpc_args.split(',')):
        k, v = kv.split('=')
        mpc[k.strip()] = float(v)
    d = pp.validate({k: v for k, v in mpc.items() if k != 'controller'})
    print('line %s: %.1f m, %d points; MPC delay %.2f s, tau %.2f s, r_du %.0f; XTE RMS / max m from lap 2'
          % (a.path_csv, path['length'], len(path['x']), d.mpc_delay_s, d.mpc_tau_s, d.mpc_r_du))
    for sp in a.speeds.split(','):
        prof = sp.endswith('p')
        v = float(sp.rstrip('p'))
        cells = []
        for late, tau in CHAINS:
            r_pp = run(path, v, prof, {}, late, tau)
            r_mpc = run(path, v, prof, mpc, late, tau)
            f = lambda r: '%s%.3f / %.3f' % ('' if r[0] else 'DNF ', r[1], r[2])
            cells.append('chain %.2f+%.2f: PP %s | MPC %s' % (late, tau, f(r_pp), f(r_mpc)))
        print('%-5s %s  ||  %s' % (sp, 'profile' if prof else 'const  ', '  ||  '.join(cells)), flush=True)


if __name__ == '__main__':
    main()
