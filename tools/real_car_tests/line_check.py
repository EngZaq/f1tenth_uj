#!/usr/bin/env python3
"""line_check.py (22 Dec): judge any race-line csv with race_path's own rules, before it goes on the car.

    python3 tools/real_car_tests/line_check.py <map_clean.yaml> <line.csv> [<line2.csv> ...]

Per line: length, worst point (side, s, % of the full steering lock, race_path.worst_point; the rule is <= 85 %),
minimum wall clearance (race_path.clearance on the despecked map; race_path targets 0.45 m and flags < 0.35 m),
and the planned lap of the car's speed profile (pure_pursuit_driver.speed_profile) at a_lat 1.5 / 2.0 / 2.5,
v_max 3.0, accel 1.5. Read-only; exit 1 when a line breaks the 85 % rule or comes within 0.35 m of a wall.
"""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pure_pursuit_driver as pp  # noqa: E402
import race_path as rp  # noqa: E402

FLAG_M = 0.35
LOCK_PCT = 85.0


def check(gm, csv):
    a = np.genfromtxt(csv, delimiter=',', names=True)
    x, y = a['x'], a['y']       # race_path and the GA export both write uniform 0.05 m closed lines
    yaw, s, kappa = rp.geometry(x, y)
    wb = float(rp.vp.get(rp.vp.load(), 'vehicle.wheelbase_m'))
    wp = rp.worst_point(dict(kappa=kappa, s=s), wb)
    clr = rp.clearance(gm, x, y)
    path = pp.load_path(csv)
    laps = []
    for lat in (1.5, 2.0, 2.5):
        d = pp.validate(dict(a_lat_mps2=lat, a_accel_mps2=1.5))
        v, _ = pp.speed_profile(path, 3.0, d.a_lat_mps2, d.a_accel_mps2, d.a_brake_mps2)
        seg = np.hypot(np.diff(np.append(path['x'], path['x'][0])), np.diff(np.append(path['y'], path['y'][0])))
        laps.append(float(np.sum(seg / np.maximum(0.5 * (v + np.roll(v, -1)), 1e-3))))
    ok = wp['pct_of_lock'] <= LOCK_PCT + 0.05 and clr.min() >= FLAG_M
    print('%s: %.2f m | worst %s s %.2f m %.1f %% of lock (rule <= %.0f %%) | wall clearance min %.3f m (flag < %.2f) | '
          'planned lap a_lat 1.5 / 2.0 / 2.5: %s s | %s' % (
              Path(csv).name, s[-1] + 0.05, wp['side'], wp['s'], wp['pct_of_lock'], LOCK_PCT, clr.min(), FLAG_M,
              ' / '.join('%.2f' % l for l in laps), 'OK' if ok else 'NOT OK'))
    return ok


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    gm, _ = rp.despeck(rp.GridMap(sys.argv[1]), rp.SPECK_CELLS)
    ok = all([check(gm, c) for c in sys.argv[2:]])
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
