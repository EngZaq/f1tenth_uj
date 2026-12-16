#!/usr/bin/env python3
"""pp_closed_loop_sim.py (17 Dec, item T): closed-loop Pure Pursuit on a saved race line with the real PP code
(pure_pursuit_driver.Tracker, every parameter as on the car) and the measured car:
  - PP ticks at publish_hz on the pose of pose_lag_s ago (AMCL x EKF odometry TF, ~20-30 ms old on the car) and the
    measured speed (VESC odometry, speed_lag_s old); mux AUTO_ACTIVE from t = 0 (the PP's own accel ramp applies);
  - steering: the PP command reaches the servo DRIVE_TO_SERVO_S (52 ms: /exploration/drive -> servo command,
    steer_delay.py --stages, 16 Dec), servo -> wheel angle = first-order lag SERVO_TAU_S (0.24 s) with dead time
    SERVO_TD_S (0.00) (yaw-rate fit of the same tool);
  - speed: the commanded speed with a dead time + first-order lag fitted on the validation run's own
    /exploration/drive speed vs /odom_vesc_observe (printed);
  - kinematic bicycle on the rear axle (wheelbase vehicle_params), Euler at DT_S.
XTE = the PP's own cross-track error at each tick (as the car's /pure_pursuit/status), over ticks that are
AUTO_ACTIVE and moving (|v| > 0.1), like the run's number.

  pp_closed_loop_sim.py --validate RUN_FOLDER [--path CSV]   T2: same start, parameters and duration as the run;
                                                               PASS if the sim XTE RMS is within 0.11 +/- 0.03 m
  pp_closed_loop_sim.py --sweep --path CSV [--out DIR]       T3: lookahead gain / max, steer_delay_s, publish_hz,
                                                               a_lat at v_max 2.0 / 2.5 / 3.0 (profile); 2 laps
  pp_closed_loop_sim.py --self-test
Nothing here changes a default: the sweep only reports.
"""
import argparse
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params as vp  # noqa: E402
import pure_pursuit_driver as ppd  # noqa: E402

DRIVE_TO_SERVO_S = 0.052     # 16 Dec steer_delay --stages: /exploration/drive -> /sensors/servo_position_command
SERVO_TD_S = 0.00            # servo command -> yaw rate: dead time
SERVO_TAU_S = 0.24           # ... first-order time constant
DT_S = 0.002
POSE_LAG_S = 0.025           # pose age at the PP tick (EKF TF 50 Hz + composition; 183038 status pose_age_s ~0.02-0.03)
SPEED_LAG_S = 0.02           # VESC odometry age
XTE_TARGET = (0.11, 0.03)    # T2: 183038 XTE RMS 0.11 +/- 0.03 m
MOVING = 0.1


def fit_speed_model(drv, vel, t0, t1):
    """commanded speed (drv: t, speed, steer) -> measured (vel: t, v): dead time d + first-order tau, grid search on
    [t0, t1] -> (d, tau, rms)"""
    tt = np.arange(t0, t1, 0.01)
    meas = np.interp(tt, vel[:, 0], vel[:, 1])
    best = None
    for d in np.arange(0.0, 0.31, 0.02):
        cmd = np.interp(tt - d, drv[:, 0], drv[:, 1])
        for tau in np.arange(0.05, 1.01, 0.05):
            a = 0.01 / tau
            v = np.empty_like(cmd)
            v[0] = meas[0]
            for i in range(1, len(cmd)):
                v[i] = v[i - 1] + a * (cmd[i - 1] - v[i - 1])
            e = float(np.sqrt(np.mean((v - meas) ** 2)))
            if best is None or e < best[2]:
                best = (round(float(d), 3), round(float(tau), 3), e)
    return best


def simulate(path, params, start, T, wheelbase, speed_model=(0.1, 0.3), pose_lag=POSE_LAG_S, speed_lag=SPEED_LAG_S,
             drive_to_servo=DRIVE_TO_SERVO_S, servo_tau=SERVO_TAU_S, servo_td=SERVO_TD_S, dt=DT_S, active_from=0.0):
    """-> dict(t, xte, v, steer_cmd, steer_wheel, publish, x, y, idx) per PP tick + lap info"""
    tr = ppd.Tracker(path, params, wheelbase=wheelbase)
    hz = tr.p.publish_hz
    x, y, th = start
    v, dw = 0.0, 0.0
    hist = []                                  # (t, x, y, th, v) for the pose / speed lags
    cmd_q = []                                 # (t_effective, speed, steer)
    servo, v_cmd_now = 0.0, 0.0
    sd, stau = speed_model
    v_q = []                                   # speed command delayed by sd
    n_tick, next_tick = 0, 0.0
    out = dict(t=[], xte=[], v=[], steer_cmd=[], steer_wheel=[], publish=[], x=[], y=[], idx=[], reason=[])
    t = 0.0
    lag_steps_pose, lag_steps_v = int(round(pose_lag / dt)), int(round(speed_lag / dt))
    v_cmd_eff = 0.0
    while t < T:
        hist.append((t, x, y, th, v))
        if t + 1e-12 >= next_tick:
            k = max(0, len(hist) - 1 - lag_steps_pose)
            kv = max(0, len(hist) - 1 - lag_steps_v)
            pose = hist[k][1:4]
            r = tr.step(pose, hist[kv][4], t, pose_age=pose_lag, mux_mode='AUTO_ACTIVE' if t >= active_from else 'STOP')
            if r['publish']:
                cmd_q.append((t + drive_to_servo + servo_td, r["steer"]))
                v_q.append((t + sd, r['speed']))
            else:                                # not published: the mux's command TTL stops the car
                v_q.append((t + sd, 0.0))
            out['t'].append(t)
            out['xte'].append(r.get('xte', float('nan')))
            out['v'].append(v)
            out['steer_cmd'].append(r['steer'])
            out['steer_wheel'].append(dw)
            out['publish'].append(bool(r['publish']))
            out['x'].append(x)
            out['y'].append(y)
            out['idx'].append(r.get('idx', -1))
            out['reason'].append(r['reason'])
            n_tick += 1
            next_tick = n_tick / hz
        while cmd_q and cmd_q[0][0] <= t + 1e-12:
            servo = cmd_q.pop(0)[1]
        while v_q and v_q[0][0] <= t + 1e-12:
            v_cmd_eff = v_q.pop(0)[1]
        # servo -> wheel: first-order lag (dead time servo_td handled by the queue time when > 0)
        dw += (servo - dw) * dt / servo_tau
        v += (v_cmd_eff - v) * dt / stau
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th = ppd.wrap(th + v * math.tan(dw) / wheelbase * dt)
        t += dt
    for k in out:
        out[k] = np.array(out[k]) if k != 'reason' else out[k]
    return out


def metrics(o, path, active_from=0.0):
    m = (o['t'] >= active_from) & (np.abs(o['v']) > MOVING) & np.isfinite(o['xte'])
    e = o['xte'][m]
    idx = o['idx']
    wraps = np.nonzero(np.diff(idx) < -path['n'] // 2)[0]
    laps = [round(float(o['t'][wraps[i + 1]] - o['t'][wraps[i]]), 2) for i in range(len(wraps) - 1)]
    clamp = float(np.mean(np.isclose(np.abs(o['steer_cmd'][m]), 0.349) | np.isclose(np.abs(o['steer_cmd'][m]), 0.315)))
    res = dict(xte_rms=round(float(np.sqrt(np.mean(e ** 2))), 4) if e.size else None,
               xte_max=round(float(np.abs(e).max()), 3) if e.size else None,
               stops=int(np.sum(~o['publish'][o['t'] >= active_from])), laps_s=laps,
               clamp_share=round(clamp, 3), v_max=round(float(o['v'].max()), 2))
    wl = path.get('wall_left')
    if wl is not None:   # room to the walls along the normal at the nearest point, minus the car half width + margin
        ii = np.clip(idx[m], 0, path['n'] - 1)
        room = np.where(e > 0, wl[ii] - e, path['wall_right'][ii] + e) - (0.0985 + 0.08)
        res['wall_room_min_m'] = round(float(room.min()), 3)
    return res


def load_path_walls(csv_path):
    import csv
    p = ppd.load_path(csv_path)
    with open(csv_path) as f:
        rows = list(csv.DictReader(f))
    if rows and 'wall_left_m' in rows[0]:
        p['wall_left'] = np.array([float(r['wall_left_m']) for r in rows])
        p['wall_right'] = np.array([float(r['wall_right_m']) for r in rows])
    return p


def validate_run(folder, path_csv=None, evidence=None):
    import analyze
    folder = Path(folder)
    info = json.loads((folder / 'run_info.json').read_text())
    dp = {k: v for k, v in info['driver_params'].items() if k in ppd.DEFAULTS}
    ev = evidence or str(Path.home() / 'Data/real_car_evidence')
    path_csv = path_csv or dp['path_csv'].replace('/home/ftenth/f1tenth_hw_evidence', ev)
    path = load_path_walls(path_csv)
    wb = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    d = analyze.read_bag(str(folder / 'bag'))
    st = [(t, json.loads(m.data)) for t, m in d.get('/pure_pursuit/status', [])]
    st = [(t, s) for t, s in st if 'xte' in s]
    act = [(t, s) for t, s in st if s.get('active')]
    t_act0, t_act1 = act[0][0], act[-1][0]
    real = np.array([(t, s['xte'], s['v_meas']) for t, s in act])
    mv = np.abs(real[:, 2]) > MOVING
    run_rms = float(np.sqrt(np.mean(real[mv, 1] ** 2)))
    drv = np.array([(t, m.drive.speed, m.drive.steering_angle) for t, m in d.get('/exploration/drive', [])])
    vel = np.array([(t, m.twist.twist.linear.x) for t, m in d.get('/odom_vesc_observe', [])])
    sm = fit_speed_model(drv, vel, t_act0, t_act1)
    s0 = act[0][1]
    k0 = int(s0['idx'])
    nx, ny = -math.sin(path['yaw'][k0]), math.cos(path['yaw'][k0])
    start = (path['x'][k0] + s0['xte'] * nx, path['y'][k0] + s0['xte'] * ny, ppd.wrap(path['yaw'][k0] + s0['heading_err']))
    o = simulate(path, dp, start, t_act1 - t_act0, wb, speed_model=sm[:2])
    sim = metrics(o, path)
    wraps = np.nonzero(np.diff([s['idx'] for _, s in act]) < -path['n'] // 2)[0]
    tt = np.array([t for t, _ in act])
    run_laps = [round(float(tt[wraps[i + 1]] - tt[wraps[i]]), 2) for i in range(len(wraps) - 1)]
    ok = abs(sim['xte_rms'] - XTE_TARGET[0]) <= XTE_TARGET[1]
    return dict(run_folder=folder.name, path=path_csv, params={k: dp[k] for k in ('speed_mps', 'speed_profile', 'v_max_mps',
                                                                            'a_lat_mps2', 'lookahead_gain_s',
                                                                            'lookahead_max_m', 'publish_hz',
                                                                            'steer_delay_s')},
                speed_model=dict(dead_time_s=sm[0], tau_s=sm[1], rms_mps=round(sm[2], 3)),
                run=dict(xte_rms=round(run_rms, 4), xte_max=round(float(np.abs(real[mv, 1]).max()), 3),
                         ticks_moving=int(mv.sum()), laps_s=run_laps, duration_s=round(t_act1 - t_act0, 1)),
                sim=sim, target=XTE_TARGET, pass_=bool(ok))


SWEEP = dict(v_max_mps=[2.0, 2.5, 3.0], a_lat_mps2=[1.5, 2.0], lookahead_gain_s=[0.5, 0.65, 0.8, 1.0],
             lookahead_max_m=[1.6, 2.2, 2.6], steer_delay_s=[0.0, 0.15, 0.25], publish_hz=[20.0, 40.0])
TODAY = dict(lookahead_gain_s=0.8, lookahead_max_m=2.2, steer_delay_s=0.0, publish_hz=20.0, a_lat_mps2=1.5)


def sweep(path_csv, out, laps=2.0, speed_model=(0.1, 0.3)):
    path = load_path_walls(path_csv)
    wb = float(vp.get(vp.load(), 'vehicle.wheelbase_m'))
    start = (path['x'][0], path['y'][0], path['yaw'][0])
    rows = []
    keys = list(SWEEP)
    for combo in itertools.product(*[SWEEP[k] for k in keys]):
        c = dict(zip(keys, combo))
        prm = dict(speed_mps=c['v_max_mps'], speed_profile=True, v_max_mps=c['v_max_mps'], a_lat_mps2=c['a_lat_mps2'],
                   lookahead_gain_s=c['lookahead_gain_s'], lookahead_max_m=c['lookahead_max_m'],
                   steer_delay_s=c['steer_delay_s'], publish_hz=c['publish_hz'])
        if c['v_max_mps'] > ppd.SPEED_CEILING:            # the driver refuses > 2.0 today: simulate past the check
            T = laps * path['length'] / 1.2 + 8.0
            o = _sim_unchecked(path, prm, start, T, wb, speed_model)
        else:
            T = laps * path['length'] / 1.2 + 8.0
            o = simulate(path, prm, start, T, wb, speed_model=speed_model)
        m = metrics(o, path)
        rows.append(dict(c, **m))
    Path(out).mkdir(parents=True, exist_ok=True)
    (Path(out) / 'pp_sweep.json').write_text(json.dumps(rows, indent=0))
    return rows


def _sim_unchecked(path, prm, start, T, wb, speed_model):
    """v_max above SPEED_CEILING: the driver's own validate() refuses it (2.0 today, X); the sweep lifts the ceiling
    for the simulation only (module constant restored)"""
    old = ppd.SPEED_CEILING
    ppd.SPEED_CEILING = 3.0
    try:
        return simulate(path, prm, start, T, wb, speed_model=speed_model)
    finally:
        ppd.SPEED_CEILING = old


def recommend(rows):
    out = {}
    for v in SWEEP['v_max_mps']:
        cand = [r for r in rows if r['v_max_mps'] == v and r['stops'] == 0 and r['xte_max'] is not None
                and r['xte_max'] <= 0.25 and r.get('wall_room_min_m', 1.0) > 0.05]
        today = [r for r in rows if r['v_max_mps'] == v and all(r[k] == TODAY[k] for k in TODAY)]
        best = min(cand, key=lambda r: (r['xte_rms'], r['xte_max'])) if cand else None
        out[v] = dict(today=today[0] if today else None, best=best, candidates=len(cand))
    return out


def self_test():
    wb = 0.26
    # straight line from on the line: XTE stays ~0; circle R 1.5 at 1.0 m/s settles
    xs = np.arange(0, 60, 0.05)
    straight = ppd.make_path(xs, np.zeros_like(xs), closed=False)
    o = simulate(straight, dict(speed_mps=1.0), (0.0, 0.0, 0.0), 20.0, wb, speed_model=(0.1, 0.3))
    assert np.nanmax(np.abs(o['xte'])) < 1e-6, np.nanmax(np.abs(o['xte']))
    ov = ppd.oval_path(3.0, 1.5)
    o = simulate(ov, dict(speed_mps=1.0), (ov['x'][0], ov['y'][0], ov['yaw'][0]), 30.0, wb, speed_model=(0.1, 0.3))
    m = metrics(o, ov)
    assert m['xte_rms'] < 0.1 and m['stops'] == 0, m
    # the delays matter: a 4x slower servo gives a larger XTE
    o2 = simulate(ov, dict(speed_mps=1.0), (ov['x'][0], ov['y'][0], ov['yaw'][0]), 30.0, wb, speed_model=(0.1, 0.3),
                  servo_tau=0.96)
    assert metrics(o2, ov)['xte_rms'] > m['xte_rms']
    print('PASS: pp_closed_loop_sim: straight line on the line XTE 0; oval R 1.5 m at 1.0 m/s XTE RMS %.3f m, no stop; '
          'a 4x slower servo is worse (%.3f m). No ROS.' % (m['xte_rms'], metrics(o2, ov)['xte_rms']))


def main():
    if '--self-test' in sys.argv:
        self_test()
        return 0
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--validate', default=None, metavar='RUN_FOLDER')
    ap.add_argument('--sweep', action='store_true')
    ap.add_argument('--path', default=None)
    ap.add_argument('--out', default='pp_sim_out')
    ap.add_argument('--speed-model', type=float, nargs=2, default=None, metavar=('DEAD_S', 'TAU_S'))
    a = ap.parse_args()
    if a.validate:
        r = validate_run(a.validate, a.path)
        print(json.dumps(r, indent=1))
        print('T2 %s: sim XTE RMS %.3f m vs run %.3f m (target %.2f +/- %.2f)' % (
            'PASS' if r['pass_'] else 'FAIL', r['sim']['xte_rms'], r['run']['xte_rms'], *XTE_TARGET))
        return 0 if r['pass_'] else 1
    if a.sweep:
        rows = sweep(a.path, a.out, speed_model=tuple(a.speed_model) if a.speed_model else (0.1, 0.3))
        rec = recommend(rows)
        print(json.dumps({str(k): v for k, v in rec.items()}, indent=1))
        return 0
    ap.print_help()
    return 2


if __name__ == '__main__':
    sys.exit(main())
