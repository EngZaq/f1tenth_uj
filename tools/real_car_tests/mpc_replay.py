#!/usr/bin/env python3
"""mpc_replay.py (21 Dec): run this folder's driver (PP + MPC) open-loop on a recorded car run, offline (laptop).

Rebuilds the driver's inputs at every recorded tick from the bag: pose = AMCL correction x odom TF (as
pure_pursuit_driver's apply_amcl()/pose()), speed /odom_vesc_observe, yaw rate /ekf_shadow/in/imu (mean of the samples
since the last tick, as the driver since 20 Dec), mux mode from /pure_pursuit/status. On the 20 Dec MPC-1 shadow run
the replay matched the recorded steering: PP corr 0.999, MPC corr 0.986.

Use it to compare MPC settings on the REAL noise of a run (any run with /pure_pursuit/status, PP or MPC):

    pip install rosbags zstandard   (once; no ROS needed)
    python3 tools/real_car_tests/mpc_replay.py <run_dir> --path <path.csv> \\
        [--try "mpc_r_du=30" --try "mpc_r_du=60,mpc_delay_s=0.18"]

Prints for PP (recorded) and every MPC setting: steering high-frequency RMS (> 0.7 Hz, the jitter; PP on 20 Dec:
0.005 rad at 1.0 m/s, 0.010 at speed) and the low-frequency difference MPC - PP (how differently it steers the line).
Open loop: it does not show tracking (use mpc_sim_compare.py / the car for that).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pure_pursuit_driver as pp  # noqa: E402


def _typestore():
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
    ts = get_typestore(Stores.ROS2_HUMBLE)
    ts.register(get_types_from_msg('std_msgs/Header header\nAckermannDrive drive',
                                   'ackermann_msgs/msg/AckermannDriveStamped'))
    ts.register(get_types_from_msg('float32 steering_angle\nfloat32 steering_angle_velocity\nfloat32 speed\n'
                                   'float32 acceleration\nfloat32 jerk', 'ackermann_msgs/msg/AckermannDrive'))
    return ts


def bag_dir(run):
    """run folder -> its bag folder with an uncompressed bag_0.db3 (decompresses bag_0.db3.zstd once, next to it)"""
    b = Path(run) / 'bag'
    if not (b / 'bag_0.db3').exists() and (b / 'bag_0.db3.zstd').exists():
        import zstandard
        with open(b / 'bag_0.db3.zstd', 'rb') as i, open(b / 'bag_0.db3', 'wb') as o:
            zstandard.ZstdDecompressor().copy_stream(i, o)
    return b


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read(run):
    from rosbags.rosbag2 import Reader
    ts = _typestore()
    D = dict(tf=[], amcl=[], v=[], imu=[], st=[])
    want = {'/tf', '/amcl_shadow/pose', '/odom_vesc_observe', '/ekf_shadow/in/imu', '/pure_pursuit/status'}
    with Reader(bag_dir(run)) as r:
        cons = [c for c in r.connections if c.topic in want]
        for c, t, raw in r.messages(connections=cons):
            tb = t * 1e-9
            m = ts.deserialize_cdr(raw, c.msgtype)
            if c.topic == '/tf':
                for tr in m.transforms:
                    if tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                        D['tf'].append((tb, _stamp(tr.header), tr.transform.translation.x,
                                        tr.transform.translation.y, _yaw(tr.transform.rotation)))
            elif c.topic == '/amcl_shadow/pose':
                p = m.pose.pose
                D['amcl'].append((tb, _stamp(m.header), p.position.x, p.position.y, _yaw(p.orientation)))
            elif c.topic == '/odom_vesc_observe':
                D['v'].append((tb, m.twist.twist.linear.x))
            elif c.topic == '/ekf_shadow/in/imu':
                D['imu'].append((tb, m.angular_velocity.z))
            else:
                D['st'].append((tb, json.loads(m.data)))
    for k in ('tf', 'amcl', 'v', 'imu'):
        D[k] = np.array(D[k])
    return D


def inputs(D):
    tf, am, vv, im = D['tf'], D['amcl'], D['v'], D['imu']
    uy = np.unwrap(tf[:, 4])

    def odom_at(s):
        return (np.interp(s, tf[:, 1], tf[:, 2]), np.interp(s, tf[:, 1], tf[:, 3]), float(np.interp(s, tf[:, 1], uy)))
    out, C, ia, prev = [], None, 0, None
    for tb, s in D['st']:
        while ia < len(am) and am[ia, 0] <= tb:
            a = am[ia]
            C = pp.correction((a[2], a[3], a[4]), odom_at(a[1]))
            ia += 1
        k = np.searchsorted(tf[:, 0], tb, 'right') - 1
        if C is None or k < 0:
            prev = tb
            continue
        pose = pp.compose(C, (tf[k, 2], tf[k, 3], tf[k, 4]))
        kv = np.searchsorted(vv[:, 0], tb, 'right') - 1
        ki = np.searchsorted(im[:, 0], tb, 'right')
        lo = np.searchsorted(im[:, 0], prev if prev is not None else tb - 0.05, 'right')
        wz = float(im[lo:ki, 1].mean()) if ki > lo else (float(im[ki - 1, 1]) if ki > 0 else None)
        out.append(dict(t=tb, pose=pose, age=max(0.0, tb - tf[k, 1]), v=float(vv[kv, 1]) if kv >= 0 else 0.0,
                        wz=wz, mux=s.get('mux_mode'), rec=s))
        prev = tb
    return out


def replay(ins, params, path_csv, wheelbase=0.26):
    tr = pp.Tracker(pp.load_path(path_csv), params, wheelbase)
    return [tr.step(d['pose'], d['v'], d['t'], pose_age=d['age'], std_xy=0.05, std_yaw_deg=2.0, amcl_age=0.05,
                    mux_mode=d['mux'], mux_fresh=True, yaw_rate=d['wz']) for d in ins]


def hf(x, fs=20.0, f=0.7, low=False):
    from scipy.signal import butter, filtfilt
    b, a = butter(2, f / (fs / 2), 'low' if low else 'high')
    return filtfilt(b, a, x)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--path', required=True, help='the race path csv the run used')
    ap.add_argument('--try', dest='tries', action='append', default=[],
                    help='MPC parameter set, e.g. "mpc_r_du=30,mpc_delay_s=0.10" (repeatable)')
    a = ap.parse_args()
    D = read(a.run_dir)
    ins = inputs(D)
    params = {k: v for k, v in json.load(open(Path(a.run_dir) / 'run_info.json'))['driver_params'].items()
              if k != 'path_csv'}
    mov = [i for i, d in enumerate(ins) if d['rec'].get('active') and d['mux'] == 'AUTO_ACTIVE' and d['v'] > 0.5]
    if len(mov) < 100:
        sys.exit('only %d moving AUTO ticks in %s' % (len(mov), a.run_dir))
    rec_pp = np.array([ins[i]['rec'].get('steer_pp', ins[i]['rec'].get('steer')) for i in mov], float)
    print('%s: %d moving ticks (%.0f s), v mean %.2f m/s' % (Path(a.run_dir).name, len(mov), len(mov) / 20,
                                                            np.mean([ins[i]['v'] for i in mov])))
    print('  %-44s steering HF RMS %.4f rad' % ('PP (recorded)', np.sqrt(np.mean(hf(rec_pp) ** 2))))
    sets = [''] + a.tries
    for s in sets:
        P = dict(params, controller='mpc_shadow')
        P.pop('mpc_delay_s', None), P.pop('mpc_tau_s', None), P.pop('mpc_r_du', None)   # driver defaults unless --try
        for kv in filter(None, s.split(',')):
            k, v = kv.split('=')
            P[k.strip()] = float(v)
        res = replay(ins, P, a.path)
        m = np.array([res[i]['steer_mpc'] for i in mov], float)
        p = np.array([res[i]['steer_pp'] for i in mov], float)
        d = pp.validate({k: v for k, v in P.items() if k in pp.DEFAULTS})
        name = 'MPC %.2f / %.2f, r_du %.0f%s' % (d.mpc_delay_s, d.mpc_tau_s, d.mpc_r_du, ' (defaults)' if not s else '')
        print('  %-44s steering HF RMS %.4f rad | low-freq MPC - PP RMS %.4f rad' % (
            name, np.sqrt(np.mean(hf(m) ** 2)), np.sqrt(np.mean((hf(m, low=True) - hf(p, low=True)) ** 2))),
            flush=True)


if __name__ == '__main__':
    main()
