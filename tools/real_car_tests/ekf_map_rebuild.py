#!/usr/bin/env python3
"""Offline map rebuild with the C1 EKF as odom -> base_link (Moatasem, 2 Dec) + side-by-side comparison.

1. The recorded run's /sensors/core, /imu/data_raw, /odom_rf2o, /t1b_stop_converter/status -> C1 EKF inputs
   (ekf_shadow_replay.build_inputs = the same functions as the live ekf_shadow_inputs.py node; gyro bias / gravity
   from the first still 2 s, as the live node does at start-up) -> robot_localization ekf_node `ekf_real_shadow_c1`
   (config/real_car/ekf_real_shadow.yaml, use_sim_time) -> EKF odom track.
2. A new bag <out>/ekf/bag_ekf: /scan, /tf_static, /odom_rf2o (unchanged: hall_loop_map.py takes the still bounds
   from it) and /tf with the recorded RF2O odom -> base_link and the live SLAM map -> odom REMOVED and the EKF's
   odom -> base_link added (one transform per EKF output).
3. hall_loop_map.build on that bag (slam_toolbox, loop closing off / on) -> <out>/ekf/map_lc_{off,on}.*
4. <out>/map_compare.png: the live map, RF2O off / on (an existing hall_loop_map.py --out folder, --rf2o) and
   EKF off / on, each with its driven path and the lap closure at the start mark; <out>/map_compare.json.
Reads bags only; publishes only in its own isolated ROS domain; refuses while a car stack runs.
  ekf_map_rebuild.py <run folder> --rf2o <hall_loop_map out dir> [--out DIR] [--domain 89] [--variants off on]
                     [--degeneracy-mode]   (6 Dec) inputs as ekf_shadow_inputs degeneracy_mode: RF2O vx de-weighted
                                           while /scan is forward-degenerate (default off = unchanged)
                     [--slam-yaml PATH]    (18 Dec) slam_toolbox params file for hall_loop_map (default: repo yaml)
                     [--gyro-scale K]      (18 Dec, offline test only) angular_velocity.z of every /ekf_shadow/in/imu
                                           message of the replay x K (default 1.0 = unchanged); vehicle_params.yaml
                                           and the car EKF config are not touched
  ekf_map_rebuild.py --self-test
21 Dec (F3): CYCLONEDDS_URI set (the laptop shell: ~/cyclonedds_laptop.xml = peers toward the Jetson) -> the local DDS
environment of tools/real_car_tests/local_env.sh is applied to this process and its children (CYCLONEDDS_URI removed,
ROS_LOCALHOST_ONLY=1, RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; the domain stays --domain), printed; another RMW
implementation set = refused with the `source tools/real_car_tests/local_env.sh` line. An EKF replay with 0 outputs
writes nothing (20 Dec: a stale empty bag_ekf was written, then reused), and an existing bag_ekf with 0 EKF
odom -> base_link transforms is refused (remove it, run again) instead of reused.
"""
import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import hall_loop_map as hlm  # noqa: E402

EKF_NODE = 'ekf_real_shadow_c1'
DROP = (('odom', 'base_link'), ('map', 'odom'))      # recorded RF2O odom TF and the live SLAM correction


LOCAL_ENV_LINE = 'source tools/real_car_tests/local_env.sh'


def local_dds_env(environ):
    """21 Dec (F3): environ (os.environ or a dict, changed in place) -> list of the changes made (empty = nothing to
    do: CYCLONEDDS_URI unset). SystemExit (with LOCAL_ENV_LINE) when RMW_IMPLEMENTATION names another RMW."""
    if not environ.get('CYCLONEDDS_URI'):
        return []
    rmw = environ.get('RMW_IMPLEMENTATION', '')
    if rmw and rmw != 'rmw_cyclonedds_cpp':
        raise SystemExit('REFUSED: CYCLONEDDS_URI=%s with RMW_IMPLEMENTATION=%s: run `%s` in this terminal first '
                         '(local DDS on the loopback), then this command again' % (environ['CYCLONEDDS_URI'], rmw,
                                                                                  LOCAL_ENV_LINE))
    changes = ['CYCLONEDDS_URI unset (was %s)' % environ.pop('CYCLONEDDS_URI')]
    if environ.get('ROS_LOCALHOST_ONLY') != '1':
        changes.append('ROS_LOCALHOST_ONLY=1 (was %s)' % environ.get('ROS_LOCALHOST_ONLY', '<unset>'))
        environ['ROS_LOCALHOST_ONLY'] = '1'
    if rmw != 'rmw_cyclonedds_cpp':
        changes.append('RMW_IMPLEMENTATION=rmw_cyclonedds_cpp (was <unset>)')
        environ['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    return changes


def ekf_tf_count(bag_dir):
    """21 Dec (F3): number of odom -> base_link transforms in /tf of a bag_ekf (the EKF output) -> int"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf']))
    n = 0
    try:
        while r.has_next():
            _, raw, _ = r.read_next()
            n += sum(1 for tr in deserialize_message(raw, TFMessage).transforms
                     if (tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/')) == ('odom', 'base_link'))
    finally:
        del r
    return n


def bag_ekf_reuse_problem(bag_dir):
    """21 Dec (F3): an existing bag_ekf -> None (reuse it) or the refusal text (no EKF transform in it)"""
    n = ekf_tf_count(bag_dir)
    if n == 0:
        return ('REFUSED: %s exists but holds 0 EKF odom -> base_link transforms (left by a replay whose EKF produced '
                'nothing, e.g. DDS discovery with CYCLONEDDS_URI set): remove it (rm -rf %s) and run again'
                % (bag_dir, bag_dir))
    return None


def keep_transform(parent, child):
    return (parent.lstrip('/'), child.lstrip('/')) not in DROP


def read_track_csv(path):
    with open(path) as fp:
        return [(float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])) for r in csv.DictReader(fp)]


def closure_text(c):
    return 'n/a' if not c else '%.2f m / %+.1f deg' % (c['distance_m'], c['heading_deg'])


def scaled_imu_msg(imu_msg, k):
    """ekf_shadow_inputs.imu_msg with angular_velocity.z x k (the yaw rate the EKF fuses)."""
    def f(*a, **kw):
        m = imu_msg(*a, **kw)
        m.angular_velocity.z *= k
        return m
    return f


def ekf_track(data, work, env, degeneracy_mode=False, gyro_scale=1.0):
    """C1 EKF on the whole bag -> [(t, x, y, yaw, vx, vy, wz)] (odom frame, sim time = bag time)."""
    import ekf_shadow_replay as R
    imu = data['/imu/data_raw']
    cal, t_cal = R.calib_startup(imu)
    if cal is None:
        raise SystemExit('no still 2 s block in /imu/data_raw: cannot calibrate the gyro bias like the live node')
    gain = R.inp.gain_from_params()
    in_bag = work / 'ekf_in'
    if not in_bag.exists():
        t_first = min(data['/sensors/core'][0][0], imu[0][0])
        t_last = max(data['/sensors/core'][-1][0], imu[-1][0])
        deg = None
        if degeneracy_mode:
            import params as vp
            deg = R.degeneracy_flags(data, float(vp.get(vp.load(), 'lidar.yaw_rad')))
            print('degeneracy_mode: %d of %d scans forward-degenerate' % (sum(deg[1]), len(deg[1])))
        orig = R.inp.imu_msg
        if gyro_scale != 1.0:
            R.inp.imu_msg = scaled_imu_msg(orig, gyro_scale)
            print('gyro scale: /ekf_shadow/in/imu angular_velocity.z x %.6f (offline replay only)' % gyro_scale)
        try:
            R.build_inputs(data, t_first, t_last, cal, gain, in_bag, deg)
        finally:
            R.inp.imu_msg = orig
    rec = R.Recorder()
    try:
        samples, cpu, wall = R.run_node(R.ekf_cmd(EKF_NODE), in_bag, env, work / 'ekf_node.log', rec)
    finally:
        rec.close()
    print('EKF %s: %d outputs, gyro bias from the still block at %.1f s, gain %.0f, ekf_node cpu %.1f s / %.1f s'
          % (EKF_NODE, len(samples), t_cal - imu[0][0], gain, cpu, wall))
    return samples, dict(calib_at_s=t_cal - imu[0][0], gain=gain, outputs=len(samples), bias_gz=cal.get('bias_gz'),
                         degeneracy_mode=degeneracy_mode, gyro_scale=gyro_scale)


def write_ekf_bag(data, samples, out_bag):
    import rosbag2_py
    from geometry_msgs.msg import TransformStamped
    from rclpy.serialization import serialize_message
    from tf2_msgs.msg import TFMessage
    msgs = []
    for t, m in data['/scan']:
        msgs.append((t, '/scan', m))
    for t, m in data.get('/tf_static', []):
        msgs.append((t, '/tf_static', m))
    for t, m in data['/odom_rf2o']:
        msgs.append((t, '/odom_rf2o', m))
    dropped = 0
    for t, m in data['/tf']:
        keep = [tr for tr in m.transforms if keep_transform(tr.header.frame_id, tr.child_frame_id)]
        dropped += len(m.transforms) - len(keep)
        if keep:
            m.transforms = keep
            msgs.append((t, '/tf', m))
    for s in samples:
        tr = TransformStamped()
        tr.header.stamp.sec, tr.header.stamp.nanosec = int(s[0]), int(round((s[0] % 1.0) * 1e9)) % 1000000000
        tr.header.frame_id, tr.child_frame_id = 'odom', 'base_link'
        tr.transform.translation.x, tr.transform.translation.y = s[1], s[2]
        tr.transform.rotation.z, tr.transform.rotation.w = math.sin(s[3] / 2), math.cos(s[3] / 2)
        msgs.append((s[0], '/tf', TFMessage(transforms=[tr])))
    msgs.sort(key=lambda x: x[0])
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(out_bag), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for name, typ in (('/scan', 'sensor_msgs/msg/LaserScan'), ('/tf', 'tf2_msgs/msg/TFMessage'),
                      ('/tf_static', 'tf2_msgs/msg/TFMessage'), ('/odom_rf2o', 'nav_msgs/msg/Odometry')):
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format='cdr'))
    for t, topic, m in msgs:
        w.write(topic, serialize_message(m), int(t * 1e9))
    del w
    return dropped, len(samples)


def live_panel(run, my='map_live_lc_off.yaml'):
    import analyze
    import map_render as mr
    if not (run / my).exists():
        return None
    data = analyze.read_bag(run / 'bag')
    odom, corr = mr.tf_tracks(data)
    track = mr.map_track(odom, corr)
    rf = sorted(((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                  m.pose.pose.position.y, hlm.yaw_of(m.pose.pose.orientation)) for _, m in data['/odom_rf2o']))
    c = hlm.closure(track, hlm.still_bounds(rf))
    return dict(title='LIVE slam_toolbox (RF2O odom, LC off): closure %s, jumps>5cm %d' % (
        closure_text(c), len(hlm.correction_jumps(corr))), yaml=str(run / my), track=track, closure=c)


def map_panels(d, label, summary):
    out = []
    for v in ('off', 'on'):
        r = summary.get('lc_' + v)
        if not r:
            continue
        out.append(dict(title='%s odom, loop closing %s: closure %s, jumps>5cm %d, known %.0f m^2' % (
            label, v.upper(), closure_text(r.get('closure')), len(r.get('correction_jumps') or []),
            r.get('area_known_m2', 0)), yaml=str(d / ('map_lc_%s.yaml' % v)),
            track=read_track_csv(d / ('map_lc_%s_trajectory.csv' % v)), closure=r.get('closure')))
    return out


def run(folder, rf2o_dir, out, domain, variants, rate, degeneracy_mode=False, slam_yaml=hlm.SLAM_YAML,
        gyro_scale=1.0):
    import analyze as A
    import map_render as mr
    busy = hlm.stack_running()
    if busy:
        print('REFUSED: a car stack / SLAM / EKF runs on this machine; offline maps only with the stack down:')
        print('\n'.join('  ' + b for b in busy))
        return 2
    for c in local_dds_env(os.environ):                     # 21 Dec (F3): local DDS like local_env.sh
        print('local DDS (%s): %s' % (LOCAL_ENV_LINE, c))
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    env = dict(os.environ)
    run_dir = Path(folder).expanduser().resolve()
    bag = run_dir / 'bag'
    ekf_dir = out / 'ekf'
    work = ekf_dir / 'work'
    work.mkdir(parents=True, exist_ok=True)
    data = A.read_bag(bag)
    for need in ('/scan', '/tf', '/odom_rf2o', '/sensors/core', '/imu/data_raw'):
        if not data.get(need):
            raise SystemExit('bag has no %s' % need)
    bag_ekf = ekf_dir / 'bag_ekf'
    if bag_ekf.exists():                                    # 21 Dec (F3): never reuse an empty bag_ekf
        why = bag_ekf_reuse_problem(bag_ekf)
        if why:
            print(why)
            return 2
    samples, info = ekf_track(data, work, env, degeneracy_mode, gyro_scale)
    if not samples:
        print('REFUSED: the EKF replay produced 0 outputs (see %s; DDS environment?): no bag_ekf written'
              % (work / 'ekf_node.log'))
        return 2
    rf = sorted(((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                  m.pose.pose.position.y, hlm.yaw_of(m.pose.pose.orientation)) for _, m in data['/odom_rf2o']))
    bounds = hlm.still_bounds(rf)
    ekf_odom = [s[:4] for s in samples]
    info.update(closure_ekf_odom=hlm.closure(ekf_odom, bounds), closure_rf2o_odom=hlm.closure(rf, bounds),
                path_ekf=hlm.path_stats(ekf_odom, bounds) if bounds else None)
    if not bag_ekf.exists():
        dropped, added = write_ekf_bag(data, samples, bag_ekf)
        print('bag_ekf: %d recorded TFs dropped (RF2O odom -> base_link, SLAM map -> odom), %d EKF TFs added'
              % (dropped, added))
    else:
        print('bag_ekf reused: %s (%d EKF transforms)' % (bag_ekf, ekf_tf_count(bag_ekf)))
    del data
    rc = hlm.build(bag_ekf, ekf_dir, variants, rate, domain, slam_yaml)
    if rc:
        return rc
    ekf_sum = json.loads((ekf_dir / 'hall_loop_map.json').read_text())
    panels = []
    lp = live_panel(run_dir)
    if lp:
        panels.append(lp)
    rf_sum = None
    if rf2o_dir and (Path(rf2o_dir) / 'hall_loop_map.json').exists():
        rf_sum = json.loads((Path(rf2o_dir) / 'hall_loop_map.json').read_text())
        panels += map_panels(Path(rf2o_dir), 'RF2O', rf_sum)
    panels += map_panels(ekf_dir, 'C1 EKF', ekf_sum)
    mr.render_panels(out / 'map_compare.png', panels,
                     '%s: start mark = green circle + arrow, end = red square. Odom only: RF2O %s, C1 EKF %s' % (
                         run_dir.name[:15], closure_text(info['closure_rf2o_odom']),
                         closure_text(info['closure_ekf_odom'])))
    comp = dict(run=str(run_dir), ekf=info, rf2o_maps=rf_sum, ekf_maps=ekf_sum,
                live=dict(closure=lp['closure'], title=lp['title']) if lp else None)
    (out / 'map_compare.json').write_text(json.dumps(comp, indent=1, default=str))
    print('\n| map | lap closure at the start mark | SLAM jumps > 5 cm | known m^2 |')
    print('|---|---|---|---|')
    print('| RF2O odom only | %s | - | - |' % closure_text(info['closure_rf2o_odom']))
    print('| C1 EKF odom only | %s | - | - |' % closure_text(info['closure_ekf_odom']))
    if lp:
        print('| live SLAM (RF2O, LC off) | %s | see map_render | - |' % closure_text(lp['closure']))
    for label, s in (('RF2O', rf_sum), ('C1 EKF', ekf_sum)):
        for v in variants:
            r = (s or {}).get('lc_' + v)
            if r:
                print('| %s, loop closing %s | %s | %d | %.1f |' % (label, v, closure_text(r.get('closure')),
                                                                 len(r.get('correction_jumps') or []),
                                                                 r.get('area_known_m2', 0)))
    print('-> %s/map_compare.png, map_compare.json' % out)
    return 0


def self_test():
    import tempfile
    import map_render as mr
    assert not keep_transform('odom', 'base_link') and not keep_transform('/map', 'odom')
    assert keep_transform('base_link', 'laser') and keep_transform('base_link', 'imu_link')
    assert closure_text(None) == 'n/a' and closure_text(dict(distance_m=0.123, heading_deg=-4.56)) == '0.12 m / -4.6 deg'
    import ekf_shadow_inputs as inp
    from builtin_interfaces.msg import Time
    c = inp.StillCalib()
    for i in range(inp.StillCalib.SAMPLES):
        c.add((0.01, -0.02, 0.03 + 1e-4 * (i % 3)), (0.3, 0.1, 9.8))
    cal = c.result()
    try:
        m0 = inp.imu_msg(Time(), (0.1, 0.2, 0.53), (0.0, 0.0, 9.8), cal)
        m1 = scaled_imu_msg(inp.imu_msg, 1.0125)(Time(), (0.1, 0.2, 0.53), (0.0, 0.0, 9.8), cal)
        assert abs(m1.angular_velocity.z - 1.0125 * m0.angular_velocity.z) < 1e-12 and m0.angular_velocity.z != 0
        assert m1.angular_velocity.x == m0.angular_velocity.x and m1.linear_acceleration == m0.linear_acceleration
        gyro_ok = 'gyro scale x1.0125 on angular_velocity.z only, '
    except (KeyError, TypeError) as e:          # imu_msg cal layout differs: report, do not hide
        raise AssertionError('imu_msg test call failed: %r' % e)
    with tempfile.TemporaryDirectory() as td:
        d = Path(td)
        with open(d / 'map_lc_off_trajectory.csv', 'w', newline='') as fp:
            w = csv.writer(fp)
            w.writerow(['t', 'x', 'y', 'yaw'])
            w.writerows([(i * 0.1, math.cos(i * 0.1), math.sin(i * 0.1), i * 0.1 + math.pi / 2) for i in range(63)])
        tr = read_track_csv(d / 'map_lc_off_trajectory.csv')
        assert len(tr) == 63 and abs(tr[10][1] - math.cos(1.0)) < 1e-9
        pgm = b'P5\n# test\n40 30\n255\n' + bytes([254] * 1200)
        (d / 'map_lc_off.pgm').write_bytes(pgm)
        (d / 'map_lc_off.yaml').write_text(hlm.map_yaml('map_lc_off.pgm', 0.1, (-2.0, -1.5, 0.0)))
        c = dict(start=(1.0, 0.0, 1.57), end=(0.99, 0.05, 1.6), distance_m=0.05, heading_deg=1.7)
        pans = map_panels(d, 'T', dict(lc_off=dict(closure=c, correction_jumps=[(1, 0.1)], area_known_m2=12.0)))
        assert len(pans) == 1 and 'closure 0.05 m / +1.7 deg, jumps>5cm 1' in pans[0]['title'], pans
        mr.render_panels(d / 'p.png', pans * 5, 'self-test')
        assert (d / 'p.png').stat().st_size > 1000
        # 21 Dec (F3): bag_ekf with 0 EKF transforms refused, with 3 reused
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        rec = TransformStamped()
        rec.header.frame_id, rec.child_frame_id = 'odom', 'base_link'       # the recorded RF2O TF: dropped
        las = TransformStamped()
        las.header.frame_id, las.child_frame_id = 'base_link', 'laser'
        fake = {'/scan': [(1.0, LaserScan())], '/odom_rf2o': [(1.0, Odometry())],
                '/tf': [(1.0, TFMessage(transforms=[rec, las]))], '/tf_static': []}
        write_ekf_bag(fake, [], d / 'empty_bag')
        assert ekf_tf_count(d / 'empty_bag') == 0 and 'holds 0 EKF' in bag_ekf_reuse_problem(d / 'empty_bag')
        fake['/tf'] = [(1.0, TFMessage(transforms=[rec, las]))]
        write_ekf_bag(fake, [(1.0 + 0.1 * i, 0.1 * i, 0.0, 0.0) for i in range(3)], d / 'good_bag')
        assert ekf_tf_count(d / 'good_bag') == 3 and bag_ekf_reuse_problem(d / 'good_bag') is None
    # 21 Dec (F3): local DDS environment
    e = dict(CYCLONEDDS_URI='/home/x/cyclonedds_laptop.xml', ROS_LOCALHOST_ONLY='0', ROS_DOMAIN_ID='42')
    ch = local_dds_env(e)
    assert 'CYCLONEDDS_URI' not in e and e['ROS_LOCALHOST_ONLY'] == '1' and e['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp'
    assert len(ch) == 3 and e['ROS_DOMAIN_ID'] == '42'
    assert local_dds_env(dict(ROS_LOCALHOST_ONLY='1')) == []                          # URI unset: untouched
    try:
        local_dds_env(dict(CYCLONEDDS_URI='/x.xml', RMW_IMPLEMENTATION='rmw_fastrtps_cpp'))
        raise AssertionError('other RMW accepted')
    except SystemExit as ex:
        assert LOCAL_ENV_LINE in str(ex)
    print('PASS: 21 Dec F3: CYCLONEDDS_URI set -> local DDS applied (URI unset, ROS_LOCALHOST_ONLY=1, cyclonedds; '
          'domain kept), another RMW refused with `%s`; a bag_ekf with 0 EKF odom -> base_link transforms refused '
          '(rm -rf it), 3 transforms reused.' % LOCAL_ENV_LINE)
    print('PASS: ' + gyro_ok + 'TF filter (recorded odom -> base_link and map -> odom dropped, static / imu kept), trajectory CSV, '
          'panel titles with closure + jumps, 5-panel PNG renders. No ROS node started.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', nargs='?')
    ap.add_argument('--rf2o', help='hall_loop_map.py --out folder of the same run (RF2O maps) for the comparison')
    ap.add_argument('--out', help='default <folder>/../map_rebuild_<run>')
    ap.add_argument('--domain', type=int, default=hlm.DOMAIN)
    ap.add_argument('--variants', nargs='+', default=['off', 'on'], choices=['off', 'on'])
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--degeneracy-mode', action='store_true',
                    help='RF2O vx de-weighted while /scan is forward-degenerate (ekf_shadow_inputs degeneracy_mode)')
    ap.add_argument('--slam-yaml', default=str(hlm.SLAM_YAML),
                    help='slam_toolbox params file (default: the repo f1tenth_bringup config/slam_toolbox.yaml)')
    ap.add_argument('--gyro-scale', type=float, default=1.0,
                    help='offline test: /ekf_shadow/in/imu angular_velocity.z x K in the replay (default 1.0)')
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return 0
    if not a.folder:
        ap.error('folder or --self-test')
    f = Path(a.folder).expanduser().resolve()
    out = Path(a.out).expanduser() if a.out else f.parent / ('map_rebuild_' + f.name[:15])
    return run(f, a.rf2o, out, a.domain, a.variants, a.rate, a.degeneracy_mode, a.slam_yaml, a.gyro_scale)


if __name__ == '__main__':
    sys.exit(main())
