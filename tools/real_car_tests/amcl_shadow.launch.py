"""Nav2 AMCL in SHADOW on a saved real-car map (Moatasem, 2 Dec). Starts map_server + AMCL + lifecycle manager and
seeds AMCL once with a pose WITH covariance. Never publishes /drive or TF: AMCL runs with tf_broadcast false in its own
frame `amcl_map`; outputs only /amcl_shadow/pose (PoseWithCovarianceStamped) and /amcl_shadow/particle_cloud.
Parameters: config/real_car/amcl_shadow_real.yaml (team laser model A0; see its header).

Two modes:
  REPLAY (bag:=<bag dir>): plays /scan /tf /tf_static of a recorded bag with --clock after the seed, use_sim_time.
    Refused in the car domain 42 (the bag's /scan and /tf would reach the live car's graph) and while a car stack
    runs (same rule as hall_loop_map.py). Use: export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1.
  LIVE (no bag): next to a running sensor stack (observe_only / real_car_test.launch.py: LiDAR, RF2O odom ->
    base_link, static base_link -> laser). The live SLAM keeps running and owning map -> odom; AMCL does not touch it.
The seed is the car's pose in the SAVED map's frame (e.g. the lap start from map_render.json / hall_loop_map.json:
put the car on the same tape mark, same heading).

  ros2 launch tools/real_car_tests/amcl_shadow.launch.py map_yaml:=<map.yaml> init_x:=<m> init_y:=<m> init_yaw:=<rad>
      [bag:=<bag dir>] [rate:=1.0] [record:=<new dir>] [init_xy_std:=0.25] [init_yaw_std_deg:=10.0] [params:=<yaml>]
      [config:=default|tuned_20261205]   (6 Dec: tuned_20261205 = config/real_car/amcl_tuned_20261205.yaml)
  python3 tools/real_car_tests/amcl_shadow.launch.py --self-test
"""
import math
import os
import subprocess
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
PARAMS = os.path.join(REPO, 'config', 'real_car', 'amcl_shadow_real.yaml')
CONFIGS = {'default': PARAMS,     # config:= selects a params file; default = A0 (unchanged)
           'tuned_20261205': os.path.join(REPO, 'config', 'real_car', 'amcl_tuned_20261205.yaml')}
TF_STATIC_QOS = os.path.join(REPO, 'config', 'real_car', 'bag_play_tf_static_qos.yaml')
CAR_DOMAIN = '42'                 # local_env.sh / CLAUDE.local.md: the car's ROS_DOMAIN_ID
GLOBAL_FRAME = 'amcl_map'         # = amcl_shadow_real.yaml global_frame_id / map_server frame_id
SEED_TOPIC = '/amcl_shadow/initialpose'
STACK_PATTERNS = ('vesc_driver_node', 'bmi160_node', 'lakibeam1_scan_node', 'rf2o_laser_odometry_node',
                  'async_slam_toolbox_node', 'ekf_node')   # same list as hall_loop_map.py


def seed_yaml(x, y, yaw, xy_std, yaw_std_deg, frame=GLOBAL_FRAME):
    """PoseWithCovarianceStamped as a `ros2 topic pub` YAML string. Covariance = variances (x, y, yaw)."""
    for name, v in (('init_x', x), ('init_y', y), ('init_yaw', yaw)):
        if not math.isfinite(v):
            raise ValueError('%s must be finite' % name)
    if not (0.0 < xy_std <= 2.0 and 0.0 < yaw_std_deg <= 180.0):
        raise ValueError('init_xy_std must be in (0, 2] m and init_yaw_std_deg in (0, 180]')
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    cov = [0.0] * 36
    cov[0] = cov[7] = xy_std * xy_std
    cov[35] = math.radians(yaw_std_deg) ** 2
    return ('{header: {frame_id: %s}, pose: {pose: {position: {x: %.4f, y: %.4f, z: 0.0}, '
            'orientation: {x: 0.0, y: 0.0, z: %.6f, w: %.6f}}, covariance: [%s]}}'
            % (frame, x, y, math.sin(yaw / 2), math.cos(yaw / 2), ', '.join('%.9g' % c for c in cov)))


def replay_problem(env, running):
    """Why a bag replay must not start here (None = OK). env = os.environ-like, running = car stack lines."""
    dom = env.get('ROS_DOMAIN_ID', '0')
    if dom == CAR_DOMAIN:
        return ('ROS_DOMAIN_ID is %s (the car domain): the bag would publish /scan and /tf into the live graph. '
                'export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1' % dom)
    if env.get('ROS_LOCALHOST_ONLY') != '1':
        return 'replay needs ROS_LOCALHOST_ONLY=1 (keep the replay on this machine)'
    if running:
        return ('a car stack is running (%s): stop it first (Ctrl-C in its launch terminal)'
                % ', '.join(sorted({p for p in STACK_PATTERNS for ln in running if p in ln})))
    return None


def stack_running():
    out = subprocess.run(['pgrep', '-af', '|'.join(STACK_PATTERNS)], capture_output=True, text=True).stdout
    return [ln for ln in out.splitlines() if 'pgrep' not in ln]


def record_cmd(out):
    """record:= -> the bag command. 11 Dec: + /ekf/odom (amcl_compare.py drift vs EKF; older records use the TF)"""
    return ['ros2', 'bag', 'record', '-o', out, '/amcl_shadow/pose', '/tf', '/tf_static', '/odom_rf2o', '/ekf/odom']


def bag_play_cmd(bag, rate):
    if not rate > 0.0:
        raise ValueError('rate must be > 0')
    return ['ros2', 'bag', 'play', bag, '--clock', '100', '--rate', '%g' % rate,
            '--qos-profile-overrides-path', TF_STATIC_QOS, '--topics', '/scan', '/tf', '/tf_static']


def self_test():
    s = seed_yaml(-3.4076, 2.9389, -2.903, 0.25, 10.0)
    assert 'frame_id: amcl_map' in s and 'x: -3.4076, y: 2.9389' in s, s
    assert 'z: %.6f, w: %.6f' % (math.sin(-1.4515), math.cos(-1.4515)) in s, s
    cov = [float(c) for c in s.split('covariance: [')[1].rstrip(']}').split(',')]
    assert len(cov) == 36 and abs(cov[0] - 0.0625) < 1e-12 and cov[7] == cov[0], cov
    assert abs(cov[35] - math.radians(10.0) ** 2) < 1e-9 and sum(cov) == cov[0] + cov[7] + cov[35], cov
    s2 = seed_yaml(0.0, 0.0, 3 * math.pi, 0.1, 5.0)                 # yaw wrapped to +/-pi
    assert 'z: 1.000000, w: 0.000000' in s2 or 'z: -1.000000, w: 0.000000' in s2, s2
    for bad in ((float('nan'), 0, 0, 0.25, 10), (0, 0, 0, 0.0, 10), (0, 0, 0, 0.25, 0.0), (0, 0, 0, 3.0, 10)):
        try:
            seed_yaml(*bad)
        except ValueError:
            continue
        raise AssertionError('accepted %r' % (bad,))
    ok = {'ROS_DOMAIN_ID': '89', 'ROS_LOCALHOST_ONLY': '1'}
    assert replay_problem(ok, []) is None
    assert 'car domain' in replay_problem({'ROS_DOMAIN_ID': '42', 'ROS_LOCALHOST_ONLY': '1'}, [])
    assert 'LOCALHOST' in replay_problem({'ROS_DOMAIN_ID': '89'}, [])
    msg = replay_problem(ok, ['6830 /x/vesc_driver_node --ros-args', '6816 /x/rf2o_laser_odometry_node'])
    assert 'vesc_driver_node' in msg and 'rf2o_laser_odometry_node' in msg, msg
    assert record_cmd('/r') == ['ros2', 'bag', 'record', '-o', '/r', '/amcl_shadow/pose', '/tf', '/tf_static',
                                '/odom_rf2o', '/ekf/odom']
    assert not any(t.startswith('/drive') or t.startswith('/commands') for t in record_cmd('/r'))
    c = bag_play_cmd('/b/bag', 1.0)
    assert c[:4] == ['ros2', 'bag', 'play', '/b/bag'] and '--clock' in c and c[-4:] == ['--topics', '/scan', '/tf',
                                                                                       '/tf_static'], c
    try:
        bag_play_cmd('/b', 0.0)
        raise AssertionError('rate 0 accepted')
    except ValueError:
        pass
    assert os.path.isfile(PARAMS) and os.path.isfile(TF_STATIC_QOS), (PARAMS, TF_STATIC_QOS)
    txt = open(PARAMS).read()
    for k in ('tf_broadcast: false', 'global_frame_id: %s' % GLOBAL_FRAME, 'frame_id: %s' % GLOBAL_FRAME,
              'topic_name: /amcl_shadow/map', 'map_topic: /amcl_shadow/map', 'set_initial_pose: false',
              'sigma_hit: 0.10', 'z_rand: 0.3'):
        assert k in txt, k
    assert params_file('default', '') == PARAMS and params_file('default', '/x.yaml') == '/x.yaml'
    assert params_file('tuned_20261205', PARAMS) == CONFIGS['tuned_20261205']
    for bad in (('tuned_20261205', '/x.yaml'), ('nope', '')):
        try:
            params_file(*bad)
            raise AssertionError('accepted %r' % (bad,))
        except ValueError:
            pass
    tuned = open(CONFIGS['tuned_20261205']).read()
    for k in ('tf_broadcast: false', 'global_frame_id: %s' % GLOBAL_FRAME, 'frame_id: %s' % GLOBAL_FRAME,
              'topic_name: /amcl_shadow/map', 'map_topic: /amcl_shadow/map', 'set_initial_pose: false',
              'laser_min_range: 0.35', 'max_particles: 4000'):
        assert k in tuned, k
    assert 'recovery_alpha' not in tuned.split('amcl_shadow:')[1]
    print('PASS: seed pose (frame amcl_map, quaternion, covariance = variances x/y/yaw only, yaw wrap, bad input '
          'refused), replay refused in domain 42 / without localhost / with a car stack, bag play command, params '
          'file: tf_broadcast false + own frame/topics + A0; config:= default (A0) | tuned_20261205 (same shadow rules, '
          'no recovery injection), conflicting params:= refused. No ROS node started.')


def params_file(config, params):
    """config:= name + params:= path -> the params file. config:=default keeps params:= (default A0); a named config
    with an explicit params:= is refused (two answers)."""
    if config not in CONFIGS:
        raise ValueError('config:=%s unknown (one of %s)' % (config, ', '.join(CONFIGS)))
    if config == 'default':
        return params or PARAMS
    if params and params != PARAMS:
        raise ValueError('config:=%s and params:=%s both given: use one' % (config, params))
    return CONFIGS[config]


def setup(context):
    a = {k: context.launch_configurations.get(k, '') for k in (
        'map_yaml', 'init_x', 'init_y', 'init_yaw', 'init_xy_std', 'init_yaw_std_deg', 'params', 'bag', 'rate',
        'record', 'config')}
    try:
        a['params'] = params_file(a['config'] or 'default', a['params'])
    except ValueError as exc:
        raise RuntimeError('amcl_shadow: %s' % exc)
    missing = [k for k in ('map_yaml', 'init_x', 'init_y', 'init_yaw') if not a[k]]
    if missing:
        raise RuntimeError('amcl_shadow: missing %s (the seed pose is the car pose in the saved map)'
                           % ', '.join(k + ':=' for k in missing))
    if not os.path.isfile(a['map_yaml']):
        raise RuntimeError('amcl_shadow: map_yaml %s not found' % a['map_yaml'])
    seed = seed_yaml(float(a['init_x']), float(a['init_y']), float(a['init_yaw']),
                     float(a['init_xy_std']), float(a['init_yaw_std_deg']))
    replay = bool(a['bag'])
    if replay:
        why = replay_problem(os.environ, stack_running())
        if why:
            raise RuntimeError('amcl_shadow REPLAY refused: ' + why)
        if not os.path.isdir(a['bag']):
            raise RuntimeError('amcl_shadow: bag %s is not a directory' % a['bag'])
        play = bag_play_cmd(a['bag'], float(a['rate']))
    sim = {'use_sim_time': replay}
    actions = [
        LogInfo(msg='AMCL SHADOW (%s): no TF, no /drive. Frame %s, map %s, params %s. Output /amcl_shadow/pose.'
                    % ('REPLAY ' + a['bag'] if replay else 'LIVE', GLOBAL_FRAME, a['map_yaml'], a['params'])),
        Node(package='nav2_map_server', executable='map_server', name='amcl_shadow_map_server', output='screen',
             parameters=[a['params'], {'yaml_filename': a['map_yaml']}, sim]),
        Node(package='nav2_amcl', executable='amcl', name='amcl_shadow', output='screen',
             parameters=[a['params'], sim],
             remappings=[('initialpose', SEED_TOPIC), ('amcl_pose', '/amcl_shadow/pose'),
                         ('particle_cloud', '/amcl_shadow/particle_cloud')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='amcl_shadow_lifecycle_manager',
             output='screen', parameters=[{'autostart': True, 'node_names': ['amcl_shadow_map_server',
                                                                              'amcl_shadow']}, sim]),
    ]
    if a['record']:
        actions.append(ExecuteProcess(cmd=record_cmd(a['record']), output='screen'))
    # -w 1: wait until AMCL subscribes; 3 copies 0.5 s apart (AMCL takes the last; harmless while still)
    seeder = ExecuteProcess(cmd=['ros2', 'topic', 'pub', '-w', '1', '-t', '3', '-r', '2', SEED_TOPIC,
                                 'geometry_msgs/msg/PoseWithCovarianceStamped', seed], output='screen')
    actions.append(seeder)
    if replay:
        actions.append(RegisterEventHandler(OnProcessExit(target_action=seeder, on_exit=[
            LogInfo(msg='seed sent: playing the bag'), ExecuteProcess(cmd=play, output='screen')])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', default_value='', description='saved map .yaml (map_saver format)'),
        DeclareLaunchArgument('init_x', default_value='', description='seed x in the saved map frame (m)'),
        DeclareLaunchArgument('init_y', default_value='', description='seed y (m)'),
        DeclareLaunchArgument('init_yaw', default_value='', description='seed yaw (rad)'),
        DeclareLaunchArgument('init_xy_std', default_value='0.25', description='seed position std (m)'),
        DeclareLaunchArgument('init_yaw_std_deg', default_value='10.0', description='seed yaw std (deg)'),
        DeclareLaunchArgument('params', default_value=PARAMS),
        DeclareLaunchArgument('config', default_value='default',
                              description='params set: default (A0, amcl_shadow_real.yaml) | tuned_20261205'),
        DeclareLaunchArgument('bag', default_value='', description='bag dir = REPLAY mode (use_sim_time)'),
        DeclareLaunchArgument('rate', default_value='1.0', description='bag play rate (replay only)'),
        DeclareLaunchArgument('record', default_value='', description='new dir: record /amcl_shadow/pose + TF'),
        OpaqueFunction(function=setup),
    ])


if __name__ == '__main__' and '--self-test' in sys.argv:
    self_test()
