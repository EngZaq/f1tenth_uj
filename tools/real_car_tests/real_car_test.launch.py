"""Real-car TEST stack: the single launch for T0, T1, T3, T4 and the dry run.

REAL VESC CONNECTED. The servo moves to the converter centre as soon as this runs,
even with enable_real_actuation:=false. Launched by the operator only, never by Claude.
Not an emergency stop: the battery disconnect / kill switch stays in the operator's hand.

Contents (each actuator topic has exactly one publisher and one subscriber):
  observe_only.launch.py (LiDAR, RF2O odom->base_link, SLAM map->odom, base_link->laser; VESC off)
  f1tenth_imu imu.launch.py (BMI160 -> /imu/data_raw) + static base_link->imu_link (24 Nov: pitch pi + measured
  tilt, from vehicle_params.yaml; position PROVISIONAL)
  vesc_driver        <- vesc_yaml (speed_max per speed step; one file per step)
  vesc_to_odom       -> /odom_vesc_observe, publish_tf false
  ackermann_to_vesc  <- /drive, config/real_car/ackermann_to_vesc_real.yaml (offset 0.335 provisional, gain -0.50)
    OR (converter:=t1b, T1b only) t1b_stop_converter.py: same conversion, test stop method
  physical_drive_mux -> /drive, starts STOP; caps from max_speed_mps / max_steer_rad; safety_mode autonomy
    (default) or teleop (28 Nov, PS4 only: config/real_car/ps4_teleop.yaml, perception gates warn only)
  odom_source (2 Dec): rf2o (default) = RF2O owns odom -> base_link as before; ekf = RF2O keeps /odom_rf2o without
    TF, ekf_shadow_inputs.py (live C1 inputs) + robot_localization ekf_node ekf_real_shadow_c1 (publish_tf true,
    /ekf/odom) own it. SLAM (map -> odom) follows whichever odom TF exists. Exactly one owner in each mode.
  enable_autonomous_actuation (2 Dec): false (default) | true = the mux accepts AUTO (safety_mode autonomy only;
    reactive_driver.py on /exploration/drive + auto_supervisor.py holding /control/auto_hold from PS4 R1)
  auto_low_visibility_test (3 Dec): false (default) | true = the mux's AUTO swept-path check does not stop on
    no-return rays (SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE / SWEEP_INSUFFICIENT_MEASURED_COVERAGE); a measured obstacle in the
    swept path and every other gate still stop. Needs safety_mode:=autonomy and max_speed_mps <= 0.3 (given).
  auto_low_visibility_max_speed_mps (5 Dec): empty (default) = the mux cap 0.30 as before | a value in (0, 3.00]
    (Moatasem's ceiling 5 Dec; 1.50 on 6 Dec; 2.00 on 13 Dec for race 2.0 --profile; 3.00 on 17 Dec for race 2.5 / 3.0) = the mux parameter of the same
    name; then max_speed_mps <= that value is accepted.
  guard_decel_mps2 (13 Dec): empty (default) = not passed (the mux's 1.0 m/s^2, unchanged) | a value in [1.0, 5.0] =
    mux guard_decel_mps2 (deceleration of the speed-dependent guard travel; needs guard_speed_dependent:=true).
    session.sh passes 2.2 for race 2.0 --profile only (15 A brake_table).
  13 Dec: safety_mode autonomy refuses max_speed_mps above AUTONOMY_MAX_SPEED_CEILING 2.0 (= mux MAX_SPEED_CEILING,
    which refuses the same at start-up); teleop keeps its 2.5 ceiling. 17 Dec (Moatasem): both 3.0 (race 2.5 / 3.0
    --profile at 15 A, PS4 brake test at 3.0; session.sh enforces the per-speed files and gates).
No explorer, lap watcher, joystick or trial adapter. Exactly one converter: an unknown
`converter` value starts none, and the mux then refuses (ownership check fails closed).

  ros2 launch ~/f1tenth_uj/tools/real_car_tests/real_car_test.launch.py enable_real_actuation:=false
"""
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, LogInfo,
    OpaqueFunction, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import params as vp  # noqa: E402


def converter_cmd(script, method, brake_a, hold_s, params_file=''):
    """t1b_stop_converter command line; params_file (test-only yaml) must exist when given."""
    cmd = ['python3', '-u', script, '--ros-args', '-p', 'method:=%s' % method,
           '-p', 'brake_current_a:=%s' % brake_a, '-p', 'brake_hold_s:=%s' % hold_s]
    if params_file:
        path = os.path.expanduser(params_file)
        if not os.path.isfile(path):
            raise RuntimeError('converter_params_file not found: %s' % path)
        cmd += ['--params-file', path]
    return cmd


def mux_visibility_params(flag, p, manual='0.75'):
    """Mux MANUAL visibility parameters. t3_low_visibility:=true (T3 ONLY, Moatasem 22 Nov) turns on Zaid's
    manual-only reduced-visibility option with t3.low_visibility_manual_min_front_valid. manual_min_front_valid:=<f>
    (23 Nov, corridor teleop; run_test.py allows a lowered value for teleop at <= 0.3 m/s only) sets the MANUAL
    threshold directly, 0.10..0.75; below 0.75 it turns the reduced-visibility option on. Default 0.75 = standard.
    Not both. AUTO (0.90) and the 0.80 m obstacle gate are not touched. -> ['-p', ..., '-p', ...]"""
    flag = str(flag).strip().lower()
    if flag not in ('true', 'false'):
        raise RuntimeError('t3_low_visibility must be true or false, got %r' % flag)
    try:
        m = float(str(manual).strip())
    except ValueError:
        raise RuntimeError('manual_min_front_valid must be a number, got %r' % manual)
    if not (math.isfinite(m) and 0.10 - 1e-9 <= m <= 0.75 + 1e-9):
        raise RuntimeError('manual_min_front_valid %r outside 0.10..0.75' % manual)
    if flag == 'true' and m < 0.75 - 1e-9:
        raise RuntimeError('use t3_low_visibility:=true OR manual_min_front_valid:=<f>, not both')
    if flag == 'false':
        if m >= 0.75 - 1e-9:
            return ['-p', 'manual_allow_reduced_visibility:=false', '-p', 'manual_min_front_valid:=0.75']
        return ['-p', 'manual_allow_reduced_visibility:=true', '-p', 'manual_min_front_valid:=%.2f' % m]
    frac = float(vp.get(p, 't3.low_visibility_manual_min_front_valid'))
    if not 0.35 <= frac < 0.75:
        raise RuntimeError('t3.low_visibility_manual_min_front_valid %.2f outside 0.35..0.75' % frac)
    return ['-p', 'manual_allow_reduced_visibility:=true', '-p', 'manual_min_front_valid:=%.2f' % frac]


def mux_safety_params(mode, p, ps4, vis, max_speed, converter, stop_method):
    """Mux safety set (28 Nov). safety_mode:=autonomy (default: every mux gate, unchanged) or teleop (PS4 manual
    driving only, approved by Moatasem: the MANUAL front-visibility and 0.80 m obstacle gates only warn; the mux
    checks /ps4/joy itself; run_test.py --test teleop_ps4 only). Teleop REPLACES manual_min_front_valid /
    t3_low_visibility for the PS4 path (both refused with it; they stay for the keyboard runner), needs
    converter:=t1b stop_method:=brake, and its max_speed_mps defaults to ps4_teleop.yaml speed_default_mps (0.3).
    -> (mux '-p' list, max_speed_mps text, LogInfo text or None)."""
    m = str(mode).strip().lower()
    if m not in ('autonomy', 'teleop'):
        raise RuntimeError('safety_mode must be autonomy or teleop, got %r' % mode)
    ms = str(max_speed).strip()
    if m == 'autonomy':
        ms = ms or str(vp.get(p, 'caps.mux_default_max_speed_mps'))
        try:
            v = float(ms)
        except ValueError:
            raise RuntimeError('max_speed_mps must be a number, got %r' % ms)
        if not (math.isfinite(v) and 0.0 < v <= AUTONOMY_MAX_SPEED_CEILING + 1e-9):   # 13 Dec, = the mux ceiling
            raise RuntimeError('safety_mode:=autonomy: max_speed_mps %r refused: hard ceiling %.2f m/s'
                               % (ms, AUTONOMY_MAX_SPEED_CEILING))
        return ['-p', 'safety_mode:=autonomy'], ms, None
    if 'manual_allow_reduced_visibility:=true' in vis:
        raise RuntimeError('safety_mode:=teleop replaces manual_min_front_valid / t3_low_visibility for the PS4: '
                           'relaunch without them')
    if str(converter) != 't1b' or str(stop_method) != 'brake':
        raise RuntimeError('safety_mode:=teleop needs converter:=t1b stop_method:=brake (brake_current_a:=%s)'
                           % ps4['brake_current_a'])
    ms = ms or str(ps4['speed_default_mps'])
    try:
        v = float(ms)
    except ValueError:
        raise RuntimeError('max_speed_mps must be a number, got %r' % ms)
    ceil = min(3.0, float(ps4['speed_ceiling_mps']))   # = mux TELEOP_MAX_SPEED_CEILING (17 Dec 3.0; 6 Dec 2.5; was 1.5)
    if not (math.isfinite(v) and 0.0 < v <= ceil + 1e-9):
        raise RuntimeError('safety_mode:=teleop: max_speed_mps %r refused: hard ceiling %.2f m/s' % (ms, ceil))
    lat, dec = float(ps4['deadman_latency_s']), float(ps4['floor_decel_mps2'])
    d = v * lat + v * v / (2.0 * dec)
    log = ('SAFETY_MODE TELEOP (PS4 only, run_test.py --test teleop_ps4 --speed %s): mux front-visibility and 0.80 m '
           'obstacle gates only WARN; kept: arming, ownership, caps, deadman, stale /ps4/joy stop. Estimated stopping '
           'distance at %.2f m/s: %.2f m (v*%.2f + v^2/(2*%.1f)); braking floor-verified only at %.1f m/s.'
           % (ms, v, d, lat, dec, float(ps4['decel_verified_at_mps'])))
    return (['-p', 'safety_mode:=teleop', '-p', 'teleop_ps4_topic:=%s' % ps4['topic'],
             '-p', 'teleop_ps4_deadman_button:=%d' % int(ps4['deadman_button'])], ms, log)


ODOM_SOURCES = ('rf2o', 'ekf')
EKF_NODE = 'ekf_real_shadow_c1'        # config/real_car/ekf_real_shadow.yaml block (C1, recommended 21 Nov)


def odom_source_plan(source):
    """2 Dec: who owns odom -> base_link. -> dict(rf2o_publish_tf 'true' | 'false', ekf bool)."""
    s = str(source).strip().lower()
    if s not in ODOM_SOURCES:
        raise RuntimeError('odom_source must be rf2o or ekf, got %r' % source)
    return dict(rf2o_publish_tf='true' if s == 'rf2o' else 'false', ekf=s == 'ekf')


def slam_flag(flag):
    """11 Dec: slam:=true (default, live slam_toolbox as before) | false (race on a saved map: no slam_toolbox, no
    live /map, no map -> odom; session.sh race starts map_republisher.py for the mux's /map freshness gate)"""
    f = str(flag).strip().lower()
    if f not in ('true', 'false'):
        raise RuntimeError('slam must be true or false, got %r' % flag)
    return f


def autonomy_flag(flag, safety_mode):
    """enable_autonomous_actuation for the mux: 'true' / 'false'; true only with safety_mode autonomy (the mux
    refuses teleop + AUTO too; refused here first, with a clear message)."""
    f = str(flag).strip().lower()
    if f not in ('true', 'false'):
        raise RuntimeError('enable_autonomous_actuation must be true or false, got %r' % flag)
    if f == 'true' and str(safety_mode).strip().lower() != 'autonomy':
        raise RuntimeError('enable_autonomous_actuation:=true needs safety_mode:=autonomy (every mux gate)')
    return f


AUTO_LOW_VISIBILITY_CAP = 0.30           # = mux AUTO_LOW_VISIBILITY_MAX_SPEED (default cap)
AUTO_LOW_VISIBILITY_CAP_CEILING = 3.00   # = mux AUTO_LOW_VISIBILITY_MAX_SPEED_CEILING (0.70 5 Dec; 1.50 6 Dec; 2.00 13 Dec; 3.00 17 Dec)
AUTONOMY_MAX_SPEED_CEILING = 3.0         # = mux MAX_SPEED_CEILING (13 Dec 2.0; 17 Dec 3.0: race 2.0 / 2.5 / 3.0 --profile only; session.sh enforces)


def auto_low_visibility_cap(cap_txt):
    """5 Dec: launch auto_low_visibility_max_speed_mps. Empty = not passed (mux default 0.30) -> (0.30, []);
    a value in (0, 3.00] (17 Dec; 2.00 13 Dec; was 1.50) -> (value, mux '-p' list, as a float: a ROS double parameter refuses
    an integer)."""
    t = str(cap_txt).strip()
    if not t:
        return AUTO_LOW_VISIBILITY_CAP, []
    try:
        v = float(t)
    except ValueError:
        raise RuntimeError('auto_low_visibility_max_speed_mps must be a number, got %r' % cap_txt)
    if not (math.isfinite(v) and 0.0 < v <= AUTO_LOW_VISIBILITY_CAP_CEILING):
        raise RuntimeError('auto_low_visibility_max_speed_mps %r outside (0, %.2f]'
                           % (cap_txt, AUTO_LOW_VISIBILITY_CAP_CEILING))
    return v, ['-p', 'auto_low_visibility_max_speed_mps:=%.3f' % v]


def guard_speed_params(txt):
    """6 Dec: launch guard_speed_dependent (default false = nothing passed, the mux's 0.80 m guard unchanged); true =
    mux guard_speed_dependent:=true (swept travel max(0.80, v 0.1 + v^2/2 + 0.15)). -> mux '-p' list"""
    t = str(txt).strip().lower()
    if t in ('', 'false'):
        return []
    if t == 'true':
        return ['-p', 'guard_speed_dependent:=true']
    raise RuntimeError('guard_speed_dependent must be true or false, got %r' % txt)


GUARD_DECEL_RANGE = (1.0, 5.0)   # 13 Dec: launch guard_decel_mps2 (= the mux's own range)


def guard_decel_params(txt, speed_dependent_txt):
    """13 Dec: launch guard_decel_mps2. Empty (default) = nothing passed (mux 1.0, unchanged); a value in [1.0, 5.0] =
    mux guard_decel_mps2 (a float), only with guard_speed_dependent:=true. -> mux '-p' list"""
    t = str(txt).strip()
    if not t:
        return []
    try:
        v = float(t)
    except ValueError:
        raise RuntimeError('guard_decel_mps2 must be a number, got %r' % txt)
    if not (math.isfinite(v) and GUARD_DECEL_RANGE[0] <= v <= GUARD_DECEL_RANGE[1]):
        raise RuntimeError('guard_decel_mps2 %r outside [%.1f, %.1f]' % (txt, GUARD_DECEL_RANGE[0], GUARD_DECEL_RANGE[1]))
    if str(speed_dependent_txt).strip().lower() != 'true':
        raise RuntimeError('guard_decel_mps2 needs guard_speed_dependent:=true')
    return ['-p', 'guard_decel_mps2:=%.3f' % v]


def ekf_degeneracy_args(txt):
    """6 Dec: launch ekf_degeneracy_mode (default false = ekf_shadow_inputs.py started exactly as before); true =
    --degeneracy-mode (RF2O vx de-weighted while /scan is forward-degenerate). Only with odom_source:=ekf."""
    t = str(txt).strip().lower()
    if t in ('', 'false'):
        return []
    if t == 'true':
        return ['--degeneracy-mode']
    raise RuntimeError('ekf_degeneracy_mode must be true or false, got %r' % txt)


GUARD_IMPLS = ('python', 'cpp')
IMU_IMPLS = ('python', 'cpp')


def guard_impl_params(txt):
    """14 Dec: launch guard_impl python (default: nothing passed, the mux's numpy guard) | cpp = mux guard_impl:=cpp
    (f1tenth_guard_cpp core, bit-identical; the mux refuses to start if the library is missing). -> mux '-p' list"""
    t = str(txt).strip().lower()
    if t in ('', 'python'):
        return []
    if t == 'cpp':
        return ['-p', 'guard_impl:=cpp']
    raise RuntimeError('guard_impl must be python or cpp, got %r' % txt)


GUARD_LENGTH_MODES = ('fixed', 'brake_table')
GUARD_PATH_SOURCES = ('arc', 'plan')
BRAKE_TABLE_YAML = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'config', 'real_car',
                                'brake_table.yaml')


def guard_length_params(mode_txt, source_txt, current_txt, table_txt=''):
    """17 Dec G1 / G2: launch guard_length_mode fixed (default: nothing passed, the mux's 0.80 m / speed-dependent
    guard) | brake_table (+ guard_brake_table = config/real_car/brake_table.yaml unless given, guard_brake_current_a
    = guard_brake_current_a, default 5.0); guard_path_source arc (default, nothing passed) | plan (needs brake_table).
    -> mux '-p' list"""
    m = str(mode_txt).strip().lower() or 'fixed'
    src = str(source_txt).strip().lower() or 'arc'
    if m not in GUARD_LENGTH_MODES:
        raise RuntimeError('guard_length_mode must be fixed or brake_table, got %r' % mode_txt)
    if src not in GUARD_PATH_SOURCES:
        raise RuntimeError('guard_path_source must be arc or plan, got %r' % source_txt)
    if src == 'plan' and m != 'brake_table':
        raise RuntimeError('guard_path_source:=plan needs guard_length_mode:=brake_table')
    if m == 'fixed':
        if str(current_txt).strip() not in ('', '5', '5.0'):
            raise RuntimeError('guard_brake_current_a only with guard_length_mode:=brake_table')
        return []
    try:
        a = float(str(current_txt).strip() or '5.0')
    except ValueError:
        raise RuntimeError('guard_brake_current_a must be a number, got %r' % current_txt)
    table = os.path.realpath(os.path.expanduser(str(table_txt).strip() or BRAKE_TABLE_YAML))
    if not os.path.isfile(table):
        raise RuntimeError('guard brake table not found: %s' % table)
    out = ['-p', 'guard_length_mode:=brake_table', '-p', 'guard_brake_table:=%s' % table,
           '-p', 'guard_brake_current_a:=%.1f' % a]
    return out + (['-p', 'guard_path_source:=plan'] if src == 'plan' else [])


def mux_forward_params(txt):
    """14 Dec: launch mux_forward_on_arrival false (default: nothing passed, 20 Hz timer only) | true = mux
    forward_on_arrival:=true (a driver command runs the mux tick at once, at most 50 / s). -> mux '-p' list"""
    t = str(txt).strip().lower()
    if t in ('', 'false'):
        return []
    if t == 'true':
        return ['-p', 'forward_on_arrival:=true']
    raise RuntimeError('mux_forward_on_arrival must be true or false, got %r' % txt)


def imu_impl_arg(txt):
    """14 Dec: launch imu_impl python (default) | cpp -> the imu.launch.py argument"""
    t = str(txt).strip().lower() or 'python'
    if t not in IMU_IMPLS:
        raise RuntimeError('imu_impl must be python or cpp, got %r' % txt)
    return t


EKF_INPUTS_IMPLS = ('python', 'cpp')
EKF_INPUTS_RESPAWN_DELAY_S = 0.5


def ekf_inputs_plan(impl_txt, degeneracy_txt):
    """14 Dec: launch ekf_inputs python (default: ekf_shadow_inputs.py exactly as before) | cpp (package
    f1tenth_ekf_inputs, ekf_inputs_node, node name ekf_shadow_inputs: same topics, types, frames, QoS). cpp +
    ekf_degeneracy_mode:=true refused (degeneracy_mode is not ported). -> dict(impl, python_args)."""
    impl = str(impl_txt).strip().lower() or 'python'
    if impl not in EKF_INPUTS_IMPLS:
        raise RuntimeError('ekf_inputs must be python or cpp, got %r' % impl_txt)
    deg = ekf_degeneracy_args(degeneracy_txt)
    if impl == 'cpp' and deg:
        raise RuntimeError('ekf_inputs:=cpp with ekf_degeneracy_mode:=true refused: degeneracy_mode is not ported to '
                           'the C++ node (use ekf_inputs:=python for it)')
    return dict(impl=impl, python_args=deg)


def new_launch_id():
    """14 Dec: one id per launch (the C++ EKF input node reuses its still calibration only after a respawn inside
    the same launch, i.e. same launch_id)."""
    import time
    import uuid
    return '%s_%d_%s' % (time.strftime('%Y%m%d_%H%M%S'), os.getpid(), uuid.uuid4().hex[:8])


def auto_low_visibility_flag(flag, safety_mode, max_speed_txt, cap_txt=''):
    """3 Dec: mux auto_low_visibility_test 'true' / 'false'. true only with safety_mode autonomy and a GIVEN
    max_speed_mps <= the cap (5 Dec: auto_low_visibility_max_speed_mps, empty = 0.30; never above 3.00, 17 Dec). The mux
    refuses the same; refused here first with a clear message; the autonomy default cap 0.35 is refused."""
    cap = auto_low_visibility_cap(cap_txt)[0]
    f = str(flag).strip().lower()
    if f not in ('true', 'false'):
        raise RuntimeError('auto_low_visibility_test must be true or false, got %r' % flag)
    if f == 'false':
        return f
    if str(safety_mode).strip().lower() != 'autonomy':
        raise RuntimeError('auto_low_visibility_test:=true needs safety_mode:=autonomy')
    try:
        v = float(max_speed_txt)
    except ValueError:
        raise RuntimeError('auto_low_visibility_test:=true needs max_speed_mps <= %.2f, got %r' % (cap, max_speed_txt))
    if not (math.isfinite(v) and 0.0 < v <= cap):
        raise RuntimeError('auto_low_visibility_test:=true needs max_speed_mps <= %.2f '
                           '(auto_low_visibility_max_speed_mps), got %r' % (cap, max_speed_txt))
    return f


def mux_steer_side_params(left, right):
    """2 Dec: optional per-side mux steering caps (launch max_steer_left_rad / max_steer_right_rad; empty = not set =
    max_steer_rad on that side). Each 0 < v <= 0.40 (mux ceiling); passed as floats (a ROS double parameter refuses an
    integer). -> mux arguments."""
    out = []
    for name, text in (('max_steer_left_rad', left), ('max_steer_right_rad', right)):
        text = str(text).strip()
        if not text:
            continue
        try:
            v = float(text)
        except ValueError:
            raise RuntimeError('%s must be a number, got %r' % (name, text))
        if not (math.isfinite(v) and 0.0 < v <= 0.40):
            raise RuntimeError('%s %r outside (0, 0.40]' % (name, text))
        out += ['-p', '%s:=%.3f' % (name, v)]
    return out


def self_test():
    p0, ps4 = vp.load(), vp.load_ps4()
    std = ['-p', 'manual_allow_reduced_visibility:=false', '-p', 'manual_min_front_valid:=0.75']
    low = ['-p', 'manual_allow_reduced_visibility:=true', '-p', 'manual_min_front_valid:=0.10']
    assert mux_safety_params('autonomy', p0, ps4, std, '', 'ackermann_to_vesc', 'speed0') == (
        ['-p', 'safety_mode:=autonomy'], '0.35', None)                   # default: unchanged caps, every gate
    assert mux_safety_params('autonomy', p0, ps4, low, '0.3', 't1b', 'brake')[1] == '0.3'
    tp, tms, tlog = mux_safety_params('teleop', p0, ps4, std, '', 't1b', 'brake')
    assert tp == ['-p', 'safety_mode:=teleop', '-p', 'teleop_ps4_topic:=/ps4/joy', '-p',
                  'teleop_ps4_deadman_button:=5'] and tms == '0.3', (tp, tms)
    assert '0.12 m' in tlog and 'floor-verified only at 0.5 m/s' in tlog, tlog
    assert '1.62 m' in mux_safety_params('teleop', p0, ps4, std, '1.5', 't1b', 'brake')[2]
    assert mux_safety_params('teleop', p0, ps4, std, '2.5', 't1b', 'brake')[1] == '2.5'   # 6 Dec teleop ceiling
    assert mux_safety_params('teleop', p0, ps4, std, '3.0', 't1b', 'brake')[1] == '3.0'   # 17 Dec teleop ceiling 3.0
    assert mux_safety_params('autonomy', p0, ps4, low, '2.0', 't1b', 'brake')[1] == '2.0'  # 13 Dec autonomy ceiling
    assert mux_safety_params('autonomy', p0, ps4, low, '2.5', 't1b', 'brake')[1] == '2.5'  # 17 Dec autonomy ceiling 3.0
    assert mux_safety_params('autonomy', p0, ps4, low, '3.0', 't1b', 'brake')[1] == '3.0'
    for bad_ms in ('3.01', '3.5', '0', 'x', 'nan'):
        try:
            mux_safety_params('autonomy', p0, ps4, low, bad_ms, 't1b', 'brake')
            raise AssertionError('autonomy max_speed_mps %r accepted' % bad_ms)
        except RuntimeError:
            pass
    for args_, why in ((('fast', std, '', 't1b', 'brake'), 'autonomy or teleop'),
                       (('teleop', low, '', 't1b', 'brake'), 'replaces manual_min_front_valid'),
                       (('teleop', std, '', 'ackermann_to_vesc', 'speed0'), 'converter:=t1b'),
                       (('teleop', std, '', 't1b', 'current0'), 'stop_method:=brake'),
                       (('teleop', std, '3.01', 't1b', 'brake'), 'hard ceiling'),
                       (('teleop', std, 'x', 't1b', 'brake'), 'number')):
        try:
            mux_safety_params(args_[0], p0, ps4, *args_[1:])
            raise AssertionError(why)
        except RuntimeError as exc:
            assert why in str(exc), (why, exc)
    a = converter_cmd('c.py', 'brake', '5.0', '2.0')
    assert a == ['python3', '-u', 'c.py', '--ros-args', '-p', 'method:=brake', '-p', 'brake_current_a:=5.0',
                 '-p', 'brake_hold_s:=2.0'], a
    f = str(vp.CONFIG / 't1b_converter_t4_offset0358.yaml')
    b = converter_cmd('c.py', 'brake', '5.0', '2.0', f)
    assert b[:len(a)] == a and b[len(a):] == ['--params-file', f], b
    try:
        converter_cmd('c.py', 'brake', '5.0', '2.0', '/nonexistent.yaml')
        raise AssertionError('missing params file accepted')
    except RuntimeError:
        pass
    p = vp.load()
    assert mux_visibility_params('false', p) == ['-p', 'manual_allow_reduced_visibility:=false',
                                                 '-p', 'manual_min_front_valid:=0.75']
    assert mux_visibility_params('True', p) == ['-p', 'manual_allow_reduced_visibility:=true',
                                                '-p', 'manual_min_front_valid:=0.35']
    assert mux_visibility_params('false', p, '0.10') == ['-p', 'manual_allow_reduced_visibility:=true',
                                                         '-p', 'manual_min_front_valid:=0.10']
    assert mux_visibility_params('false', p, '0.75')[1] == 'manual_allow_reduced_visibility:=false'
    for bad_m, flag_ in (('0.05', 'false'), ('0.9', 'false'), ('nan', 'false'), ('x', 'false'), ('0.10', 'true')):
        try:
            mux_visibility_params(flag_, p, bad_m)
            raise AssertionError('manual_min_front_valid %r (t3 %s) accepted' % (bad_m, flag_))
        except RuntimeError:
            pass
    for bad in ('yes', '', '1'):
        try:
            mux_visibility_params(bad, p)
            raise AssertionError('t3_low_visibility %r accepted' % bad)
        except RuntimeError:
            pass
    assert mux_steer_side_params('', '') == []
    assert mux_steer_side_params('0.349', ' 0.315 ') == ['-p', 'max_steer_left_rad:=0.349', '-p',
                                                         'max_steer_right_rad:=0.315']
    assert mux_steer_side_params('', '1e-1') == ['-p', 'max_steer_right_rad:=0.100']
    for bad_l, bad_r in (('0', ''), ('0.41', ''), ('', 'nan'), ('x', ''), ('-0.3', '')):
        try:
            mux_steer_side_params(bad_l, bad_r)
            raise AssertionError('side caps %r / %r accepted' % (bad_l, bad_r))
        except RuntimeError:
            pass
    assert auto_low_visibility_flag('false', 'teleop', '') == 'false'
    assert auto_low_visibility_flag(' True ', 'autonomy', '0.3') == 'true'
    assert auto_low_visibility_flag('true', 'autonomy', '0.15') == 'true'
    for args_ in (('yes', 'autonomy', '0.3'), ('true', 'teleop', '0.3'), ('true', 'autonomy', '0.35'),
                  ('true', 'autonomy', ''), ('true', 'autonomy', 'nan'), ('true', 'autonomy', '0.31')):
        try:
            auto_low_visibility_flag(*args_)
            raise AssertionError('auto_low_visibility_test accepted: %r' % (args_,))
        except RuntimeError:
            pass
    assert mux_safety_params('autonomy', p0, ps4, std, '', 'ackermann_to_vesc', 'speed0')[1] == '0.35'  # -> refused
    # 5 Dec cap: empty = 0.30 and nothing passed; 0.5 / 0.7 accepted only with the cap given; 0.71 refused
    assert guard_speed_params('') == [] and guard_speed_params('false') == [] and guard_speed_params(' True ') == [
        '-p', 'guard_speed_dependent:=true']
    assert ekf_degeneracy_args('false') == [] and ekf_degeneracy_args('') == [] and ekf_degeneracy_args(
        'true') == ['--degeneracy-mode']
    try:
        ekf_degeneracy_args('1')
        raise AssertionError('ekf_degeneracy_mode 1 accepted')
    except RuntimeError:
        pass
    # 14 Dec: ekf_inputs python (default, args as before) | cpp; cpp + degeneracy refused; launch ids differ
    assert ekf_inputs_plan('', 'false') == dict(impl='python', python_args=[])
    assert ekf_inputs_plan('python', 'true') == dict(impl='python', python_args=['--degeneracy-mode'])
    assert ekf_inputs_plan(' CPP ', 'false') == dict(impl='cpp', python_args=[])
    for bad in (('cpp', 'true'), ('rust', 'false'), ('cpp', 'maybe')):
        try:
            ekf_inputs_plan(*bad)
            raise AssertionError('ekf_inputs %r accepted' % (bad,))
        except RuntimeError:
            pass
    assert new_launch_id() != new_launch_id()
    print('PASS: 14 Dec ekf_inputs: python default (ekf_shadow_inputs.py args unchanged), cpp; cpp +')
    print('      ekf_degeneracy_mode:=true and other values refused; a new launch_id per launch.')
    try:
        guard_speed_params('yes')
        raise AssertionError('guard_speed_dependent yes accepted')
    except RuntimeError:
        pass
    # 13 Dec guard_decel_mps2: empty = nothing passed; 2.2 with guard_speed_dependent true; refused otherwise
    assert guard_decel_params('', 'false') == [] and guard_decel_params(' ', 'true') == []
    assert guard_decel_params('2.2', 'true') == ['-p', 'guard_decel_mps2:=2.200']
    assert guard_decel_params('1', 'true') == ['-p', 'guard_decel_mps2:=1.000']
    for bad in (('2.2', 'false'), ('2.2', ''), ('0.9', 'true'), ('5.1', 'true'), ('x', 'true'), ('nan', 'true')):
        try:
            guard_decel_params(*bad)
            raise AssertionError('guard_decel_mps2 accepted %r' % (bad,))
        except RuntimeError:
            pass
    assert auto_low_visibility_cap('') == (0.30, []) and auto_low_visibility_cap('  ') == (0.30, [])
    assert auto_low_visibility_cap('0.7') == (0.7, ['-p', 'auto_low_visibility_max_speed_mps:=0.700'])
    assert auto_low_visibility_cap('1e-1')[1] == ['-p', 'auto_low_visibility_max_speed_mps:=0.100']
    assert auto_low_visibility_flag('true', 'autonomy', '0.5', '0.5') == 'true'
    assert auto_low_visibility_flag('true', 'autonomy', '0.7', '0.7') == 'true'
    assert auto_low_visibility_flag('true', 'autonomy', '0.3', '0.7') == 'true'
    assert auto_low_visibility_flag('false', 'autonomy', '1.0', '0.7') == 'false'
    assert auto_low_visibility_flag('true', 'autonomy', '1.0', '1.0') == 'true'          # 6 Dec ceiling 1.50
    assert auto_low_visibility_flag('true', 'autonomy', '1.5', '1.5') == 'true'
    assert auto_low_visibility_flag('true', 'autonomy', '2.0', '2.0') == 'true'          # 13 Dec ceiling 2.00
    assert auto_low_visibility_cap('2.0')[0] == 2.0
    assert auto_low_visibility_flag('true', 'autonomy', '2.5', '2.5') == 'true'          # 17 Dec ceiling 3.00
    assert auto_low_visibility_flag('true', 'autonomy', '3.0', '3.0') == 'true'
    assert auto_low_visibility_cap('3.0')[0] == 3.0
    for args_ in (('true', 'autonomy', '0.5', ''), ('true', 'autonomy', '0.7', ''), ('true', 'autonomy', '0.71', '0.7'),
                  ('true', 'autonomy', '0.7', '0.5'), ('true', 'autonomy', '0.3', '3.1'),
                  ('true', 'autonomy', '0.3', '3.01'), ('true', 'autonomy', '0.3', '0'), ('true', 'autonomy', '0.3', 'x'),
                  ('true', 'autonomy', '0.3', 'nan'), ('true', 'teleop', '0.5', '0.7'), ('true', 'autonomy', '1.01', '1.0'),
                  ('false', 'autonomy', '0.3', '3.01'), ('true', 'autonomy', '2.0', '1.5')):
        try:
            auto_low_visibility_flag(*args_)
            raise AssertionError('auto_low_visibility_test / cap accepted: %r' % (args_,))
        except RuntimeError:
            pass
    print('PASS: auto_low_visibility_test default false; true only with safety_mode autonomy and max_speed_mps <= 0.3')
    print('      (0.35 default / 0.31 / empty / teleop / bad value refused).')
    print('PASS: auto_low_visibility_max_speed_mps empty = 0.30, not passed to the mux; 0.5 / 0.7 accepted only with')
    print('      the cap given (passed as a float); above the cap / cap above 3.00 / 0 / x / nan refused (also with the mode')
    print('      off); 1.0 / 1.5 / 2.0 / 2.5 / 3.0 accepted at their cap (17 Dec ceiling 3.00, = the mux); guard_speed_dependent false = not')
    print('      passed, true = mux guard_speed_dependent:=true, other values refused; ekf_degeneracy_mode false = EKF inputs')
    print('      started as before, true = --degeneracy-mode, other values refused.')
    print('PASS: 17 Dec: autonomy max_speed_mps ceiling 3.0 (2.0 / 2.5 / 3.0 accepted, 3.01 / 3.5 / 0 / x / nan refused;')
    print('      teleop ceiling 3.0, 3.01 refused); low-visibility cap ceiling 3.00; guard_decel_mps2 empty = not passed, [1.0, 5.0] only with')
    print('      guard_speed_dependent true, else refused.')
    assert odom_source_plan('rf2o') == dict(rf2o_publish_tf='true', ekf=False)
    assert odom_source_plan(' EKF ') == dict(rf2o_publish_tf='false', ekf=True)
    assert autonomy_flag('false', 'teleop') == 'false' and autonomy_flag('True', 'autonomy') == 'true'
    for bad in (lambda: odom_source_plan('vesc'), lambda: autonomy_flag('yes', 'autonomy'),
                lambda: autonomy_flag('true', 'teleop')):
        try:
            bad()
            raise AssertionError('accepted')
        except RuntimeError:
            pass
    assert slam_flag('true') == 'true' and slam_flag(' False ') == 'false'
    try:
        slam_flag('no')
        raise AssertionError('slam no accepted')
    except RuntimeError:
        pass
    # 14 Dec: guard_impl / mux_forward_on_arrival / imu_impl (defaults = nothing passed / python)
    assert guard_impl_params('') == [] and guard_impl_params('python') == []
    assert guard_impl_params(' CPP ') == ['-p', 'guard_impl:=cpp']
    assert mux_forward_params('') == [] and mux_forward_params('false') == []
    assert mux_forward_params('true') == ['-p', 'forward_on_arrival:=true']
    assert imu_impl_arg('') == 'python' and imu_impl_arg('cpp') == 'cpp'
    for bad in (lambda: guard_impl_params('numpy'), lambda: mux_forward_params('yes'), lambda: imu_impl_arg('c')):
        try:
            bad()
            raise AssertionError('accepted')
        except RuntimeError:
            pass
    import importlib.util
    spec = importlib.util.spec_from_file_location('imu_launch', os.path.join(
        os.path.dirname(os.path.realpath(__file__)), '..', '..', 'src', 'hardware', 'imu_driver', 'launch',
        'imu.launch.py'))
    il = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(il)
    for impl, pkg, exe in (('', 'f1tenth_imu', 'bmi160_node'), ('python', 'f1tenth_imu', 'bmi160_node'),
                           ('cpp', 'f1tenth_imu_cpp', 'bmi160_node_cpp')):
        _, n = il.imu_node(impl)
        assert (n.node_package, n.node_executable) == (pkg, exe), (impl, n.node_package, n.node_executable)
    try:
        il.imu_node('rust')
        raise AssertionError('imu_impl rust accepted')
    except RuntimeError:
        pass
    # 17 Dec G1 / G2: guard_length_mode / guard_path_source (defaults = nothing passed)
    assert guard_length_params('', '', '') == [] and guard_length_params('fixed', 'arc', '') == []
    bt = guard_length_params('brake_table', '', '15')
    assert bt[:2] == ['-p', 'guard_length_mode:=brake_table'] and bt[-1] == 'guard_brake_current_a:=15.0', bt
    assert bt[3].endswith('config/real_car/brake_table.yaml') and os.path.isfile(bt[3].split(':=', 1)[1])
    assert guard_length_params('brake_table', 'plan', '')[-2:] == ['-p', 'guard_path_source:=plan']
    assert 'guard_brake_current_a:=5.0' in guard_length_params('brake_table', 'arc', '')
    for bad in (('fast', '', ''), ('', 'map', ''), ('fixed', 'plan', ''), ('fixed', '', '15'),
                ('brake_table', '', 'x'), ('brake_table', '', '5', '/nonexistent.yaml')):
        try:
            guard_length_params(*bad)
            raise AssertionError('guard length accepted %r' % (bad,))
        except RuntimeError:
            pass
    print('PASS: 17 Dec guard_length_mode fixed (default, not passed) / brake_table (+ brake_table.yaml + current, '
          'default 5.0 A); guard_path_source arc (default) / plan (only with brake_table); bad values refused.')
    print('PASS: 14 Dec guard_impl python (default, not passed) / cpp -> mux guard_impl:=cpp; mux_forward_on_arrival '
          'false (default, not passed) / true -> forward_on_arrival:=true; imu_impl python (f1tenth_imu bmi160_node, '
          'default) / cpp (f1tenth_imu_cpp bmi160_node_cpp), node name bmi160 in both; other values refused.')
    print('PASS: slam true (default, live slam_toolbox) / false (no SLAM, race on a saved map), other values refused.')
    print('PASS: odom_source rf2o (RF2O TF) / ekf (RF2O without TF + C1 EKF with TF), other values refused;')
    print('      enable_autonomous_actuation true only with safety_mode autonomy.')
    print('PASS: t1b converter command line, with and without the test params file; missing file refused.')
    print('      Per-side mux steering caps: empty = not passed, 0.349 / 0.315 -> floats, 0 / 0.41 / nan / x refused.')
    print('      Mux visibility: standard 0.75, t3_low_visibility:=true -> reduced 0.35 (vehicle_params), bad flag refused;')
    print('      manual_min_front_valid:=0.10 -> reduced 0.10, outside 0.10..0.75 / with t3_low_visibility refused.')
    print('      safety_mode: autonomy default (caps 0.35 default, every gate); teleop -> mux PS4 parameters, max speed')
    print('      default 0.3, stopping estimate 0.12 / 1.62 m logged; teleop + low visibility / no t1b brake / 2.6 m/s /')
    print('      bad value refused.')
    print('      No ROS node started; nothing published.')


def generate_launch_description():
    p = vp.load()
    bringup = get_package_share_directory('f1tenth_bringup')
    imu_share = get_package_share_directory('f1tenth_imu')
    cfg = str(vp.CONFIG)
    enable_real = LaunchConfiguration('enable_real_actuation')
    max_speed = LaunchConfiguration('max_speed_mps')
    max_steer = LaunchConfiguration('max_steer_rad')
    vesc_yaml = LaunchConfiguration('vesc_yaml')
    converter = LaunchConfiguration('converter')

    def converter_is(name):
        return IfCondition(PythonExpression(["'", converter, "' == '%s'" % name]))

    def observation_actions(context):
        plan = odom_source_plan(LaunchConfiguration('odom_source').perform(context))
        slam = slam_flag(LaunchConfiguration('slam').perform(context))
        acts = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'observe_only.launch.py')),
            launch_arguments={'enable_vesc': 'false', 'enable_slam_loop_closing': 'false',
                              'rf2o_publish_tf': plan['rf2o_publish_tf'], 'enable_slam': slam}.items(),
        )]
        if slam == 'false':
            acts.append(LogInfo(msg='SLAM OFF (slam:=false): no slam_toolbox, no live /map, no map -> odom. The mux '
                                    'needs /map younger than 8 s for AUTO: start map_republisher.py on the saved '
                                    'map (session.sh race does).'))
        if plan['ekf']:
            here = os.path.dirname(os.path.realpath(__file__))
            acts += [
                LogInfo(msg='ODOM SOURCE EKF (C1): odom -> base_link from ekf_node %s (VESC + gyro + RF2O vx); '
                            'RF2O publishes /odom_rf2o without TF. Keep the car STILL ~3 s after start (gyro '
                            'calibration in ekf_shadow_inputs.py).' % EKF_NODE),
            ]
            # 14 Dec: ekf_inputs python (default) | cpp; respawn 0.5 s in both modes (the 12 / 13 Dec lock-ups were
            # this node stopping); cpp reuses its still calibration only after a respawn (same launch_id)
            ei = ekf_inputs_plan(LaunchConfiguration('ekf_inputs').perform(context),
                                 LaunchConfiguration('ekf_degeneracy_mode').perform(context))
            if ei['impl'] == 'cpp':
                lid = new_launch_id()
                gain = float(vp.get(p, 'drivetrain.speed_to_erpm_gain'))
                acts += [
                    LogInfo(msg='EKF INPUTS cpp (14 Dec): f1tenth_ekf_inputs/ekf_inputs_node as ekf_shadow_inputs, '
                                'speed_to_erpm_gain %.1f, launch_id %s; respawn after %.1f s if it exits (calibration '
                                'reused after a respawn only).' % (gain, lid, EKF_INPUTS_RESPAWN_DELAY_S)),
                    Node(package='f1tenth_ekf_inputs', executable='ekf_inputs_node', name='ekf_shadow_inputs',
                         output='screen', parameters=[{'speed_to_erpm_gain': gain, 'launch_id': lid}],
                         respawn=True, respawn_delay=EKF_INPUTS_RESPAWN_DELAY_S),
                ]
            else:
                acts += [
                    LogInfo(msg='EKF INPUTS python (default): ekf_shadow_inputs.py; respawn after %.1f s if it exits '
                                '(14 Dec; a respawn calibrates again: car still ~3 s).' % EKF_INPUTS_RESPAWN_DELAY_S),
                    ExecuteProcess(cmd=['python3', '-u', os.path.join(here, 'ekf_shadow_inputs.py')]
                                   + ei['python_args'],
                                   output='screen', respawn=True, respawn_delay=EKF_INPUTS_RESPAWN_DELAY_S),
                ]
            acts += [
                Node(package='robot_localization', executable='ekf_node', name=EKF_NODE, output='screen',
                     parameters=[os.path.join(cfg, 'ekf_real_shadow.yaml'), {'publish_tf': True}],
                     remappings=[('odometry/filtered', '/ekf/odom')]),
            ]
        return acts
    observation = OpaqueFunction(function=observation_actions)

    def imu_actions(context):
        # 14 Dec: imu_impl python (default, the f1tenth_imu node as before) | cpp (f1tenth_imu_cpp)
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(imu_share, 'launch', 'imu.launch.py')),
            launch_arguments={'imu_impl': imu_impl_arg(LaunchConfiguration('imu_impl').perform(context))}.items())]
    imu = OpaqueFunction(function=imu_actions)

    # PROVISIONAL pose (vehicle_params.yaml imu.status); sole owner of this TF edge.
    imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_imu_link',
        arguments=[
            '--x', str(vp.get(p, 'imu.x_m')), '--y', str(vp.get(p, 'imu.y_m')),
            '--z', str(vp.get(p, 'imu.z_m')), '--roll', str(vp.get(p, 'imu.roll_rad')),
            '--pitch', str(vp.get(p, 'imu.pitch_rad')), '--yaw', str(vp.get(p, 'imu.yaw_rad')),
            '--frame-id', vp.get(p, 'frames.base_link'),
            '--child-frame-id', vp.get(p, 'frames.imu'),
        ],
    )

    vesc_driver = Node(
        package='vesc_driver',
        executable='vesc_driver_node',
        name='vesc_driver',
        output='screen',
        parameters=[vesc_yaml],
    )

    # Fail closed if the serial VESC driver exits (same rule as real_integrated.launch.py).
    vesc_exit_shutdown = RegisterEventHandler(OnProcessExit(
        target_action=vesc_driver,
        on_exit=[LogInfo(msg='FATAL: vesc_driver exited; stopping the test stack.'),
                 EmitEvent(event=Shutdown(reason='vesc_driver exited'))],
    ))

    vesc_odom = Node(
        package='vesc_ackermann',
        executable='vesc_to_odom_node',
        name='vesc_to_odom_node',
        output='screen',
        parameters=[os.path.join(cfg, 'vesc_to_odom_real.yaml')],
        remappings=[('odom', '/odom_vesc_observe')],
    )

    ackermann_to_vesc = Node(
        package='vesc_ackermann',
        executable='ackermann_to_vesc_node',
        name='ackermann_to_vesc_node',
        output='screen',
        parameters=[os.path.join(cfg, 'ackermann_to_vesc_real.yaml')],
        remappings=[('ackermann_cmd', '/drive')],
        condition=converter_is('ackermann_to_vesc'),
    )

    # T1b only: replaces ackermann_to_vesc (never both). Use with vesc_t1b_erpm*.yaml.
    def t1b_converter_actions(context):
        if LaunchConfiguration('converter').perform(context) != 't1b':
            return []
        return [ExecuteProcess(cmd=converter_cmd(
            os.path.join(os.path.dirname(os.path.realpath(__file__)), 't1b_stop_converter.py'),
            *[LaunchConfiguration(k).perform(context) for k in (
                'stop_method', 'brake_current_a', 'brake_hold_s', 'converter_params_file')]),
            output='screen')]
    t1b_converter = OpaqueFunction(function=t1b_converter_actions)

    def mux_actions(context):
        vis = mux_visibility_params(LaunchConfiguration('t3_low_visibility').perform(context), p,
                                    LaunchConfiguration('manual_min_front_valid').perform(context))
        safety, speed_txt, safety_log = mux_safety_params(
            LaunchConfiguration('safety_mode').perform(context), p, vp.load_ps4(), vis, max_speed.perform(context),
            converter.perform(context), LaunchConfiguration('stop_method').perform(context))
        cap_txt = LaunchConfiguration('auto_low_visibility_max_speed_mps').perform(context)
        lowvis = auto_low_visibility_flag(LaunchConfiguration('auto_low_visibility_test').perform(context),
                                          LaunchConfiguration('safety_mode').perform(context), speed_txt, cap_txt)
        cap, cap_params = auto_low_visibility_cap(cap_txt)
        acts = [ExecuteProcess(
            cmd=['python3', '-u', os.path.join(bringup, 'python_nodes', 'physical_drive_mux.py'),
                 '--ros-args',
                 '-p', 'enable_real_actuation:=%s' % enable_real.perform(context),
                 '-p', 'enable_autonomous_actuation:=%s' % autonomy_flag(
                     LaunchConfiguration('enable_autonomous_actuation').perform(context),
                     LaunchConfiguration('safety_mode').perform(context))] + vis + safety + [
                 '-p', 'auto_low_visibility_test:=%s' % lowvis] + cap_params + guard_speed_params(
                     LaunchConfiguration('guard_speed_dependent').perform(context)) + guard_decel_params(
                     LaunchConfiguration('guard_decel_mps2').perform(context),
                     LaunchConfiguration('guard_speed_dependent').perform(context)) + guard_impl_params(
                     LaunchConfiguration('guard_impl').perform(context)) + guard_length_params(
                     LaunchConfiguration('guard_length_mode').perform(context),
                     LaunchConfiguration('guard_path_source').perform(context),
                     LaunchConfiguration('guard_brake_current_a').perform(context),
                     LaunchConfiguration('guard_brake_table').perform(context)) + mux_forward_params(
                     LaunchConfiguration('mux_forward_on_arrival').perform(context)) + [
                 '-p', 'max_speed_mps:=%s' % speed_txt,
                 '-p', 'max_steer_rad:=%s' % max_steer.perform(context)] + mux_steer_side_params(
                     LaunchConfiguration('max_steer_left_rad').perform(context),
                     LaunchConfiguration('max_steer_right_rad').perform(context)),
            output='screen')]
        if safety_log:
            acts.insert(0, LogInfo(msg=safety_log))
        if lowvis == 'true':
            acts.insert(0, LogInfo(msg='AUTO LOW-VISIBILITY TEST: mux AUTO swept-path check does not stop on no-return '
                                       'rays (unknown corridor / coverage); a MEASURED obstacle in the swept path, '
                                       'the R1 hold, freshness, caps and KILL still stop. max_speed_mps %s (cap %.2f). '
                                       'Spotter, hand on the disconnect.' % (speed_txt, cap)))
        if 'manual_allow_reduced_visibility:=true' in vis:
            acts.insert(0, LogInfo(msg='LOW-VISIBILITY MODE: mux MANUAL front threshold %s (AUTO and the 0.80 m '
                                       'obstacle gate unchanged). Runner: T3 (t3_low_visibility) or teleop <= 0.3 m/s '
                                       'only; spotter.' % vis[-1]))
        return acts
    mux = OpaqueFunction(function=mux_actions)

    return LaunchDescription([
        DeclareLaunchArgument('enable_real_actuation', default_value='false',
                              description='true only for an approved powered test step.'),
        DeclareLaunchArgument('enable_autonomous_actuation', default_value='false',
                              description='2 Dec: true = the mux accepts AUTO (safety_mode autonomy only; '
                                          'reactive_driver.py + auto_supervisor.py). Default false.'),
        DeclareLaunchArgument('auto_low_visibility_test', default_value='false',
                              description='3 Dec: true = mux AUTO swept-path check does not stop on no-return rays '
                                          '(unknown corridor / coverage); measured obstacle and every other gate '
                                          'unchanged. Needs safety_mode:=autonomy and max_speed_mps <= 0.3. '
                                          'Default false.'),
        DeclareLaunchArgument('auto_low_visibility_max_speed_mps', default_value='',
                              description='5 Dec: speed cap of auto_low_visibility_test. Empty (default) = 0.30 as '
                                          'before; a value in (0, 3.00] lets max_speed_mps go up to it (only after '
                                          'the floor brake test at that speed).'),
        DeclareLaunchArgument('guard_speed_dependent', default_value='false',
                              description='6 Dec: mux speed-dependent swept-path travel (false = the 0.80 m guard, '
                                          'unchanged); true for the 1.0 / 1.5 m/s AUTO steps'),
        DeclareLaunchArgument('guard_decel_mps2', default_value='',
                              description='13 Dec: deceleration (m/s^2) of the speed-dependent guard travel. Empty '
                                          '(default) = not passed, the mux 1.0 (unchanged); [1.0, 5.0] with '
                                          'guard_speed_dependent:=true (session.sh: 2.2 for race 2.0 --profile only)'),
        DeclareLaunchArgument('ekf_degeneracy_mode', default_value='false',
                              description='6 Dec: odom_source:=ekf only: true = ekf_shadow_inputs --degeneracy-mode '
                                          '(RF2O vx de-weighted in corridors). Default false = unchanged.'),
        DeclareLaunchArgument('imu_impl', default_value='python',
                              description='14 Dec: IMU driver python (f1tenth_imu bmi160_node, default) or cpp '
                                          '(f1tenth_imu_cpp bmi160_node_cpp, same node name / topic / numbers).'),
        DeclareLaunchArgument('guard_impl', default_value='python',
                              description='14 Dec: mux swept-path guard core python (default, not passed) or cpp '
                                          '(f1tenth_guard_cpp, bit-identical; mux refuses to start without it).'),
        DeclareLaunchArgument('guard_length_mode', default_value='fixed',
                              description='17 Dec G1: fixed (default, nothing passed: the 0.80 m / speed-dependent '
                                          'guard) | brake_table (v x 0.10 + d_brake(v) + 0.15 m from '
                                          'config/real_car/brake_table.yaml at guard_brake_current_a).'),
        DeclareLaunchArgument('guard_path_source', default_value='arc',
                              description='17 Dec G2: arc (default) | plan (sweep along /pure_pursuit/plan; needs '
                                          'guard_length_mode:=brake_table; FTG / wall follower: always arc).'),
        DeclareLaunchArgument('guard_brake_current_a', default_value='',
                              description='17 Dec: active brake current of the brake-table rows (default 5.0; '
                                          'session.sh: 15 for race 2.0). Only with guard_length_mode:=brake_table.'),
        DeclareLaunchArgument('guard_brake_table', default_value='',
                              description='17 Dec: brake table yaml (default config/real_car/brake_table.yaml).'),
        DeclareLaunchArgument('mux_forward_on_arrival', default_value='false',
                              description='14 Dec: true = the mux ticks on each /exploration/drive arrival (at most '
                                          '50 / s); false (default) = 20 Hz timer only.'),
        DeclareLaunchArgument('ekf_inputs', default_value='python',
                              description='14 Dec: odom_source:=ekf only: EKF input node python (default, '
                                          'ekf_shadow_inputs.py as before) or cpp (f1tenth_ekf_inputs ekf_inputs_node, '
                                          'same node name and topics). Respawn 0.5 s in both.'),
        DeclareLaunchArgument('slam', default_value='true',
                              description='11 Dec: true (default) = live slam_toolbox as before; false = no SLAM '
                                          '(race on a saved map; /map from map_republisher.py)'),
        DeclareLaunchArgument('odom_source', default_value='rf2o',
                              description='2 Dec: odom -> base_link owner: rf2o (default) or ekf (C1 EKF, RF2O '
                                          'without TF). Exactly one owner in each mode.'),
        DeclareLaunchArgument('max_speed_mps', default_value='',
                              description='Mux speed cap for this test (ceiling 3.0 autonomy and teleop, 17 Dec). Empty = %s (autonomy) / '
                                          'ps4_teleop.yaml speed_default_mps (safety_mode teleop).'
                                          % vp.get(p, 'caps.mux_default_max_speed_mps')),
        DeclareLaunchArgument('safety_mode', default_value='autonomy',
                              description='Mux safety set: autonomy (default, every gate) or teleop (PS4 teleop_ps4 '
                                          'only: front-visibility + 0.80 m obstacle gates only warn; replaces '
                                          'manual_min_front_valid for the PS4; needs converter:=t1b '
                                          'stop_method:=brake).'),
        DeclareLaunchArgument('max_steer_rad', default_value=str(vp.get(p, 'caps.mux_default_max_steer_rad')),
                              description='Mux steering cap for this test (ceiling 0.40).'),
        DeclareLaunchArgument('max_steer_left_rad', default_value='',
                              description='2 Dec: mux LEFT steering cap (rad, ceiling 0.40). Empty = max_steer_rad.'),
        DeclareLaunchArgument('max_steer_right_rad', default_value='',
                              description='2 Dec: mux RIGHT steering cap (rad, magnitude, ceiling 0.40). Empty = '
                                          'max_steer_rad.'),
        DeclareLaunchArgument('vesc_yaml', default_value=os.path.join(cfg, 'vesc_test_erpm3500.yaml'),
                              description='vesc_driver yaml; speed_max per speed step.'),
        DeclareLaunchArgument('converter', default_value='ackermann_to_vesc',
                              description='ackermann_to_vesc (standard) or t1b (T1b stop-method test only).'),
        DeclareLaunchArgument('stop_method', default_value='speed0',
                              description='converter:=t1b only: speed0, brake or current0.'),
        DeclareLaunchArgument('brake_current_a', default_value='5.0',
                              description='converter:=t1b, stop_method:=brake: amps, (0, 10].'),
        DeclareLaunchArgument('brake_hold_s', default_value='2.0',
                              description='converter:=t1b, stop_method:=brake: seconds, (0, 5].'),
        DeclareLaunchArgument('manual_min_front_valid', default_value='0.75',
                              description='Mux MANUAL front valid fraction 0.10..0.75; below 0.75 = reduced-'
                                          'visibility mode (runner: teleop <= 0.3 m/s only). Kept for the keyboard '
                                          'teleop; the PS4 uses safety_mode:=teleop instead (both refused together).'),
        DeclareLaunchArgument('t3_low_visibility', default_value='false',
                              description='T3 ONLY (Moatasem 22 Nov): Zaid\'s manual-only reduced-visibility mux option '
                                          'with t3.low_visibility_manual_min_front_valid; AUTO and the obstacle gate '
                                          'unchanged. The runner allows it only for T3 and teleop <= 0.3 m/s.'),
        DeclareLaunchArgument('converter_params_file', default_value='',
                              description='converter:=t1b only: TEST-ONLY params yaml for t1b_stop_converter '
                                          '(e.g. config/real_car/t1b_converter_t4_offset0358.yaml). Empty = none.'),
        LogInfo(msg='REAL-CAR TEST STACK: real VESC connected, mux starts STOP. '
                    'Servo centres now. Not an emergency stop.'),
        vesc_exit_shutdown,
        observation, imu, imu_tf, vesc_driver, vesc_odom, ackermann_to_vesc, t1b_converter, mux,
    ])


if __name__ == '__main__' and '--self-test' in sys.argv:
    self_test()
