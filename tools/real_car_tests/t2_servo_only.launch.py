"""T2 servo-only stack: vesc_driver alone. Launched by the operator only, never by Claude.

Motor phase wires PHYSICALLY DISCONNECTED (Moatasem) and, in addition, every motor command
clips to 0 in config/real_car/vesc_t2_servo_only.yaml (t2_servo_sweep.py reads them back).
No mux, no converter, no sensors: t2_servo_sweep.py is the only /commands/servo/position source.
The servo moves only when t2_servo_sweep.py runs.

servo_min / servo_max = the hard clip, just outside the last range Moatasem approved
(vehicle_params.yaml t2.clip_margin). NEW servo 2 Dec: servo_min:=0.38 servo_max:=0.98 (the approved range,
= the defaults = the left / right stops; was 0.41-0.95); hard floor 0.38 / ceiling 0.98. Old servo: 0.10-0.60, extension
to 1.0. vesc_driver reads them at start, so a wider range means a relaunch with new values: that relaunch is the approval.

  ros2 launch ~/f1tenth_uj/tools/real_car_tests/t2_servo_only.launch.py servo_min:=0.38 servo_max:=0.98
  python3 ~/f1tenth_uj/tools/real_car_tests/t2_servo_only.launch.py --self-test   (clip check only)
"""
import math
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import params as vp  # noqa: E402

# Hard limits for the clip. VESC firmware maps servo 0..1 to 1000..2000 us (conf_general.h
# SERVO_OUT_PULSE_MIN_US / MAX_US). NEW servo 2 Dec (Moatasem): left stop 0.38, NEVER below 0.38 (0.34 stalls; floor was 0.40);
# right stop 0.98. Old servo (until 1 Dec): 0.10 (stop ~0.08) .. 1.00.
SANITY_MIN, SANITY_MAX = 0.38, 0.98


def check_clip(lo, hi, centre):
    """Raise unless SANITY_MIN <= lo < centre < hi <= SANITY_MAX (all finite)."""
    if not all(math.isfinite(v) for v in (lo, hi, centre)) or \
            not SANITY_MIN <= lo < centre < hi <= SANITY_MAX:
        raise RuntimeError('servo clip %.3f..%.3f rejected: needs %.2f <= min < %.3f < max <= %.2f'
                           % (lo, hi, SANITY_MIN, centre, SANITY_MAX))


def self_test():
    p = vp.load()
    centre = float(vp.get(p, 'steering.servo_offset'))
    for lo, hi in ((0.41, 0.95), (0.38, 0.98), (0.60, 0.75)):
        check_clip(lo, hi, centre)
    for lo, hi in ((0.37, 0.95), (0.41, 0.99), (0.10, 0.60), (0.215, 0.46), (centre, 0.95), (0.41, centre),
                   (float('nan'), 0.95), (0.41, float('inf'))):
        try:
            check_clip(lo, hi, centre)
        except RuntimeError:
            continue
        raise AssertionError('clip %r..%r accepted' % (lo, hi))
    # The approved range in vehicle_params.yaml must itself be a valid clip (one launch runs it all)
    check_clip(float(vp.get(p, 't2.approved_servo_min')), float(vp.get(p, 't2.approved_servo_max')),
               float(vp.get(p, 'steering.servo_offset')))
    print('PASS: clip limits 0.38..0.98 (new servo) accepted at its edges, 0.37 / 0.99 / old 0.10-0.60 / centre outside the')
    print('      clip / NaN rejected; vehicle_params t2 approved range is a valid clip.')
    print('      No ROS node started; nothing published.')


def driver(context):
    p = vp.load()
    centre = float(vp.get(p, 'steering.servo_offset'))
    lo = float(LaunchConfiguration('servo_min').perform(context))
    hi = float(LaunchConfiguration('servo_max').perform(context))
    check_clip(lo, hi, centre)
    node = Node(
        package='vesc_driver',
        executable='vesc_driver_node',
        name='vesc_driver',
        output='screen',
        parameters=[str(vp.CONFIG / 'vesc_t2_servo_only.yaml'), {'servo_min': lo, 'servo_max': hi}],
    )
    stop = RegisterEventHandler(OnProcessExit(
        target_action=node,
        on_exit=[LogInfo(msg='vesc_driver exited; stopping T2 stack.'),
                 EmitEvent(event=Shutdown(reason='vesc_driver exited'))]))
    return [LogInfo(msg='T2 SERVO-ONLY: motor commands clip to 0; servo clip %.3f..%.3f. '
                        'Motor phases must be disconnected.' % (lo, hi)), node, stop]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('servo_min', default_value='0.38',
                              description='Hard servo clip, just below the last approved value.'),
        DeclareLaunchArgument('servo_max', default_value='0.98',
                              description='Hard servo clip, just above the last approved value.'),
        OpaqueFunction(function=driver),
    ])


if __name__ == '__main__' and '--self-test' in sys.argv:
    self_test()
