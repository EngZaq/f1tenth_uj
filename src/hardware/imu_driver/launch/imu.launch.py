from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 14 Dec: imu_impl python (default: f1tenth_imu bmi160_node, unchanged) | cpp (f1tenth_imu_cpp bmi160_node_cpp: same
# node name bmi160, parameters, registers, calibration, covariances and /imu/data_raw; retries the gyro calibration on
# motion instead of exiting). Never both: they share the I2C device and the soft reset.
IMU_IMPLS = {'python': ('f1tenth_imu', 'bmi160_node'), 'cpp': ('f1tenth_imu_cpp', 'bmi160_node_cpp')}

PARAMETERS = {
    'i2c_bus': 7,
    'i2c_address': 0x69,

    'frame_id': 'imu_link',
    'topic_name': '/imu/data_raw',

    'publish_rate_hz': 100.0,

    'warmup_seconds': 2.0,

    # 500 samples / 100 Hz
    # ≈ 5 seconds calibration
    'gyro_calibration_samples': 500,

    'gyro_motion_std_limit_dps': 0.5,
}


def imu_node(impl_txt):
    impl = str(impl_txt).strip().lower() or 'python'
    if impl not in IMU_IMPLS:
        raise RuntimeError('imu_impl must be python or cpp, got %r' % impl_txt)
    package, executable = IMU_IMPLS[impl]
    return impl, Node(
        package=package,
        executable=executable,
        name='bmi160',

        output='screen',

        parameters=[PARAMETERS]
    )


def _actions(context):
    impl, node = imu_node(LaunchConfiguration('imu_impl').perform(context))
    acts = [node]
    if impl == 'cpp':
        acts.insert(0, LogInfo(msg='IMU cpp (14 Dec): f1tenth_imu_cpp/bmi160_node_cpp as bmi160 (same parameters and '
                                   'output; gyro calibration retries on motion)'))
    return acts


def generate_launch_description():

    return LaunchDescription([
        DeclareLaunchArgument('imu_impl', default_value='python',
                              description='python (f1tenth_imu bmi160_node, default) | cpp (f1tenth_imu_cpp)'),
        OpaqueFunction(function=_actions),
    ])
