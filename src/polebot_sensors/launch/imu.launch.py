import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('polebot_sensors')
    imu_params = os.path.join(pkg_share, 'config', 'bmi160_imu_params.yaml')
    ekf_params = os.path.join(pkg_share, 'config', 'ekf_odom_imu.yaml')

    port = LaunchConfiguration('port', default='auto')
    yaw_offset = LaunchConfiguration('yaw_mount_offset_deg', default='0.0')
    enable_ekf = LaunchConfiguration('enable_ekf', default='false')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='auto', description='RP2040-Zero serial port (or auto)'),
        DeclareLaunchArgument('yaw_mount_offset_deg', default_value='0.0', description='Mounting yaw offset in deg'),
        DeclareLaunchArgument('enable_ekf', default_value='false', description='Launch robot_localization EKF node'),

        Node(
            package='polebot_sensors',
            executable='bmi160_imu_node.py',
            name='bmi160_imu_node',
            output='screen',
            parameters=[
                imu_params,
                {'port': port, 'yaw_mount_offset_deg': yaw_offset},
            ],
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params],
            remappings=[('odometry/filtered', '/odom')],
            condition=IfCondition(enable_ekf),
        ),
    ])
