import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import xacro


def generate_launch_description():
    addr_arg = DeclareLaunchArgument(
        'addr',
        default_value='192.168.3.30',
        description='IP address of Autonics LSC LiDAR',
    )
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='8000',
        description='TCP port of Autonics LSC LiDAR',
    )
    rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 visualization',
    )

    xacro_file = os.path.join(
        get_package_share_directory('lsc_ros2_driver'),
        'urdf',
        'lsc_ros2_driver.urdf.xacro',
    )
    robot_description = xacro.process_file(xacro_file)
    params = {'robot_description': robot_description.toxml(), 'use_sim_time': False}

    rviz_config_dir = os.path.join(
        get_package_share_directory('lsc_ros2_driver'),
        'rviz',
        'lsc_ros2_driver.rviz',
    )

    return LaunchDescription([
        addr_arg,
        port_arg,
        rviz_arg,
        Node(
            package='lsc_ros2_driver',
            executable='autonics_lsc_lidar',
            name='autonics_lsc_lidar',
            parameters=[{
                'addr': LaunchConfiguration('addr'),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'frame_id': 'laser',
                'range_min': 0.10,
                'range_max': 25.0,
                'intensities': False,
                'pub_topic': 'scan',
                'diagnostics_tolerance': 0.1,
                'diagnostics_windows_time': 1,
                'angle_min': -45.0,
                'angle_max': 225.0,
                'angle_offset': 0.0,
                'password': '0000',
                'ip_change': False,
                'prev_addr': '',
                'new_addr': '',
            }],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            arguments=['-d', rviz_config_dir],
            output='screen',
        ),
    ])
