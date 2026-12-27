#!/usr/bin/env python3
"""
POLEBOT LiDAR Launch — Autonics LSC Series (Ethernet)
Standalone launch untuk test LiDAR tanpa sistem lengkap.

Usage:
  ros2 launch polebot_sensors lidar.launch.py
  ros2 launch polebot_sensors lidar.launch.py lidar_ip:=192.168.3.30
  ros2 launch polebot_sensors lidar.launch.py rviz:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    lidar_ip    = LaunchConfiguration('lidar_ip')
    lidar_port  = LaunchConfiguration('lidar_port')
    frame_id    = LaunchConfiguration('frame_id')
    use_rviz    = LaunchConfiguration('rviz')
    use_filter  = LaunchConfiguration('use_filter')

    params_file = PathJoinSubstitution([
        FindPackageShare('polebot_sensors'),
        'config',
        'lsc_lidar_params.yaml',
    ])

    declare_lidar_ip   = DeclareLaunchArgument(
        'lidar_ip', default_value='192.168.3.30',
        description='Autonics LSC IP address')

    declare_lidar_port = DeclareLaunchArgument(
        'lidar_port', default_value='8000',
        description='Autonics LSC port number')

    declare_frame_id   = DeclareLaunchArgument(
        'frame_id', default_value='laser',
        description='LiDAR frame ID (must match URDF)')

    declare_rviz       = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Launch RViz2 for scan visualization')

    declare_use_filter = DeclareLaunchArgument(
        'use_filter', default_value='true',
        description='Run optical-dome de-ghosting + temporal recovery filter (/scan_raw -> /scan)')

    # ── Autonics LSC Node (filtered mode: publishes /scan_raw) ─────────────────
    lsc_node_filtered = Node(
        package='lsc_ros2_driver',
        executable='autonics_lsc_lidar',
        name='lsc_node',
        output='screen',
        parameters=[
            params_file,
            {
                'addr':      lidar_ip,
                'port':      lidar_port,
                'frame_id':  frame_id,
                'pub_topic': '/scan_raw',
            },
        ],
        condition=IfCondition(use_filter),
    )

    # ── De-Ghosting & Temporal Recovery Filter (/scan_raw -> /scan) ────────────
    scan_filter_node = Node(
        package='polebot_sensors',
        executable='lidar_scan_filter_node.py',
        name='lidar_scan_filter',
        output='screen',
        parameters=[params_file],
        condition=IfCondition(use_filter),
    )

    # ── Autonics LSC Node (raw passthrough fallback when use_filter:=false) ────
    lsc_node_raw = Node(
        package='lsc_ros2_driver',
        executable='autonics_lsc_lidar',
        name='lsc_node',
        output='screen',
        parameters=[
            params_file,
            {
                'addr':      lidar_ip,
                'port':      lidar_port,
                'frame_id':  frame_id,
                'pub_topic': '/scan',
            },
        ],
        condition=UnlessCondition(use_filter),
    )

    # ── RViz2 (optional, for debug) ────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('polebot_sensors'),
            'rviz',
            'lidar_view.rviz',
        ])],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        declare_lidar_ip,
        declare_lidar_port,
        declare_frame_id,
        declare_rviz,
        declare_use_filter,
        lsc_node_filtered,
        scan_filter_node,
        lsc_node_raw,
        rviz_node,
    ])
