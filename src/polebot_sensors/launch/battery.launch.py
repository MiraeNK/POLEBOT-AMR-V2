#!/usr/bin/env python3
"""
Unified Battery Monitor Launch for POLEBOT-AMR-V2.
Defaults to CUBEBATT LiFePO4 48V 100Ah Smart BMS (C48100GTS-303), with optional
fallback to legacy V1 Peacefair PZEM-017 RS-485 sensor.

Usage:
  ros2 launch polebot_sensors battery.launch.py
  ros2 launch polebot_sensors battery.launch.py battery_source:=cubebatt transport:=rs485
  ros2 launch polebot_sensors battery.launch.py battery_source:=pzem017
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    battery_source = LaunchConfiguration('battery_source')
    transport = LaunchConfiguration('transport')
    serial_port = LaunchConfiguration('serial_port')

    use_cubebatt = PythonExpression(["'", battery_source, "' == 'cubebatt'"])
    use_pzem = PythonExpression(["'", battery_source, "' == 'pzem017'"])

    cubebatt_params = PathJoinSubstitution([
        FindPackageShare('polebot_sensors'),
        'config',
        'cubebatt_bms_params.yaml',
    ])
    pzem_params = PathJoinSubstitution([
        FindPackageShare('polebot_sensors'),
        'config',
        'pzem017_params.yaml',
    ])

    cubebatt_node = Node(
        package='polebot_sensors',
        executable='cubebatt_bms_node.py',
        name='cubebatt_bms_node',
        output='screen',
        parameters=[
            cubebatt_params,
            {'transport': transport},
        ],
        condition=IfCondition(use_cubebatt),
    )

    pzem_node = Node(
        package='polebot_sensors',
        executable='pzem017_battery_node.py',
        name='pzem017_battery_node',
        output='screen',
        parameters=[
            pzem_params,
            {'serial_port': serial_port},
        ],
        condition=IfCondition(use_pzem),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'battery_source',
            default_value='cubebatt',
            description='Battery telemetry source: cubebatt | pzem017',
        ),
        DeclareLaunchArgument(
            'transport',
            default_value='ble',
            description='CUBEBATT BMS transport: ble | rs485',
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/pzem017',
            description='Serial device for legacy PZEM-017',
        ),
        cubebatt_node,
        pzem_node,
    ])
