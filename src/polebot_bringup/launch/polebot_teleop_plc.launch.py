#!/usr/bin/env python3
"""
Minimal Hardware Teleop + FX5U PLC E-Stop Interlock Launch (POLEBOT-AMR-V2).
Starts ONLY:
  1. fx5u_plc_bridge_node  (SLMP 3E Binary 192.168.3.250:5007 @ 25 Hz)
  2. cmd_vel_safety_gate   (blocks /cmd_vel when PLC E-Stop is active)
  3. roboteq_canopen_node  (can0 @ 250k, locks 0x200C !EX when D0=0, releases 0x200D !MG on D0: 0->1)

Then run in another terminal:
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    can_interface = LaunchConfiguration('can_interface')
    plc_ip = LaunchConfiguration('plc_ip')
    plc_port = LaunchConfiguration('plc_port')

    plc_params = PathJoinSubstitution([
        FindPackageShare('polebot_bringup'), 'config', 'fx5u_plc_params.yaml'
    ])

    plc_node = Node(
        package='polebot_bringup',
        executable='fx5u_plc_bridge_node.py',
        name='fx5u_plc_bridge_node',
        output='screen',
        parameters=[
            plc_params,
            {
                'plc_ip': plc_ip,
                'plc_port': plc_port,
            },
        ],
    )

    motor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_bringup'), 'launch', 'polebot_motor.launch.py'
            ])
        ]),
        launch_arguments={
            'can_interface': can_interface,
            'require_plc_enable': 'true',
            'use_fmr_gate': 'true',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('plc_ip', default_value='192.168.3.250'),
        DeclareLaunchArgument('plc_port', default_value='5007'),
        plc_node,
        motor_launch,
    ])
