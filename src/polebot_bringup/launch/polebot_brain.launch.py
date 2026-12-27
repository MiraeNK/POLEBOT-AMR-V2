#!/usr/bin/env python3
"""
POLEBOT-AMR-V2 Core Brain — Unified Entry Point (v2.0.0)
Industrial Split Architecture:
  - Motion & Odometry: Roboteq FBLG2360T (SocketCAN can0 @ 250 kbps)
  - 2D LiDAR:          Autonics LSC-C25CT3-ET (Ethernet 192.168.3.30:8000)
  - Battery BMS:       CUBEBATT LiFePO4 48V 100Ah (C48100GTS-303 BLE/RS485)
  - Safety & 24V I/O:  Mitsubishi FX5U-32MR/DS PLC (SLMP 3E Binary TCP 192.168.3.250:5007)

Usage:
  ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware
  ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware auto_start_motor:=true launch_lidar:=true
  ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware enable_plc:=false
  ros2 launch polebot_bringup polebot_brain.launch.py mode:=sim
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    auto_start_motor = LaunchConfiguration('auto_start_motor')
    auto_enable_motor = LaunchConfiguration('auto_enable_motor')
    launch_battery = LaunchConfiguration('launch_battery')
    launch_lidar = LaunchConfiguration('launch_lidar')
    enable_plc = LaunchConfiguration('enable_plc')
    launch_rviz = LaunchConfiguration('launch_rviz')
    enable_battery_cutoff = LaunchConfiguration('enable_battery_cutoff')

    is_hardware = PythonExpression(["'", mode, "' == 'hardware'"])
    is_sim = PythonExpression(["'", mode, "' == 'sim'"])
    start_motor_cond = PythonExpression([
        "'", mode, "' == 'hardware' and '", auto_start_motor, "' == 'true'"
    ])
    start_lidar_cond = PythonExpression([
        "'", mode, "' == 'hardware' and '", launch_lidar, "' == 'true'"
    ])
    start_plc_cond = PythonExpression([
        "'", mode, "' == 'hardware' and '", enable_plc, "' == 'true'"
    ])

    safety_params = PathJoinSubstitution([
        FindPackageShare('polebot_bringup'), 'config', 'safety_supervisor_params.yaml'
    ])
    plc_params = PathJoinSubstitution([
        FindPackageShare('polebot_bringup'), 'config', 'fx5u_plc_params.yaml'
    ])

    # 1. Hardware Mode: Web Command Center + CUBEBATT 48V BMS Monitor
    hw_web_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_web_interface'), 'launch', 'web_interface.launch.py'
            ])
        ]),
        launch_arguments={'launch_battery': launch_battery}.items(),
        condition=IfCondition(is_hardware),
    )

    # 2. Roboteq FBLG2360T Motor Driver + Safety Velocity Gate
    hw_motor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_bringup'), 'launch', 'polebot_motor.launch.py'
            ])
        ]),
        launch_arguments={
            'auto_enable': auto_enable_motor,
            'require_plc_enable': enable_plc,
        }.items(),
        condition=IfCondition(start_motor_cond),
    )

    # 3. Autonics LSC-C25CT3-ET LiDAR (192.168.3.30:8000)
    hw_lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_sensors'), 'launch', 'lidar.launch.py'
            ])
        ]),
        launch_arguments={'lidar_ip': '192.168.3.30'}.items(),
        condition=IfCondition(start_lidar_cond),
    )

    # 4. Mitsubishi FX5U-32MR/DS PLC Bridge (SLMP 3E Binary TCP 192.168.3.250:5007)
    fx5u_plc_node = Node(
        package='polebot_bringup',
        executable='fx5u_plc_bridge_node.py',
        name='fx5u_plc_bridge_node',
        output='screen',
        parameters=[plc_params],
        condition=IfCondition(start_plc_cond),
    )

    # 5. Simulation Mode (Gazebo Harmonic + SLAM + RViz2 + Web Command Center)
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_simulation'), 'launch', 'sim_gazebo.launch.py'
            ])
        ]),
        launch_arguments={'launch_rviz': launch_rviz}.items(),
        condition=IfCondition(is_sim),
    )

    # 6. Safety Supervisor (LiFePO4 48V cutoff + Software E-Stop latch)
    safety_node = Node(
        package='polebot_bringup',
        executable='safety_supervisor_node.py',
        name='safety_supervisor_node',
        output='screen',
        parameters=[
            safety_params,
            {
                'enable_battery_cutoff': PythonExpression([
                    "'", mode, "' == 'hardware' and '", enable_battery_cutoff, "' == 'true'"
                ]),
            },
        ],
    )

    # 7. Hardware Discovery Node
    hw_discovery_node = Node(
        package='polebot_bringup',
        executable='hardware_discovery_node.py',
        name='hardware_discovery_node',
        output='screen',
        parameters=[{
            'scan_period_sec': 10.0,
            'probe_modbus_in_node': False,
        }],
        condition=IfCondition(is_hardware),
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware',
                              description='Operating mode: hardware | sim'),
        DeclareLaunchArgument('auto_start_motor', default_value='false',
                              description='Launch Roboteq FBLG2360T CANopen driver in hardware mode'),
        DeclareLaunchArgument('auto_enable_motor', default_value='false',
                              description='Auto-arm Roboteq motor driver on startup (keep false for testing)'),
        DeclareLaunchArgument('launch_battery', default_value='true',
                              description='Launch CUBEBATT 48V 100Ah BMS monitor node'),
        DeclareLaunchArgument('launch_lidar', default_value='false',
                              description='Launch Autonics LSC-C25CT3-ET LiDAR (192.168.3.30)'),
        DeclareLaunchArgument('enable_plc', default_value='true',
                              description='Launch Mitsubishi FX5U-32MR/DS SLMP 3E Binary bridge (192.168.3.250:5007)'),
        DeclareLaunchArgument('launch_rviz', default_value='true',
                              description='Launch RViz2 in simulation mode'),
        DeclareLaunchArgument('enable_battery_cutoff', default_value='true',
                              description='Enable automatic cutoff on sustained low LiFePO4 battery'),
        hw_web_launch,
        hw_motor_launch,
        hw_lidar_launch,
        fx5u_plc_node,
        sim_launch,
        safety_node,
        hw_discovery_node,
    ])
