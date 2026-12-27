"""
sim_b206_nav.launch.py — POLEBOT-AMR-V2 1:1 3D Ruang Kelas B206 Navigation Simulation
Launches:
  - Robot State Publisher (URDF/Xacro POLEBOT AMR V2 + Autonics LiDAR + BMI160 IMU)
  - Gazebo Harmonic 8.11 with 1:1 extruded Ruang Kelas B206 world (ceramic tile floor)
  - ros_gz_bridge (/clock, /cmd_vel, /scan, /odom, /tf, /joint_states, /imu/data)
  - Nav2 Stack + AMCL localized directly on maps/RUANG_KELAS_B206.yaml
  - Web Command Center (:5050 NavDashboard + :9090 rosbridge)
  - RViz2 visualization (optional)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _resolve_ws_dir(pkg_share: str) -> str:
    for start in (os.path.realpath(__file__), pkg_share):
        d = os.path.dirname(start)
        for _ in range(10):
            if os.path.isdir(os.path.join(d, 'maps')) and os.path.isdir(os.path.join(d, 'src')):
                return d
            parent = os.path.dirname(d)
            if parent == d:
                break
            d = parent
    return os.path.join(
        os.path.expanduser('~'), 'Desktop', 'AMR-AGV-FMR TA POLMAN 2026', 'POLEBOT-AMR-V2'
    )


def generate_launch_description():
    pkg_sim = FindPackageShare('polebot_simulation')
    pkg_desc = FindPackageShare('polebot_description')
    pkg_nav = FindPackageShare('polebot_navigation')
    pkg_web = FindPackageShare('polebot_web_interface')
    pkg_ros_gz_sim = FindPackageShare('ros_gz_sim')

    pkg_desc_share = get_package_share_directory('polebot_description')
    pkg_sim_share = get_package_share_directory('polebot_simulation')
    ws_dir = _resolve_ws_dir(pkg_sim_share)
    maps_dir = os.path.join(ws_dir, 'maps')
    default_map = os.path.join(maps_dir, 'RUANG_KELAS_B206.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_rviz = LaunchConfiguration('launch_rviz')
    launch_web = LaunchConfiguration('launch_web')
    launch_nav = LaunchConfiguration('launch_nav')
    headless = LaunchConfiguration('headless')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    map_yaml = LaunchConfiguration('map')

    declare_args = [
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use Gazebo simulation clock'),
        DeclareLaunchArgument('launch_rviz', default_value='true', description='Launch RViz2 navigation view'),
        DeclareLaunchArgument('launch_web', default_value='true', description='Launch NavDashboard (:5050) + rosbridge (:9090)'),
        DeclareLaunchArgument('launch_nav', default_value='true', description='Launch Nav2 + AMCL stack'),
        DeclareLaunchArgument('headless', default_value='false', description='Run Gazebo Harmonic server-only (-s) without GUI'),
        DeclareLaunchArgument('spawn_x', default_value='0.0', description='Robot spawn X in B206 map frame (m)'),
        DeclareLaunchArgument('spawn_y', default_value='0.0', description='Robot spawn Y in B206 map frame (m)'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='Robot spawn Yaw in B206 map frame (rad)'),
        DeclareLaunchArgument('map', default_value=default_map, description='Full path to map YAML file'),
    ]

    set_gz_env = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(pkg_desc_share, '..'),
    )
    set_gz_ip_env = SetEnvironmentVariable(name='GZ_IP', value='127.0.0.1')
    set_sim_mode_env = SetEnvironmentVariable(name='POLEBOT_SIM_MODE', value='1')
    set_maps_dir_env = SetEnvironmentVariable(name='POLEBOT_MAPS_DIR', value=maps_dir)

    # 1. Robot State Publisher (URDF -> /robot_description + TF)
    rsp_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_desc, 'launch', 'display.launch.py'])),
        launch_arguments={'use_sim_time': use_sim_time, 'use_gui': 'false', 'use_rviz': 'false'}.items(),
    )

    # 2. Gazebo Harmonic 8.11 — 1:1 Ruang Kelas B206 World
    world_file = os.path.join(pkg_sim_share, 'worlds', 'ruang_kelas_b206.sdf')
    gz_args = PythonExpression([
        "('-r -s \"' if '", headless, "'.lower() == 'true' else '-r \"') + '", world_file, "' + '\"'"
    ])
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    # 3. ROS-GZ Bridge (/clock, /cmd_vel, /scan, /odom, /tf, /joint_states, /imu/data)
    bridge_params = PathJoinSubstitution([pkg_sim, 'config', 'ros_gz_bridge.yaml'])
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_params,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    # 4. Spawn POLEBOT AMR V2 cleanly inside Ruang Kelas B206
    spawn_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'ruang_kelas_b206',
            '-name', 'polebot',
            '-topic', 'robot_description',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', '0.02',
            '-Y', spawn_yaw,
        ],
        output='screen',
    )

    # 5. Nav2 + AMCL localized on RUANG_KELAS_B206.yaml
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_nav, 'launch', 'navigation.launch.py'])),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'launch_lidar': 'false',
            'launch_description': 'false',
        }.items(),
        condition=IfCondition(launch_nav),
    )

    # 6. Web Dashboard (:5050) + rosbridge (:9090)
    web_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([pkg_web, 'launch', 'web_interface.launch.py'])),
        condition=IfCondition(launch_web),
    )

    # 7. RViz2 Navigation View
    rviz_config = PathJoinSubstitution([pkg_desc, 'launch', 'polebot_amr_nav.rviz'])
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-d', rviz_config],
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription(
        declare_args + [
            set_gz_env,
            set_gz_ip_env,
            set_sim_mode_env,
            set_maps_dir_env,
            rsp_launch,
            gazebo_launch,
            bridge_node,
            TimerAction(period=3.0, actions=[spawn_node]),
            TimerAction(period=6.0, actions=[nav_launch]),
            TimerAction(period=7.0, actions=[web_launch]),
            TimerAction(period=9.0, actions=[rviz_node]),
        ]
    )
