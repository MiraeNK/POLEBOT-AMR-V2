"""
polebot_motor.launch.py (POLEBOT-AMR-V2)
Launch file for POLEBOT-AMR-V2 motor control via roboteq_canopen_driver
(Roboteq FBLG2360T, Dual-Channel BLDC, single CANopen Node ID 1 @ 250 kbps).

Usage:
  ros2 launch polebot_bringup polebot_motor.launch.py
  ros2 launch polebot_bringup polebot_motor.launch.py auto_enable:=true
  ros2 launch polebot_bringup polebot_motor.launch.py can_bitrate:=500000
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    can_interface      = LaunchConfiguration('can_interface')
    can_bitrate        = LaunchConfiguration('can_bitrate')
    auto_enable        = LaunchConfiguration('auto_enable')
    require_plc_enable = LaunchConfiguration('require_plc_enable')
    use_sim_time       = LaunchConfiguration('use_sim_time')
    use_fmr_gate       = LaunchConfiguration('use_fmr_gate')
    use_imu_ekf        = LaunchConfiguration('use_imu_ekf')
    imu_port           = LaunchConfiguration('imu_port')
    config_file        = LaunchConfiguration('config_file')

    declare_can_interface = DeclareLaunchArgument(
        'can_interface', default_value='can0',
        description='SocketCAN interface name (can0, can1, etc.)')

    declare_can_bitrate = DeclareLaunchArgument(
        'can_bitrate', default_value='250000',
        description='Roboteq FBLG2360T CANopen bitrate (verified 250000 bps)')

    declare_auto_enable = DeclareLaunchArgument(
        'auto_enable', default_value='false',
        description='Auto-enable Roboteq on startup (ignored when require_plc_enable:=true)')

    declare_require_plc_enable = DeclareLaunchArgument(
        'require_plc_enable', default_value='true',
        description='Require FX5U SLMP /plc/motor_enable==true before releasing Roboteq 0x200C (!EX)')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation clock')

    declare_use_fmr_gate = DeclareLaunchArgument(
        'use_fmr_gate', default_value='true',
        description='Enable deterministic FMR clearance / E-Stop safety gate before Roboteq driver')

    declare_use_imu_ekf = DeclareLaunchArgument(
        'use_imu_ekf', default_value='false',
        description='Fuse Roboteq wheel odom + BMI160 IMU via robot_localization EKF (disables raw motor TF)')

    declare_imu_port = DeclareLaunchArgument(
        'imu_port', default_value='auto',
        description='RP2040-Zero serial port for standalone BMI160 IMU node (used when use_imu_ekf:=true)')

    declare_config_file = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('polebot_bringup'),
            'config',
            'roboteq_canopen_params.yaml',
        ]),
        description='Path to roboteq_canopen_driver YAML config')

    publish_motor_tf = ParameterValue(
        PythonExpression(["'", use_imu_ekf, "'.lower() != 'true'"]),
        value_type=bool,
    )
    motor_odom_topic = PythonExpression([
        "'/odom_wheel' if '", use_imu_ekf, "'.lower() == 'true' else '/odom'"
    ])

    setup_can = ExecuteProcess(
        cmd=[
            'bash', '-c',
            [
                'IFACE="', can_interface, '"; BITRATE="', can_bitrate, '"; ',
                'if ip link show "$IFACE" 2>/dev/null | grep -q "state UP"; then ',
                '  echo "[polebot_motor V2] CAN interface $IFACE is already UP — ready."; ',
                'else ',
                '  (sudo -n ip link set "$IFACE" down 2>/dev/null || true) && ',
                '  sudo -n ip link set "$IFACE" type can bitrate "$BITRATE" listen-only off && ',
                '  sudo -n ip link set "$IFACE" txqueuelen 1000 && ',
                '  sudo -n ip link set "$IFACE" up && ',
                '  echo "[polebot_motor V2] CAN interface $IFACE is UP at ${BITRATE} bps" || ',
                '  echo "[polebot_motor V2] WARN: $IFACE is DOWN. Run ./scripts/can0_up.sh on Fedora host!"; ',
                'fi',
            ]
        ],
        output='screen',
    )

    safety_gate_node = Node(
        package='polebot_bringup',
        executable='cmd_vel_safety_gate.py',
        name='cmd_vel_safety_gate',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'nav_topic': '/cmd_vel',
            'fmr_hold_topic': '/cmd_vel_fmr_hold',
            'estop_topic': '/cmd_vel_estop',
            'out_topic': '/polebot/cmd_vel_gated',
            'status_topic': '/polebot/cmd_vel_gate_status',
            'fmr_hold_timeout_s': 0.30,
        }],
        condition=IfCondition(use_fmr_gate),
    )

    roboteq_gated_node = Node(
        package='roboteq_canopen_driver',
        executable='roboteq_canopen_node',
        name='roboteq_canopen_node',
        namespace='polebot',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time,
                'can_interface': can_interface,
                'auto_enable': auto_enable,
                'require_plc_enable': require_plc_enable,
                'publish_tf': publish_motor_tf,
            },
        ],
        remappings=[
            ('/polebot/cmd_vel', '/polebot/cmd_vel_gated'),
            ('/polebot/odom', motor_odom_topic),
        ],
        condition=IfCondition(use_fmr_gate),
    )

    roboteq_direct_node = Node(
        package='roboteq_canopen_driver',
        executable='roboteq_canopen_node',
        name='roboteq_canopen_node',
        namespace='polebot',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time,
                'can_interface': can_interface,
                'auto_enable': auto_enable,
                'require_plc_enable': require_plc_enable,
                'publish_tf': publish_motor_tf,
            },
        ],
        remappings=[
            ('/polebot/cmd_vel', '/cmd_vel'),
            ('/polebot/odom', motor_odom_topic),
        ],
        condition=UnlessCondition(use_fmr_gate),
    )

    imu_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_sensors'),
                'launch',
                'imu.launch.py',
            ])
        ]),
        launch_arguments={
            'port': imu_port,
            'enable_ekf': 'true',
        }.items(),
        condition=IfCondition(use_imu_ekf),
    )

    return LaunchDescription([
        declare_can_interface,
        declare_can_bitrate,
        declare_auto_enable,
        declare_require_plc_enable,
        declare_use_sim_time,
        declare_use_fmr_gate,
        declare_use_imu_ekf,
        declare_imu_port,
        declare_config_file,
        setup_can,
        safety_gate_node,
        imu_ekf_launch,
        TimerAction(period=1.0, actions=[roboteq_gated_node, roboteq_direct_node]),
    ])
