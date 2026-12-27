"""
polebot_motor_rs485.launch.py (POLEBOT-AMR-V2)
Launch file for POLEBOT-AMR-V2 motor control via Waveshare RP2040-Zero
USB-CDC -> UART1 (GP4/GP5) -> XY-017 RS485 -> Roboteq FBLG2360T ASCII (!G/?C/?S).

Drop-in replacement for polebot_motor.launch.py (CANopen) so NavDashboard,
Touch Teleop, FX5U PLC safety interlock, and Nav2 work identically over RS485.

Usage:
  ros2 launch polebot_bringup polebot_motor_rs485.launch.py
  ros2 launch polebot_bringup polebot_motor_rs485.launch.py require_plc_enable:=true
  ros2 launch polebot_bringup polebot_motor_rs485.launch.py serial_port:=/dev/ttyACM0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    serial_port        = LaunchConfiguration('serial_port')
    auto_enable        = LaunchConfiguration('auto_enable')
    require_plc_enable = LaunchConfiguration('require_plc_enable')
    use_sim_time       = LaunchConfiguration('use_sim_time')
    use_fmr_gate       = LaunchConfiguration('use_fmr_gate')
    max_go_command     = LaunchConfiguration('max_go_command')
    use_imu_ekf        = LaunchConfiguration('use_imu_ekf')

    declare_serial_port = DeclareLaunchArgument(
        'serial_port', default_value='auto',
        description='RP2040-Zero USB-CDC port (auto or /dev/ttyACM0)')

    declare_auto_enable = DeclareLaunchArgument(
        'auto_enable', default_value='true',
        description='Auto-enable bridge when require_plc_enable:=false (bench mode)')

    declare_require_plc_enable = DeclareLaunchArgument(
        'require_plc_enable', default_value='false',
        description='Require FX5U SLMP /plc/motor_enable==true before releasing RS485 !EX')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation clock')

    declare_use_fmr_gate = DeclareLaunchArgument(
        'use_fmr_gate', default_value='true',
        description='Enable deterministic FMR clearance / E-Stop safety gate')

    declare_max_go_command = DeclareLaunchArgument(
        'max_go_command', default_value='120',
        description='Roboteq !G command cap (0..1000; default 120 = 12% indoor safe cap)')

    declare_use_imu_ekf = DeclareLaunchArgument(
        'use_imu_ekf', default_value='false',
        description='Fuse wheel odom + RP2040 BMI160 IMU via robot_localization EKF (disables raw motor TF)')

    publish_motor_tf = ParameterValue(
        PythonExpression(["'", use_imu_ekf, "'.lower() != 'true'"]),
        value_type=bool,
    )
    motor_odom_topic = PythonExpression([
        "'/odom_wheel' if '", use_imu_ekf, "'.lower() == 'true' else '/odom'"
    ])

    ekf_params = PathJoinSubstitution([
        FindPackageShare('polebot_sensors'),
        'config',
        'ekf_odom_imu.yaml',
    ])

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

    common_params = {
        'use_sim_time': use_sim_time,
        'serial_port': serial_port,
        'auto_enable': auto_enable,
        'require_plc_enable': require_plc_enable,
        'max_go_command': max_go_command,
        'wheel_radius': 0.079,
        'wheel_base': 0.5473,
        'gear_ratio': 31.77,
        'encoder_ppr': 1000,
        'max_motor_rpm': 3000.0,
        'left.channel': 2,
        'left.command_sign': 1,
        'left.feedback_sign': 1,
        'right.channel': 1,
        'right.command_sign': -1,
        'right.feedback_sign': -1,
        'control_hz': 25.0,
        'poll_hz': 5.0,
        'publish_tf': publish_motor_tf,
    }

    rs485_gated_node = Node(
        package='polebot_bringup',
        executable='rp2040_rs485_motor_node.py',
        name='rp2040_rs485_motor_node',
        namespace='polebot',
        output='screen',
        parameters=[common_params],
        remappings=[
            ('/polebot/cmd_vel', '/polebot/cmd_vel_gated'),
            ('/polebot/odom', motor_odom_topic),
            ('/odom', motor_odom_topic),
        ],
        condition=IfCondition(use_fmr_gate),
    )

    rs485_direct_node = Node(
        package='polebot_bringup',
        executable='rp2040_rs485_motor_node.py',
        name='rp2040_rs485_motor_node',
        namespace='polebot',
        output='screen',
        parameters=[common_params],
        remappings=[
            ('/polebot/cmd_vel', '/cmd_vel'),
            ('/polebot/odom', motor_odom_topic),
            ('/odom', motor_odom_topic),
        ],
        condition=UnlessCondition(use_fmr_gate),
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', '/odom')],
        condition=IfCondition(use_imu_ekf),
    )

    return LaunchDescription([
        declare_serial_port,
        declare_auto_enable,
        declare_require_plc_enable,
        declare_use_sim_time,
        declare_use_fmr_gate,
        declare_max_go_command,
        declare_use_imu_ekf,
        safety_gate_node,
        rs485_gated_node,
        rs485_direct_node,
        ekf_node,
    ])
