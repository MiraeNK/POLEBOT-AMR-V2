from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    can_interface = LaunchConfiguration('can_interface')
    auto_enable = LaunchConfiguration('auto_enable')
    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('auto_enable', default_value='false'),
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('roboteq_canopen_driver'),
                'config',
                'roboteq_params.yaml',
            ]),
        ),
        Node(
            package='roboteq_canopen_driver',
            executable='roboteq_canopen_node',
            name='roboteq_canopen_node',
            namespace='polebot',
            output='screen',
            parameters=[
                config_file,
                {
                    'can_interface': can_interface,
                    'auto_enable': auto_enable,
                },
            ],
            remappings=[
                ('/polebot/cmd_vel', '/cmd_vel'),
                ('/polebot/odom', '/odom'),
            ],
        ),
    ])
