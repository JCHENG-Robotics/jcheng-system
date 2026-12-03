"""Read-only VMR chassis telemetry launch (domain 42).

Publishes odometry, map pose, battery, diagnostics, laser points and the TF
chain. It never calls a motion API.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    ip = LaunchConfiguration('ip')
    port = LaunchConfiguration('port')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '42'),
        DeclareLaunchArgument('ip', default_value='10.51.129.34'),
        DeclareLaunchArgument('port', default_value='9000'),
        Node(
            package='jcheng_vmr_bridge',
            executable='vmr_telemetry',
            name='vmr_telemetry',
            output='screen',
            parameters=[{
                'ip': ip,
                'port': ParameterValue(port, value_type=int),
                'publish_map_odom': True,
            }],
        ),
    ])
