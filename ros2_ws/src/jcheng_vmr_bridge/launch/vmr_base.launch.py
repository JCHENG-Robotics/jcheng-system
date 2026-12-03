"""Gated VMR base executor launch (domain 42).

`enabled` defaults to false and must be set by an operator. Even when enabled,
the node only accepts the system-gated `/jcheng/base/exec` topic and applies
its own bound and deadman on top.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    ip = LaunchConfiguration('ip')
    port = LaunchConfiguration('port')
    enabled = LaunchConfiguration('enabled')
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '42'),
        DeclareLaunchArgument('ip', default_value='10.51.129.34'),
        DeclareLaunchArgument('port', default_value='9000'),
        DeclareLaunchArgument('enabled', default_value='false'),
        Node(
            package='jcheng_vmr_bridge',
            executable='vmr_base_executor',
            name='vmr_base_executor',
            output='screen',
            parameters=[{
                'ip': ip,
                'port': ParameterValue(port, value_type=int),
                'enabled': ParameterValue(enabled, value_type=bool),
            }],
        ),
    ])
