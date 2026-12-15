"""OnRobot HEX UDP wrench publisher."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if not arg('ip_address'):
        raise ValueError('Set ip_address for the OnRobot HEX')
    return [
        Node(
            package='onrobot_ft_ros2',
            executable='onrobot_ft_udp_node',
            namespace=arg('namespace'),
            parameters=[
                {
                    'ip_address': arg('ip_address'),
                    'sensor_id': arg('sensor_id'),
                    'topic_name': arg('topic_name'),
                    'port': int(arg('port')),
                    'samples_per_request': 10,
                    'speed': 10,
                    'filter': 4,
                    'bias_on_start': False,
                }
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('hardware', choices=['real']),
            DeclareLaunchArgument('ip_address'),
            DeclareLaunchArgument('port', default_value='49152'),
            DeclareLaunchArgument(
                'namespace', default_value=EnvironmentVariable('TOOL_NAMESPACE', default_value='')
            ),
            DeclareLaunchArgument('sensor_id', default_value='onrobot_fts_link'),
            DeclareLaunchArgument('topic_name', default_value='wrench'),
            OpaqueFunction(function=setup),
        ]
    )
