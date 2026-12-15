"""Publish a Kunwei wrench, optionally transformed to a TCP from TF."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    prefix = arg('sensor_prefix')
    wrench = f'/{prefix}/wrench'
    driver = PathJoinSubstitution(
        [FindPackageShare('kunwei_ft_driver'), 'launch', 'publish.launch.py']
    )
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver),
            launch_arguments={
                'host': arg('host'),
                'port': arg('port'),
                'sensor_prefix': prefix,
                'wrench_topic': wrench,
            }.items(),
        )
    ]
    if arg('target_frame'):
        actions.append(
            Node(
                package='compliant_controllers_tools',
                executable='republish_tcp_wrench.py',
                parameters=[
                    {
                        'input_topic': wrench,
                        'output_topic': f'{wrench}_tcp',
                        'target_frame': arg('target_frame'),
                    }
                ],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('hardware', choices=['real']),
            DeclareLaunchArgument('host', default_value='192.168.1.88'),
            DeclareLaunchArgument('port', default_value='5152'),
            DeclareLaunchArgument('sensor_prefix', default_value='ft_sensor'),
            DeclareLaunchArgument(
                'target_frame',
                default_value=EnvironmentVariable('WRENCH_TARGET_FRAME', default_value=''),
            ),
            OpaqueFunction(function=setup),
        ]
    )
