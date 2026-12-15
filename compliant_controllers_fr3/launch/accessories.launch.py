"""Compose the independent drivers for an FR3 assembly."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from compliant_controllers_fr3.models import TIPS


def include(name, package='compliant_controllers_tools', **arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', name + '.launch.py'])
    return GroupAction(
        scoped=True,
        forwarding=False,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path),
                launch_arguments={'hardware': 'real', **arguments}.items(),
            )
        ],
    )


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    assembly = arg('assembly')
    tools = assembly.split('_')
    selected = arg('driver')
    if selected != 'all' and selected not in tools:
        raise ValueError(f'{selected} is not mounted on {assembly}')

    def enabled(name):
        return name in tools and selected in (name, 'all')

    actions = []
    if enabled('kwr75b'):
        actions.append(
            include(
                'kunwei',
                host=arg('sensor_host'),
                port=arg('sensor_port'),
                target_frame='fr3_hand_tcp' if 'hand' in tools else '',
            )
        )
    if enabled('hand'):
        actions.append(
            include(
                'franka_hand',
                package='compliant_controllers_fr3',
                robot_ip=arg('robot_ip'),
            )
        )
    if enabled('d405'):
        actions.append(include('d405', camera_serial_no=arg('camera_serial_no')))
    if enabled('onrobot'):
        actions.append(
            include(
                'onrobot',
                namespace='fr3',
                ip_address=arg('onrobot_ip_address'),
                port=arg('onrobot_port'),
            )
        )
    if enabled('robotiq'):
        actions.append(include('robotiq', namespace='fr3/robotiq', com_port=arg('com_port')))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('hardware', choices=['real']),
            DeclareLaunchArgument('assembly', choices=[name for name in TIPS if name != 'bare']),
            DeclareLaunchArgument('driver', default_value='all'),
            DeclareLaunchArgument('robot_ip', default_value=''),
            DeclareLaunchArgument('com_port', default_value='/dev/ttyUSB0'),
            DeclareLaunchArgument('sensor_host', default_value='192.168.1.88'),
            DeclareLaunchArgument('sensor_port', default_value='5152'),
            DeclareLaunchArgument('camera_serial_no', default_value='auto'),
            DeclareLaunchArgument('onrobot_ip_address', default_value=''),
            DeclareLaunchArgument('onrobot_port', default_value='49152'),
            OpaqueFunction(function=setup),
        ]
    )
