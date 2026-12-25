"""Compose the independent drivers for an FR3 assembly."""

from compliant_controllers_fr3.models import FT
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(name, package='compliant_controllers_tools', **arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', name + '.launch.xml'])
    return GroupAction(
        scoped=True,
        forwarding=False,
        actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(path),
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
                target_frame=arg('tcp') if arg('tcp') != FT else '',
            )
        )
        if arg('zero') == 'true':
            actions.append(ExecuteProcess(
                name='zero_kwr75b', output='screen',
                cmd=['timeout', '15s', 'sh', '-c',
                     'ros2 topic echo /ft_sensor/wrench geometry_msgs/msg/WrenchStamped '
                     '--qos-reliability best_effort --once >/dev/null && '
                     'ros2 service call /ft_sensor/zero std_srvs/srv/Trigger'],
            ))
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
    return LaunchDescription([OpaqueFunction(function=setup)])
