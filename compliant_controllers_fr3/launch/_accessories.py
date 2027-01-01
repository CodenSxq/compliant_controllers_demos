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

    drivers = arg('enabled_drivers').split(',')

    def enabled(name):
        return name in drivers

    actions = []
    if enabled('kwr75b'):
        actions.append(
            include(
                'kunwei',
                host=arg('sensor_host'),
                port=arg('sensor_port'),
                acquisition_mode=arg('sensor_acquisition_mode'),
                polling_rate_hz=arg('sensor_polling_rate_hz'),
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
