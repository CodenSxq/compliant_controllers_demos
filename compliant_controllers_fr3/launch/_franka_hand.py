"""Run the Franka Hand driver in the arm namespace."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def setup(context):
    robot_ip = LaunchConfiguration('robot_ip').perform(context)
    if not robot_ip:
        raise ValueError('Set robot_ip for the Franka Hand')
    path = PathJoinSubstitution([FindPackageShare('franka_gripper'), 'launch', 'gripper.launch.py'])
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={
                'robot_type': 'fr3',
                'namespace': LaunchConfiguration('namespace'),
                'robot_ip': robot_ip,
                'use_fake_hardware': 'false',
            }.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
