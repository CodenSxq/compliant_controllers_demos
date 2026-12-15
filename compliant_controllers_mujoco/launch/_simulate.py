from launch import LaunchDescription
from launch.actions import OpaqueFunction

from compliant_controllers_mujoco.launch import setup


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
