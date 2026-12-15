"""Gazebo launch actions with explicit paused and headless settings."""

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def gazebo(world, *, gui, paused=False, verbosity=None, headless_rendering=True):
    args = [str(world)]
    if not paused:
        args.append('-r')
    if verbosity is not None:
        args.extend(['-v', str(verbosity)])
    if not gui:
        args.append('-s')
        if headless_rendering:
            args.append('--headless-rendering')
    launch = PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch),
        launch_arguments={'gz_args': ' '.join(args)}.items(),
    )
