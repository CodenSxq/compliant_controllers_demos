"""Gazebo launch actions with explicit paused and headless settings."""

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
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


def configured_gazebo(context, world, show_gazebo_gui, controller_debug, paused=False):
    world_file = context.perform_substitution(world)
    gui_flag = context.perform_substitution(show_gazebo_gui).lower() in ('true', '1', 'yes')
    debug_flag = context.perform_substitution(controller_debug).lower() in ('true', '1', 'yes')

    verbosity = None if gui_flag else (4 if debug_flag else 2)
    return [gazebo(world_file, gui=gui_flag, paused=paused, verbosity=verbosity)]


def controller_wrapper(*, joint=False, **arguments):
    """Forward the shared Gazebo options and robot-specific frames to ros2_control."""
    wrapper = 'joint' if joint else 'cartesian'
    path = PathJoinSubstitution([
        FindPackageShare('compliant_controllers'), 'launch', f'{wrapper}_wrapper.launch.py'
    ])
    arguments.setdefault('impl_library', f'lib{wrapper}_impedance_impl.so')
    arguments.setdefault('robot_description_node', '/robot_state_publisher')
    arguments['robot_description_param'] = 'robot_description'
    if not joint:
        for name in (
            'gravity_compensation_enabled', 'dithering_enabled', 'friction_compensation_enabled',
            'max_step_guard_enabled', 'friction_model', 'friction_scale', 'friction_use_gating',
            'log_file', 'publish_world_to_base',
        ):
            arguments[name] = LaunchConfiguration(name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )
