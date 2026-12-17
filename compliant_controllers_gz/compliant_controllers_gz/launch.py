"""Controller includes used by Gazebo process-exit handlers."""

from launch.actions import IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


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
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items(),
        condition=LaunchConfigurationEquals('assembly', 'bare')
    )
