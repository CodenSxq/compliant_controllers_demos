"""SpaceMouse input and CartesianCommand bridge for an independently launched robot."""

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bridge_parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=str)
        for name in ('base_frame', 'ee_frame', 'output_topic')
    }
    bridge_parameters['input_topic'] = 'franka_controller/target_cartesian_velocity_percent'
    bridge_parameters['use_sim_time'] = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)
    for name in ('linear_scale', 'angular_scale', 'deadband', 'publish_hz',
                 'command_timeout', 'max_linear_step', 'max_angular_step',
                 'k_lin', 'k_rot', 'damping_ratio'):
        bridge_parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=float)

    return LaunchDescription([
        Node(
            package='spacemouse_publisher', executable='pyspacemouse_publisher',
            name='spacemouse_publisher', namespace=LaunchConfiguration('namespace'),
            output='screen', parameters=[{
                'device_path': ParameterValue(LaunchConfiguration('device_path'), value_type=str),
                'operator_position_front': ParameterValue(
                    LaunchConfiguration('operator_position_front'), value_type=bool),
            }],
        ),
        Node(
            package='spacemouse_teleop', executable='spacemouse_to_cartesian_command.py',
            name='spacemouse_to_cartesian_command', namespace=LaunchConfiguration('namespace'),
            output='screen', parameters=[bridge_parameters],
        ),
    ])
