"""Rizon 4s effort control in Gazebo Fortress, paused until controllers activate."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    controller = LaunchConfiguration('controller_name').perform(context)
    model = Path(LaunchConfiguration('model_dir').perform(context)) / 'rizon4s.urdf'
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', 'rizon4s', '-name', 'rizon4s', '-file', str(model)], output='screen')
    controllers = ['joint_state_broadcaster']
    if LaunchConfiguration('assembly').perform(context) == 'bare':
        controllers.append(controller)
    spawners = [Node(package='controller_manager', executable='spawner',
        arguments=[name, '--controller-manager-timeout', '60'], output='screen',
        on_exit=lambda event, context: [Shutdown(reason='Controller spawner failed')] if event.returncode else [])
        for name in controllers]
    gate = Node(package='compliant_controllers_gz', executable='resume_gazebo_when_controller_ready.py',
        arguments=['--controller', controller, '--world', 'rizon4s', '--timeout', '90'],
        output='screen', on_exit=lambda event, context: [Shutdown(reason='Gazebo startup failed')] if event.returncode else [])
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(model.read_text(), value_type=str), 'use_sim_time': True}], output='screen'),
        RegisterEventHandler(OnProcessExit(target_action=spawn,
            on_exit=lambda event, context: spawners + [gate] if event.returncode == 0 else [Shutdown(reason='Robot spawn failed')])),
        spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=setup),
    ])
