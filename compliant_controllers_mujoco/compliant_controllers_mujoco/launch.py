"""Build a MuJoCo effort-interface launch from a robot package profile."""

from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .profile import Profile


def robot_description(profile, model_dir, headless):
    robot = ET.parse(model_dir / f'{profile.model}.urdf').getroot()
    control = ET.SubElement(robot, 'ros2_control', name=profile.hardware, type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'mujoco_ros2_control/MujocoSystemInterface'
    for name, value in {
        'mujoco_model': str(model_dir / 'scene.xml'),
        'headless': headless,
        'sim_speed_factor': '1.0',
    }.items():
        ET.SubElement(hardware, 'param', name=name).text = value
    for name, position in profile.home.items():
        joint = ET.SubElement(control, 'joint', name=name)
        ET.SubElement(joint, 'command_interface', name='effort')
        state = ET.SubElement(joint, 'state_interface', name='position')
        ET.SubElement(state, 'param', name='initial_value').text = str(position)
        ET.SubElement(joint, 'state_interface', name='velocity')
        ET.SubElement(joint, 'state_interface', name='effort')
    return ET.tostring(robot, encoding='unicode')


def setup(context, profile):
    model_dir = Path(LaunchConfiguration('model_dir').perform(context))
    headless = LaunchConfiguration('headless').perform(context)
    description = ParameterValue(robot_description(profile, model_dir, headless), value_type=str)
    actions = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': description}],
            output='screen',
        ),
        # Wall time allows controller activation while MuJoCo is paused. Physics
        # runs at 1x real time; /clock remains available for external clients.
        Node(
            package='mujoco_ros2_control',
            executable='ros2_control_node',
            parameters=[
                str(profile.share / 'config' / profile.controller_file),
                {'use_sim_time': False, 'robot_description': description},
            ],
            remappings=[('~/robot_description', '/robot_description')],
            output='screen',
            on_exit=Shutdown(),
        ),
        Node(
            package='compliant_controllers_mujoco',
            executable='start_controllers.py',
            arguments=[
                '--controller',
                LaunchConfiguration('controller_name'),
                '--model',
                profile.model,
                '--hardware',
                profile.hardware,
            ],
            output='screen',
            on_exit=lambda event, context: (
                [Shutdown(reason='Controller startup failed; see startup log')]
                if event.returncode
                else []
            ),
        ),
    ]
    if profile.world_child:
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                arguments=['0', '0', '0', '0', '0', '0', 'world', profile.world_child],
            )
        )
    return actions


def robot_launch(package):
    profile = Profile.load(package)
    return LaunchDescription(
        [
            DeclareLaunchArgument('headless', default_value='true', choices=['true', 'false']),
            DeclareLaunchArgument(
                'controller_name', default_value=profile.controllers[0], choices=profile.controllers
            ),
            DeclareLaunchArgument('model_dir', default_value=str(profile.share / 'model')),
            OpaqueFunction(function=setup, args=[profile]),
        ]
    )
