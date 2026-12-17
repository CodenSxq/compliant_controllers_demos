"""Build a MuJoCo effort-interface launch from a robot package profile."""

import os
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

from launch.actions import ExecuteProcess, OpaqueFunction, RegisterEventHandler, SetLaunchConfiguration, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .profile import Profile


def robot_description(profile, model_dir, headless, scene=None):
    robot = ET.parse(model_dir / f'{profile.model}.urdf').getroot()
    control = ET.SubElement(robot, 'ros2_control', name=profile.hardware, type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'mujoco_ros2_control/MujocoSystemInterface'
    for name, value in {
        'mujoco_model': str(scene or model_dir / 'scene.xml'),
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


def setup(context):
    profile = Profile.load(LaunchConfiguration('robot_package').perform(context))
    controller = LaunchConfiguration('controller_name').perform(context)
    if controller not in profile.controllers:
        raise ValueError(f'Unknown controller {controller} for {profile.model}. Choose from {profile.controllers}')
    model_dir = Path(LaunchConfiguration('model_dir').perform(context))
    headless = LaunchConfiguration('headless').perform(context)
    enabled = (profile.model == 'fr3' and os.getenv('FR3_SIM_SENSORS', '').lower() in ('1', 'true')
               and LaunchConfiguration('assembly').perform(context) != 'bare')
    scene = model_dir / 'scene.xml'
    if enabled:
        workspace = tempfile.TemporaryDirectory(prefix='fr3-mujoco-')
        scene = Path(workspace.name) / 'scene.xml'
    description = robot_description(profile, model_dir, headless, scene)
    actions = [SetLaunchConfiguration('model_xml', description)]
    startup = [
        Node(package='mujoco_ros2_control', executable='ros2_control_node', output='screen',
             on_exit=Shutdown(), remappings=[('~/robot_description', '/robot_description')],
             parameters=[str(profile.share / 'config' / profile.controller_file), {
                 # Wall time lets controllers activate while physics is paused.
                 'use_sim_time': False, 'robot_description': ParameterValue(description, value_type=str),
             }]),
        # The startup helper waits for the manager and reports a failed activation.
        Node(
            package='compliant_controllers_mujoco',
            executable='start_controllers.py',
            arguments=[
                '--robot', profile.share.name.removeprefix('compliant_controllers_'),
                '--tools', LaunchConfiguration('assembly'),
                '--parent', LaunchConfiguration('tool_parent'),
                '--tcp', LaunchConfiguration('tcp'),
                '--controller',
                controller,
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

    if not enabled:
        return actions + startup

    python = os.getenv('MUJOCO_PYTHON', sys.executable)

    def prepared(event, context):
        if event.returncode:
            return [Shutdown(reason='MuJoCo tool preparation failed')]
        if ET.parse(scene).find(".//camera[@name='d405']") is not None:
            startup.append(ExecuteProcess(
                cmd=[python, '-m', 'compliant_controllers_mujoco.camera', str(scene)],
                output='screen', on_exit=Shutdown()))
        return startup

    # The Tools publisher may be part of this launch. Keep the event loop free
    # while waiting for its URDF and let the arm publisher start immediately.
    return actions + [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: workspace.cleanup())])),
        ExecuteProcess(cmd=[python, '-m', 'compliant_controllers_mujoco.tools',
                            str(model_dir / 'scene.xml'), str(scene), LaunchConfiguration('tool_parent')],
                       output='screen', on_exit=prepared),
    ]
