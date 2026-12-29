"""Run a 2F-85 controller manager independently from the arm."""

from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import make_namespace_absolute, prefix_namespace
import xacro
import yaml


JOINT = 'robotiq_85_left_knuckle_joint'
SPEED = 'set_gripper_max_velocity'
FORCE = 'set_gripper_max_effort'


def gripper_config(namespace, com_port, mock, parallel=False):
    share = Path(get_package_share_directory('robotiq_description'))
    description = xacro.process_file(
        str(share / 'urdf/robotiq_2f_85_gripper.urdf.xacro'),
        mappings={'use_fake_hardware': str(mock).lower(), 'com_port': com_port},
    ).toxml()
    params = yaml.safe_load((share / 'config/robotiq_controllers.yaml').read_text())
    key = 'robotiq_gripper_controller'
    manager = params['controller_manager']['ros__parameters']
    official = manager[key]['type'] == 'robotiq_controllers/GripperActionController'
    if official:
        # This standalone launch only spawns the gripper, activation and joint
        # state controllers. Drop the vendor launch's unresolved substitutions.
        for name in ('robotiq_normalized_position_broadcaster', 'robotiq_gripper_status_broadcaster'):
            manager.pop(name, None)
            params.pop(name, None)
        if not parallel:
            manager[key]['type'] = 'position_controllers/GripperActionController'
            params[key]['ros__parameters'] = {'joint': JOINT}
    if parallel:
        if not official:
            manager[key]['type'] = 'parallel_gripper_action_controller/GripperActionController'
        # Match the 2F-85 driver's 100% speed and 50% force defaults.
        params[key]['ros__parameters'] = {
            'joint': JOINT,
            'max_velocity_interface': f'{JOINT}/{SPEED}',
            'max_effort_interface': f'{JOINT}/{FORCE}',
            'max_velocity': 0.15,
            'max_effort': 117.5,
        }
        if official:
            # Humble cannot infer the profile from the robot description.
            # GenericSystem has no object_status, unlike the serial driver.
            params[key]['ros__parameters'].update(
                gripper_profile='2f_85', gripper_closed_position=0.7929,
                goal_tolerance=0.02, use_object_status=not mock, allow_stalling=not mock,
            )
    if mock:
        # Start open like the simulator preview, keeping the driver's closed limit.
        robot = ET.fromstring(description)
        joint = robot.find(f"./ros2_control/joint[@name='{JOINT}']")
        if joint is None:
            raise ValueError(f'Missing Robotiq mock joint {JOINT}')
        initial = joint.find("state_interface[@name='position']/param[@name='initial_value']")
        if initial is None:
            raise ValueError('Missing Robotiq mock position initial_value')
        initial.text = '0.0'
        if parallel:
            # GenericSystem mirrors commands to these test-only state interfaces.
            for name in (SPEED, FORCE):
                if joint.find(f"command_interface[@name='{name}']") is None:
                    ET.SubElement(joint, 'command_interface', name=name)
                ET.SubElement(joint, 'state_interface', name=name)
        description = ET.tostring(robot, encoding='unicode')
        # The activation controller requires the serial driver's GPIO interfaces.
        del manager['robotiq_activation_controller']
        del params['robotiq_activation_controller']
    return description, {prefix_namespace(namespace, name): cfg for name, cfg in params.items()}


def setup(context, *, config=gripper_config):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    namespace = make_namespace_absolute(
        prefix_namespace(context.launch_configurations.get('ros_namespace'), arg('namespace'))
    )
    mock = arg('hardware') == 'mock'
    parallel = arg('parallel') == 'true'
    if parallel and not mock:
        raise ValueError('Experimental parallel gripper requires hardware:=mock')
    description, params = config(namespace, arg('com_port'), mock, parallel)
    runtime = tempfile.TemporaryDirectory(prefix='robotiq-')
    config_path = Path(runtime.name) / 'controllers.yaml'
    config_path.write_text(yaml.safe_dump(params))

    def cleanup(_context):
        runtime.cleanup()
        return []

    controllers = ['joint_state_broadcaster', 'robotiq_gripper_controller']
    if not mock:
        controllers.append('robotiq_activation_controller')
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[
                str(config_path),
                {'robot_description': ParameterValue(description, value_type=str)},
            ],
            on_exit=Shutdown(),
            output='screen',
        ),
        *[
            Node(
                package='controller_manager',
                executable='spawner',
                namespace=namespace,
                arguments=[name, '-c', prefix_namespace(namespace, 'controller_manager')],
                output='screen',
            )
            for name in controllers
        ],
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
