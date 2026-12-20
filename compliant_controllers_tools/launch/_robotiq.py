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


def gripper_config(namespace, com_port, mock):
    share = Path(get_package_share_directory('robotiq_description'))
    description = xacro.process_file(
        str(share / 'urdf/robotiq_2f_85_gripper.urdf.xacro'),
        mappings={'use_fake_hardware': str(mock).lower(), 'com_port': com_port},
    ).toxml()
    params = yaml.safe_load((share / 'config/robotiq_controllers.yaml').read_text())
    if mock:
        # Start open like the simulator preview, keeping the driver's closed limit.
        robot = ET.fromstring(description)
        initial = robot.find(
            "./ros2_control/joint[@name='robotiq_85_left_knuckle_joint']"
            "/state_interface[@name='position']/param[@name='initial_value']"
        )
        if initial is None:
            raise ValueError('Missing Robotiq mock position initial_value')
        initial.text = '0.0'
        description = ET.tostring(robot, encoding='unicode')
        # The activation controller requires the serial driver's GPIO interfaces.
        del params['controller_manager']['ros__parameters']['robotiq_activation_controller']
        del params['robotiq_activation_controller']
    return description, {prefix_namespace(namespace, name): cfg for name, cfg in params.items()}


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    namespace = make_namespace_absolute(
        prefix_namespace(context.launch_configurations.get('ros_namespace'), arg('namespace'))
    )
    mock = arg('hardware') == 'mock'
    description, params = gripper_config(namespace, arg('com_port'), mock)
    runtime = tempfile.TemporaryDirectory(prefix='robotiq-')
    config = Path(runtime.name) / 'controllers.yaml'
    config.write_text(yaml.safe_dump(params))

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
                str(config),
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
