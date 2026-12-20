"""Kinematic tool model attached to an existing robot TF tree. No physical drivers."""

import os
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from compliant_controllers_tools.assembly import driver_parts, identity, tool_xml
from compliant_controllers_tools.fzi import simulation_model


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    robot, parent, tools = arg('robot'), arg('parent_frame'), arg('assembly')
    if not all(re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) for name in (robot, parent)):
        raise ValueError('Expected a robot name and an unqualified end frame')
    assembly, tips, tcp = identity(robot, tools, arg('tcp'), parent)
    parts = driver_parts(assembly)
    if context.launch_configurations.get('load_gripper', 'false').lower() in ('true', '1', 'yes'):
        raise ValueError('Disable load_gripper before selecting demo tools')
    share = Path(get_package_share_directory('compliant_controllers_tools'))
    xml = tool_xml(robot, parent, assembly)
    namespace = f'/{robot}/tools'
    actions = simulation_model(robot, parent, xml, assembly, tips, tcp, arg('arm_description'))
    remaps = []
    if 'robotiq' in parts:
        gripper = f'/{robot}/robotiq'
        remaps.append(('joint_states', gripper + '/joint_states'))
        if arg('external_gripper') == 'false':
            actions.append(IncludeLaunchDescription(
                AnyLaunchDescriptionSource(str(share / 'launch/robotiq.launch.xml')),
                launch_arguments={'namespace': gripper, 'hardware': 'mock'}.items(),
            ))
    elif 'hand' in parts:
        actions.append(Node(package='joint_state_publisher', executable='joint_state_publisher',
                            namespace=namespace))
    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher', namespace=namespace,
        parameters=[{'robot_description': ParameterValue(xml, value_type=str)}], remappings=remaps,
    ))
    wrist_load = {'kwr75b', 'hand'} <= parts or assembly == 'plate_kwr75b_robotiq_xense_d405'
    if (robot == 'fr3' and wrist_load
            and os.getenv('FR3_SIM_SENSORS', '').lower() in ('1', 'true')):
        actions.append(Node(
            package='compliant_controllers_tools', executable='sim_wrist.py',
            namespace=namespace, output='screen',
            parameters=[{'tool_xml': ParameterValue(xml, value_type=str)}],
        ))
    if parts & {'kwr75b', 'onrobot'}:
        actions.append(Node(
            package='compliant_controllers_tools', executable='republish_tcp_wrench.py',
            namespace=namespace, parameters=[{
                'input_topic': 'wrench', 'output_topic': 'wrench_tcp', 'target_frame': tcp,
            }],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
