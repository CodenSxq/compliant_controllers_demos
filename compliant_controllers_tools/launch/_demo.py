"""Kinematic tool model attached to an existing robot TF tree. No physical drivers."""

from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def selection(value):
    parts = value.split(',')
    unknown = set(parts) - {'kwr75b', 'onrobot', 'robotiq', 'hand', 'd405'}
    if unknown or len(parts) != len(set(parts)):
        raise ValueError(f'Unknown or duplicate demo tools: {value}')
    if {'kwr75b', 'onrobot'} <= set(parts) or {'hand', 'robotiq'} <= set(parts):
        raise ValueError('Select at most one force sensor and one gripper')
    return set(parts)


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    robot, parent, tools = arg('robot'), arg('parent_frame'), arg('tools')
    if not all(re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) for name in (robot, parent)):
        raise ValueError('Expected a robot name and an unqualified end frame')
    parts = selection(tools)
    if context.launch_configurations.get('load_gripper', 'false').lower() in ('true', '1', 'yes'):
        raise ValueError('Disable load_gripper before selecting demo tools')
    share = Path(get_package_share_directory('compliant_controllers_tools'))
    xml = xacro.process_file(str(share / 'urdf/demo.urdf.xacro'), mappings={
        'parent': parent, 'robot': robot, 'tools': tools,
    }).toxml()
    namespace = f'/{robot}/tools'
    actions = []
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
    if parts & {'kwr75b', 'onrobot'}:
        target = parent
        if 'robotiq' in parts:
            target = 'robotiq_85_base_link'
        elif 'hand' in parts:
            target = robot + '_hand_tcp'
        actions.append(Node(
            package='compliant_controllers_tools', executable='republish_tcp_wrench.py',
            namespace=namespace, parameters=[{
                'input_topic': 'wrench', 'output_topic': 'wrench_tcp', 'target_frame': target,
            }],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
