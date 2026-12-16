"""Start a private FZI model and expose its validated startup snapshot."""

from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from launch.actions import OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def model_nodes(assembly, xml, tcp, tips, base, parent_link, namespace, tool_children=None):
    """Preserve all flange offsets and parallel branches below an identity mount."""
    robot = ET.fromstring(xml)
    if robot.find('ros2_control') is not None:
        raise ValueError('Driver interfaces in the kinematic model')
    nodes = []
    if assembly != 'bare':
        for joint in robot.findall('joint'):
            parent = joint.find('parent')
            if tool_children is not None and joint.find('child').get('link') not in tool_children:
                continue
            if parent.get('link') == parent_link:
                parent.set('link', 'tool_adapter')
        ET.SubElement(robot, 'link', name='tool_adapter')
        joint = ET.SubElement(robot, 'joint', name='adapter_mount', type='fixed')
        ET.SubElement(joint, 'parent', link=parent_link)
        ET.SubElement(joint, 'child', link='tool_adapter')
        semantic = ET.Element('robot', name=robot.get('name'))
        arm = ET.SubElement(semantic, 'group', name='arm')
        ET.SubElement(arm, 'chain', base_link=base, tip_link=parent_link)
        group = ET.SubElement(semantic, 'group', name=assembly)
        for tip in tips:
            ET.SubElement(group, 'link', name=tip)
        nodes.extend(
            [
                Node(
                    package='compliant_controllers_tools',
                    executable='srdf_publisher.py',
                    namespace=namespace,
                    parameters=[
                        {
                            'robot_description_semantic': ParameterValue(
                                ET.tostring(semantic, encoding='unicode'), value_type=str
                            )
                        }
                    ],
                    on_exit=Shutdown(),
                ),
                Node(
                    package='tool_change_manager',
                    executable='tool_change_manager',
                    namespace=namespace,
                    parameters=[
                        {
                            'tools': [assembly],
                            assembly + '.root_link': 'tool_adapter',
                            assembly + '.tip_links': tips,
                        }
                    ],
                    on_exit=Shutdown(),
                ),
            ]
        )
    desc = ParameterValue(ET.tostring(robot, encoding='unicode'), value_type=str)
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{'robot_description': desc}],
            on_exit=Shutdown(),
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        *nodes,
        Node(
            package='compliant_controllers_tools',
            executable='mounted_model.py',
            namespace=namespace,
            parameters=[
                {'reference_xml': desc, 'assembly': assembly, 'active_tcp': tcp, 'tips': tips,
                 'parent_link': parent_link}
            ],
            output='screen',
            on_exit=Shutdown(),
        ),
    ]


def combine(arm_xml, tool_xml, parent):
    """Keep only kinematics and preserve any existing branches on the flange."""
    arm = ET.fromstring(arm_xml)
    tool = ET.fromstring(tool_xml)
    for element in list(arm):
        if element.tag not in ('link', 'joint', 'material'):
            arm.remove(element)
    links = {link.get('name') for link in arm.findall('link')}
    children = {joint.find('child').get('link') for joint in arm.findall('joint')}
    roots = links - children
    if parent not in links or len(roots) != 1:
        raise ValueError(f'Invalid arm or unknown tool parent {parent}')
    tool_links = {link.get('name') for link in tool.findall('link')}
    if links & tool_links != {parent}:
        raise ValueError('Arm and tool must share only the mounting frame')
    for elem in tool:
        if elem.tag != 'link' or elem.get('name') != parent:
            arm.append(elem)
    return ET.tostring(arm, encoding='unicode'), roots.pop(), tool_links - {parent}


def simulation_model(robot, parent, tool_xml, assembly, tips, tcp, topic):
    runtime = tempfile.TemporaryDirectory(prefix='fzi-arm-')
    path = Path(runtime.name) / 'arm.urdf'
    namespace = f'/{robot}/fzi'
    read = Node(package='compliant_controllers_tools', executable='read_arm.py',
                namespace=namespace, arguments=[topic, str(path)], output='screen')

    def ready(event, context):
        if event.returncode:
            return [Shutdown(reason='Missing simulator description')]
        xml, base, children = combine(path.read_text(), tool_xml, parent)
        return model_nodes(assembly, xml, tcp, tips, base, parent, namespace, children)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: runtime.cleanup())])),
        RegisterEventHandler(OnProcessExit(target_action=read, on_exit=ready)),
        read,
    ]
