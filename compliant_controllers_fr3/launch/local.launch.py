"""FR3 with an FZI-sourced controller model. Defaults to model preview."""

import json
import os
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

from compliant_controllers_fr3.models import FLANGE, TIPS, description, public_model

NAME = 'cartesian_impedance_controller'
FZI = '/fr3/fzi'


def mock_arm(xml, sources):
    robot = public_model(xml)
    control = ET.SubElement(robot, 'ros2_control', name='offline', type='system')
    ET.SubElement(ET.SubElement(control, 'hardware'), 'plugin').text = (
        'mock_components/GenericSystem'
    )
    for i, q in enumerate([0, -0.785, 0, -2.356, 0, 1.57, 0.785], 1):
        joint = ET.SubElement(control, 'joint', name=f'fr3_joint{i}')
        ET.SubElement(joint, 'command_interface', name='effort')
        for key in ['position', 'velocity', 'effort']:
            state = ET.SubElement(joint, 'state_interface', name=key)
            ET.SubElement(state, 'param', name='initial_value').text = str(
                q if key == 'position' else 0.0
            )
    config = Path(get_package_share_directory('compliant_controllers_fr3')) / 'config/fr3_controllers.yaml'
    xml = ET.tostring(robot, encoding='unicode')
    description = ParameterValue(xml, value_type=str)
    # Test replacement of the driver description with a kinematic snapshot.
    params = yaml.safe_load(config.read_text())
    params['/**'][NAME]['ros__parameters']['robot_description'] = xml
    runtime = tempfile.TemporaryDirectory(prefix='fr3-fzi-mock-')
    description_path = Path(runtime.name) / 'mounted.urdf'
    description_path.write_text(xml)
    config = Path(runtime.name) / 'mock.yaml'
    config.write_text(yaml.safe_dump(params))
    return [
        RegisterEventHandler(
            OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context: runtime.cleanup())])
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace='fr3',
            parameters=[str(config), {'robot_description': description, 'update_rate': 100}],
            remappings=[('joint_states', 'arm/joint_states')] if sources else [],
            output='screen',
            on_exit=Shutdown(),
        ),
        *([Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            namespace='fr3',
            arguments=[str(description_path)],
            parameters=[{'source_list': ['arm/joint_states', *sources], 'rate': 30}],
        )] if sources else []),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace='fr3',
            parameters=[{'robot_description': description}],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace='fr3',
            arguments=['joint_state_broadcaster', '-c', '/fr3/controller_manager'],
        ),
    ]


def include(package, launch, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / launch
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items()
    )


def model_nodes(assembly, xml, tcp):
    """Preserve all flange offsets and parallel branches below an identity mount."""
    robot = ET.fromstring(xml)
    if robot.find('ros2_control') is not None:
        raise ValueError('Driver interfaces in the kinematic model')
    tips = TIPS[assembly]
    nodes = []
    if assembly != 'bare':
        for parent in robot.findall('joint/parent'):
            if parent.get('link') == FLANGE:
                parent.set('link', 'tool_adapter')
        ET.SubElement(robot, 'link', name='tool_adapter')
        joint = ET.SubElement(robot, 'joint', name='adapter_mount', type='fixed')
        ET.SubElement(joint, 'parent', link=FLANGE)
        ET.SubElement(joint, 'child', link='tool_adapter')
        semantic = ET.Element('robot', name=robot.get('name'))
        arm = ET.SubElement(semantic, 'group', name='arm')
        ET.SubElement(arm, 'chain', base_link='fr3_link0', tip_link=FLANGE)
        group = ET.SubElement(semantic, 'group', name=assembly)
        for tip in tips:
            ET.SubElement(group, 'link', name=tip)
        nodes.extend(
            [
                Node(
                    package='compliant_controllers_fr3',
                    executable='srdf_publisher.py',
                    namespace=FZI,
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
                    namespace=FZI,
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
            namespace=FZI,
            parameters=[{'robot_description': desc}],
            on_exit=Shutdown(),
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
        *nodes,
        Node(
            package='compliant_controllers_fr3',
            executable='mounted_model.py',
            namespace=FZI,
            parameters=[
                {'reference_xml': desc, 'assembly': assembly, 'active_tcp': tcp, 'tips': tips}
            ],
            output='screen',
            on_exit=Shutdown(),
        ),
    ]


def start_with_model(assembly, tcp, mode, arg):
    # The arm driver and the controller consume the same snapshot. Only the
    # driver gets ros2_control interfaces, never an accessory plugin.
    runtime = tempfile.TemporaryDirectory(prefix='fr3-mounted-')
    snapshot = Path(runtime.name) / 'mounted.urdf'
    lib = Path(get_package_prefix('compliant_controllers_fr3')) / 'lib/compliant_controllers_fr3'
    resolve = ExecuteProcess(
        cmd=[str(lib / 'resolve_tool.py'), '--model-node', FZI + '/mounted_model',
             '--assembly', assembly, '--tcp', tcp, '--output', str(snapshot)],
        output='screen',
    )
    controller = arg('controller')
    activate = arg('start_controller') == 'true'
    robot_ip = arg('robot_ip')

    def ready(event, context):
        if event.returncode:
            return [Shutdown(reason='Mounted model unavailable or inconsistent')]
        sources = []
        if 'hand' in assembly:
            sources.append('franka_gripper/joint_states')
        if 'robotiq' in assembly:
            sources.append('robotiq/joint_states')
        if mode == 'mock':
            actions = mock_arm(snapshot.read_text(encoding='utf-8'), sources)
        else:
            path, mappings = description(assembly)
            arm = include(
                'compliant_controllers_fr3', 'fr3_hardware.launch.py',
                robot_ip=robot_ip, description_file=str(path),
                description_mappings=json.dumps(mappings), mounted_urdf=str(snapshot),
                extra_joint_state_sources=json.dumps(sources),
                controller_name='none', load_gripper='false',
            )
            actions = [GroupAction(actions=[arm])]
        if controller != 'none':
            cmd = [str(lib / 'configure_tool_controller.py'), '--model-file', str(snapshot),
                   '--controller', controller, '--control-frame', FLANGE,
                   '--compliance-frame', tcp]
            if activate:
                cmd.append('--activate')
            configure = ExecuteProcess(cmd=cmd, output='screen')

            def configured(event, context):
                if event.returncode:
                    return [Shutdown(reason='Failed to configure controller')]
                return []

            actions.extend([
                RegisterEventHandler(OnProcessExit(target_action=configure, on_exit=configured)),
                configure,
            ])
        return actions

    return [
        RegisterEventHandler(
            OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context: runtime.cleanup())])
        ),
        RegisterEventHandler(OnProcessExit(target_action=resolve, on_exit=ready)),
        resolve,
    ]


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    assembly, mode, component = arg('assembly'), arg('hardware'), arg('component')
    tcp = TIPS[assembly][0] if arg('tcp') == 'auto' else arg('tcp')
    if mode == 'mock' and os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('Set ROS_LOCALHOST_ONLY=1 and use an isolated domain for mock control')
    if tcp not in [FLANGE, *TIPS[assembly]]:
        raise ValueError(f'{tcp} is not a TCP for {assembly}')
    if (
        mode == 'real'
        and component == 'all'
        and 'onrobot' in assembly
        and not arg('onrobot_ip_address')
    ):
        raise ValueError('Set onrobot_ip_address for the HEX sensor')
    if mode == 'real' and component in ('all', 'robot') and not arg('robot_ip'):
        raise ValueError('Set robot_ip for the real arm')
    if component == 'accessories' and assembly == 'bare':
        raise ValueError('No accessory is mounted on a bare FR3')
    if component == 'accessories' and mode != 'real':
        raise ValueError('Accessory drivers require hardware:=real')
    if component in ('all', 'model') or mode == 'preview':
        path, mappings = description(assembly)
        xml = xacro.process_file(str(path), mappings=mappings).toxml()
    actions = []
    if component in ('all', 'model'):
        actions += model_nodes(assembly, xml, tcp)
    if component in ('robot', 'all'):
        if mode == 'preview':
            desc = {'robot_description': ParameterValue(xml, value_type=str)}
            actions += [
                Node(
                    package='robot_state_publisher',
                    executable='robot_state_publisher',
                    namespace='fr3',
                    parameters=[desc],
                ),
                Node(
                    package='joint_state_publisher',
                    executable='joint_state_publisher',
                    namespace='fr3',
                    parameters=[
                        desc,
                        {
                            'rate': 10,
                            'zeros.fr3_joint2': -0.785,
                            'zeros.fr3_joint4': -2.356,
                            'zeros.fr3_joint6': 1.57,
                            'zeros.fr3_joint7': 0.785,
                        },
                    ],
                ),
            ]
        else:
            actions.extend(start_with_model(assembly, tcp, mode, arg))
    if mode == 'real' and component in ('all', 'accessories') and assembly != 'bare':
        actions.append(
            include(
                'compliant_controllers_fr3',
                'accessories.launch.py',
                assembly=assembly,
                hardware='real',
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('assembly', default_value='bare', choices=list(TIPS)),
            DeclareLaunchArgument(
                'hardware', default_value='preview', choices=['preview', 'mock', 'real']
            ),
            DeclareLaunchArgument(
                'component', default_value='all', choices=['all', 'model', 'robot', 'accessories']
            ),
            DeclareLaunchArgument('tcp', default_value='auto'),
            DeclareLaunchArgument('robot_ip', default_value=''),
            DeclareLaunchArgument(
                'driver',
                default_value='all',
                choices=['all', 'kwr75b', 'hand', 'd405', 'onrobot', 'robotiq'],
            ),
            DeclareLaunchArgument('com_port', default_value='/dev/ttyUSB0'),
            DeclareLaunchArgument('sensor_host', default_value='192.168.1.88'),
            DeclareLaunchArgument('sensor_port', default_value='5152'),
            DeclareLaunchArgument('camera_serial_no', default_value=''),
            DeclareLaunchArgument('onrobot_ip_address', default_value=''),
            DeclareLaunchArgument('onrobot_port', default_value='49152'),
            DeclareLaunchArgument(
                'controller',
                default_value=NAME,
                choices=[NAME, 'joint_impedance_controller', 'none'],
            ),
            DeclareLaunchArgument(
                'start_controller', default_value='false', choices=['true', 'false']
            ),
            OpaqueFunction(function=setup),
        ]
    )
