"""Only accessory drivers. The FR3 control node runs separately."""

import json
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def gripper(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    # Keep serial gripper hardware out of the arm's 1 kHz control loop.
    description = xacro.process_file(
        value('description_file'),
        mappings={
            **json.loads(value('description_mappings')),
            'robot_ip': value('robot_ip'),
            'ros2_control': 'false',
            'include_ros2_control': 'true',
            'use_fake_hardware': 'false',
        },
    ).toxml()
    runtime = tempfile.TemporaryDirectory(prefix='robotiq-')
    config = os.path.join(runtime.name, 'robotiq.yaml')
    with open(
        os.path.join(
            get_package_share_directory('robotiq_description'), 'config', 'robotiq_controllers.yaml'
        ),
        encoding='utf-8',
    ) as stream:
        params = yaml.safe_load(stream)
    with open(config, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(
            {f'/fr3/robotiq/{name}': settings for name, settings in params.items()}, stream
        )

    def cleanup(_context):
        runtime.cleanup()
        return []

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace='fr3/robotiq',
            parameters=[config, {'robot_description': description}],
            on_exit=Shutdown(),
            output='screen',
        ),
        *[
            Node(
                package='controller_manager',
                executable='spawner',
                namespace='fr3/robotiq',
                arguments=[name, '-c', '/fr3/robotiq/controller_manager'],
                output='screen',
            )
            for name in (
                'joint_state_broadcaster',
                'robotiq_gripper_controller',
                'robotiq_activation_controller',
            )
        ],
    ]


def include(package, file, **kwargs):
    path = os.path.join(get_package_share_directory(package), 'launch', file)
    return GroupAction(
        scoped=True,
        forwarding=False,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path), launch_arguments=kwargs.items()
            )
        ],
    )


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    if arg('hardware') != 'real':
        raise ValueError('Use local.launch.py in preview or mock mode without drivers')
    tools = arg('assembly').split('_')
    selected = arg('driver')
    if selected != 'all' and selected not in tools:
        raise ValueError(f'{selected} is not mounted on {arg("assembly")}')

    def enabled(name):
        return name in tools and selected in (name, 'all')

    actions = []
    if enabled('kwr75b'):
        actions.append(
            include(
                'kunwei_ft_driver',
                'publish.launch.py',
                host=arg('sensor_host'),
                port=arg('sensor_port'),
                sensor_prefix='ft_sensor',
            )
        )
        if 'hand' in tools:
            actions.append(
                Node(
                    package='fr3_tools',
                    executable='republish_tcp_wrench.py',
                    parameters=[
                        {
                            'input_topic': '/ft_sensor/wrench',
                            'output_topic': '/ft_sensor/wrench_tcp',
                            'target_frame': 'fr3_hand_tcp',
                        }
                    ],
                )
            )
    if enabled('hand'):
        if not arg('robot_ip'):
            raise ValueError('Set robot_ip for the Franka Hand')
        actions.append(
            include(
                'franka_gripper',
                'gripper.launch.py',
                robot_type='fr3',
                namespace='fr3',
                robot_ip=arg('robot_ip'),
                use_fake_hardware='false',
            )
        )
    if enabled('d405'):
        serial = '' if arg('camera_serial_no') == 'auto' else arg('camera_serial_no').lstrip('_')
        actions.append(
            include(
                'realsense2_camera',
                'rs_launch.py',
                device_type='D405',
                serial_no='_' + serial if serial else "''",
                camera_name='d405',
                camera_namespace='camera',
                publish_tf='true',
                base_frame_id='link',
                enable_color='true',
            )
        )
        # The real camera origin coincides with the Xacro's camera envelope.
        actions.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='d405_mount_tf',
                arguments=['--frame-id', 'd405_camera_envelope', '--child-frame-id', 'd405_link'],
            )
        )
    if enabled('onrobot'):
        if not arg('onrobot_ip_address'):
            raise ValueError('Set onrobot_ip_address for the HEX sensor')
        actions.append(
            Node(
                package='onrobot_ft_ros2',
                executable='onrobot_ft_udp_node',
                namespace='fr3',
                parameters=[
                    {
                        'ip_address': arg('onrobot_ip_address'),
                        'sensor_id': 'onrobot_fts_link',
                        'topic_name': 'wrench',
                        'port': int(arg('onrobot_port')),
                        'samples_per_request': 10,
                        'speed': 10,
                        'filter': 4,
                        'bias_on_start': False,
                    }
                ],
            )
        )
    if enabled('robotiq'):
        actions.extend(gripper(context))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('hardware', choices=['real']),
            DeclareLaunchArgument('assembly'),
            DeclareLaunchArgument('description_file'),
            DeclareLaunchArgument('description_mappings'),
            OpaqueFunction(function=setup),
        ]
    )
