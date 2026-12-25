"""Visualize a real or simulated FR3 from a ROS 2 workstation."""

from collections import Counter
import os
from pathlib import Path
import re

import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor


def get_description(model_node, domain_id):
    context = rclpy.Context()
    rclpy.init(args=[], context=context, domain_id=int(domain_id))
    node = rclpy.create_node('fr3_view_model_client', context=context)
    executor = SingleThreadedExecutor(context=context)
    try:
        service = model_node.rstrip('/') + '/get_parameters'
        client = node.create_client(GetParameters, service)
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(
                f'{service} is unavailable on ROS domain {domain_id}. '
                'Check that the remote stack is healthy and that its ROS_DOMAIN_ID matches '
                'the viewer’s ros_domain_id launch argument.')
        future = client.call_async(GetParameters.Request(names=['robot_description']))
        rclpy.spin_until_future_complete(node, future, executor=executor, timeout_sec=10)
        result = future.result() if future.done() else None
        if result is None or not result.values or not result.values[0].string_value:
            raise RuntimeError(f'No robot description received from {service}')
        return result.values[0].string_value
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def camera_actions(domain_id):
    cameras = []
    for product_file in sorted(Path('/sys/bus/usb/devices').glob('*/product')):
        try:
            product = product_file.read_text().strip()
        except (FileNotFoundError, PermissionError):
            continue
        match = re.search(r'\bRealSense\b.*\bD?(\d{3}[a-z]*)\b', product, re.IGNORECASE)
        if match is None:
            continue
        cameras.append('d' + match.group(1).lower())

    if not cameras:
        return [LogInfo(msg='No USB RealSense D-series camera detected')]

    camera_launch = Path(get_package_share_directory('realsense2_camera')) / 'launch/rs_launch.py'
    duplicate_models = [model for model, count in Counter(cameras).items() if count > 1]
    if duplicate_models:
        raise RuntimeError(f'Multiple cameras share a model prefix: {", ".join(duplicate_models)}')

    actions = []
    for model in cameras:
        arguments = {
            'device_type': model.upper(), 'camera_name': model, 'camera_namespace': '',
            'enable_color': 'true', 'enable_depth': 'false',
            'enable_gyro': 'false', 'enable_accel': 'false', 'publish_tf': 'false',
        }
        actions.extend([
            LogInfo(msg=f'RealSense {model.upper()} color topic /{model}/color/image_raw'),
            GroupAction(scoped=True, forwarding=False, actions=[
                SetEnvironmentVariable('ROS_DOMAIN_ID', domain_id),
                SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),
                IncludeLaunchDescription(PythonLaunchDescriptionSource(str(camera_launch)),
                                         launch_arguments=arguments.items()),
            ]),
        ])
    return actions


def view(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    simulation = value('target') == 'mujoco'
    domain_id = value('ros_domain_id') or ('4' if simulation else '42')
    if value('camera_only') == 'true':
        return camera_actions(domain_id)

    rviz_config = Path(value('rviz_config')).expanduser()
    if value('rviz') == 'true' and not rviz_config.is_file():
        raise FileNotFoundError(f'RViz configuration not found: {rviz_config}')
    if value('description_topic'):
        prefix = value('tf_prefix')
        return [rviz_node(rviz_config, [
            ('/fr3_view/robot_description', value('description_topic')),
            ('/tf', prefix + '/tf'),
            ('/tf_static', prefix + '/tf_static'),
        ])]

    model_node = '/robot_state_publisher' if simulation else value('description_node')
    description = get_description(model_node, domain_id)
    urdf = ParameterValue(description, value_type=str)
    tf_remaps = [('/tf', '/fr3_view/tf'), ('/tf_static', '/fr3_view/tf_static')]
    joint_sources = ['/joint_states'] if simulation else [
        '/fr3/joint_states', '/fr3/franka_gripper/joint_states']
    actions = [
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain_id),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace='fr3_view', parameters=[{'robot_description': urdf}],
            remappings=tf_remaps, output='screen',
        ),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            namespace='fr3_view', parameters=[{
                'robot_description': urdf,
                'source_list': joint_sources,
                'zeros.fr3_finger_joint1': 0.025,
                'rate': 30,
            }], output='screen',
        ),
        rviz_node(rviz_config, tf_remaps),
    ]
    if not simulation and value('start_camera') == 'true':
        actions.extend(camera_actions(domain_id))
    asset_prefix = Path(value('asset_prefix')).expanduser()
    if (asset_prefix / 'share/ament_index/resource_index/packages').is_dir():
        current = context.environment.get('AMENT_PREFIX_PATH', '')
        prefixes = [str(asset_prefix), *filter(None, current.split(os.pathsep))]
        actions.insert(0, SetEnvironmentVariable('AMENT_PREFIX_PATH', os.pathsep.join(prefixes)))
    return actions


def rviz_node(config, remappings):
    return Node(
        package='rviz2', executable='rviz2', namespace='fr3_view',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', str(config)],
        remappings=remappings, output='screen',
    )


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable(
            'ROS_LOCALHOST_ONLY', '0',
            condition=LaunchConfigurationEquals('description_topic', ''),
        ),
        OpaqueFunction(function=view),
    ])
