"""Gazebo simulation launch for FR3 robot using compliant controllers.

Mirrors real robot launch style while adding a debug flag and optional world->base TF.
"""

import os
import xacro
from ament_index_python.packages import get_package_share_directory

from compliant_controllers_gz.launch import controller_wrapper
from launch import LaunchDescription, LaunchContext
from launch.actions import (
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _sensor_preview(context):
    return LaunchConfiguration('fr3_sim_sensors').perform(context).lower() in ('1', 'true')


def _build_robot_description(
        context: LaunchContext, arm_id, load_gripper, franka_hand,
        extra_urdf_file):
    arm_id_str = context.perform_substitution(arm_id)
    load_gripper_str = context.perform_substitution(load_gripper)
    franka_hand_str = context.perform_substitution(franka_hand)

    franka_xacro = os.path.join(
        get_package_share_directory('franka_description'),
        'robots', arm_id_str, f'{arm_id_str}.urdf.xacro'
    )
    xacro_doc = xacro.process_file(
        franka_xacro,
        mappings={
            'arm_id': arm_id_str,
            'hand': load_gripper_str,
            'ros2_control': 'true',
            'gazebo': 'true',
            'ee_id': franka_hand_str,
            'gazebo_effort': 'true',
        }
    )

    # Small Cartesian commands otherwise stall against upstream dry friction.
    # Keep this simulator setting separate from controller friction compensation.
    joint_friction = context.perform_substitution(LaunchConfiguration('joint_friction'))
    for joint in xacro_doc.getElementsByTagName('joint'):
        if joint.getAttribute('name') in {f'{arm_id_str}_joint{i}' for i in range(1, 8)}:
            for dynamics in joint.getElementsByTagName('dynamics'):
                dynamics.setAttribute('friction', joint_friction)

    default_yaml = os.path.join(
        get_package_share_directory('franka_gazebo_bringup'),
        'config', 'franka_gazebo_controllers.yaml'
    )
    custom_yaml = os.path.join(
        get_package_share_directory('compliant_controllers_fr3'),
        'config', 'fr3_gz_controllers.yaml'
    )
    urdf_xml = xacro_doc.toxml().replace(default_yaml, custom_yaml)
    fragment_path = context.perform_substitution(extra_urdf_file)
    if fragment_path:
        with open(fragment_path, encoding='utf-8') as fragment_file:
            fragment_xml = fragment_file.read().strip()
        urdf_xml = urdf_xml.replace('</robot>', f'{fragment_xml}\n</robot>')
    actions = [Node(
        package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
        output='both', parameters=[{'robot_description': urdf_xml}]
    )]
    if _sensor_preview(context):
        if arm_id_str != 'fr3' or LaunchConfiguration('assembly').perform(context) == 'bare':
            raise ValueError('FR3_SIM_SENSORS requires an FR3 tool assembly')
        # Tools may start later in this same launch. Wait in a separate process.
        actions.extend([
            Node(package='compliant_controllers_gz', executable='fr3_preview.py',
                 parameters=[{'arm_xml': ParameterValue(urdf_xml, value_type=str)}],
                 output='screen', on_exit=Shutdown(reason='FR3 sensor preview exited')),
            Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[
                '/fr3/d405/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/fr3/d405/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            ], output='screen'),
        ])
    return actions


def _build_runtime_nodes(
        context: LaunchContext, world,
        startup_timeout):
    namespace = context.perform_substitution(LaunchConfiguration('namespace'))
    arm_id = context.perform_substitution(LaunchConfiguration('arm_id'))
    controller_manager = f'/{namespace}/controller_manager' if namespace else '/controller_manager'
    controller_name = context.perform_substitution(LaunchConfiguration('controller_name'))
    world_name = os.path.splitext(os.path.basename(context.perform_substitution(world)))[0]
    impl_library = context.perform_substitution(LaunchConfiguration('impl_library'))

    spawn = Node(
        package='ros_gz_sim', executable='create', name='spawn_fr3',
        arguments=['-topic', '/fr3/gazebo_description' if _sensor_preview(context)
                   else '/robot_description'], output='screen'
    )

    jsb_spawner = Node(
        package='controller_manager', executable='spawner', name='spawner_jsb',
        namespace=LaunchConfiguration('namespace'), output='screen',
        arguments=['joint_state_broadcaster', '--controller-manager', controller_manager],
    )

    joint = controller_name == 'joint_impedance_controller'
    options = {}
    if impl_library:
        options['impl_library'] = impl_library
    if joint:
        for key in ('friction_compensation_enabled', 'friction_model', 'friction_scale', 'friction_use_gating'):
            options[key] = LaunchConfiguration(key)
    else:
        options['compliance_frame'] = LaunchConfiguration('compliance_frame')
        options['base_frame'] = LaunchConfiguration('base_frame')
    include_controller = controller_wrapper(
        joint=joint, namespace=namespace, arm_id=arm_id, controller_name=controller_name,
        controller_manager=controller_manager, control_frame=LaunchConfiguration('control_frame'),
        **options,
    )

    # Start state broadcaster and primary controller in parallel right after spawn
    # to minimize the no-controller startup window (reduces initial sag).
    spawn_to_controllers = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[jsb_spawner, include_controller])
    )

    resume_world = Node(
        package='compliant_controllers_gz',
        executable='resume_gazebo_when_controller_ready.py',
        name='resume_gazebo_when_controller_ready',
        output='screen',
        arguments=[
            '--controller-manager', controller_manager,
            '--controller', controller_name,
            '--world', world_name,
            '--timeout', startup_timeout,
        ],
    )

    return [spawn_to_controllers, spawn, resume_world]


def generate_launch_description():

    arm_id = LaunchConfiguration('arm_id')
    load_gripper = LaunchConfiguration('load_gripper')
    extra_urdf_file = LaunchConfiguration('extra_urdf_file')
    franka_hand = LaunchConfiguration('franka_hand')
    startup_timeout = LaunchConfiguration('startup_timeout')
    world = LaunchConfiguration('world')
    robot_description = OpaqueFunction(
        function=_build_robot_description,
        args=[arm_id, load_gripper, franka_hand, extra_urdf_file])
    runtime_nodes = OpaqueFunction(
        function=_build_runtime_nodes,
        args=[world, startup_timeout],
    )

    return LaunchDescription(
        [
            robot_description,
            runtime_nodes,
        ]
    )
