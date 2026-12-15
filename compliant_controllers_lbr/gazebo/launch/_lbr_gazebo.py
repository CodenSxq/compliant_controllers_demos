"""Launch file for LBR robot in Gazebo with effort command interfaces enabled.

This launch file enables effort command interfaces in Gazebo mode by post-processing
the URDF to include effort command interfaces alongside position interfaces.

The LBR stack's Gazebo configuration (humble branch November 2025, https://github.com/lbr-stack/lbr_fri_ros2_stack/commit/2e932d4e062966afe216710a7cc2fe50a8099365)
excludes effort interfaces due to gz_ros2_control limitations, see:
https://github.com/ros-controls/gz_ros2_control/issues/182
https://github.com/ros-controls/gz_ros2_control/issues/343

This modified version:
1. Generates URDF with mode:=mock (includes effort interfaces)  
2. Replaces mock_components plugin with gz_ros2_control plugin via XML processing

Usage:
    ros2 launch compliant_controllers_lbr lbr_gazebo.launch.xml \
        model:=iiwa14 \
        ctrl:=cartesian_impedance_controller
"""

from compliant_controllers_gz.launch import controller_wrapper, gazebo as gazebo_action
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from lbr_bringup.description import LBRDescriptionMixin  
from lbr_bringup.gazebo import GazeboMixin
from lbr_bringup.ros2_control import LBRROS2ControlMixin
import subprocess
import xml.etree.ElementTree as ET


def include_gazebo(context, *args, **kwargs):
    """Start Gazebo with or without its GUI."""
    show_gui = LaunchConfiguration("show_gazebo_gui").perform(context).lower() in (
        "true", "1", "yes"
    )
    return [gazebo_action('empty.sdf', gui=show_gui)]


def generate_robot_description_with_effort(context, *args, **kwargs):
    """Generate robot description with effort command interfaces for Gazebo.
    
    This processes the URDF by:
    1. Generating with mode:=mock to include effort command interfaces
    2. Replacing mock_components/GenericSystem with gz_ros2_control/GazeboSimSystem
    3. Ensuring proper Gazebo plugin configuration exists
    
    Returns a list containing the robot_state_publisher node with modified URDF.
    """
    
    model = LaunchConfiguration("model").perform(context)
    robot_name = LaunchConfiguration("robot_name").perform(context)
    sys_cfg_pkg = LaunchConfiguration("sys_cfg_pkg").perform(context)
    init_jnt_pos = LaunchConfiguration("init_jnt_pos").perform(context)
    
    # Resolve paths
    xacro_file = PathJoinSubstitution([
        FindPackageShare("lbr_description"),
        "urdf", model, f"{model}.xacro"
    ]).perform(context)
    
    system_config_path = PathJoinSubstitution([
        FindPackageShare("lbr_description"),
        "ros2_control/lbr_system_config.yaml"
    ]).perform(context)
    
    initial_positions_path = PathJoinSubstitution([
        FindPackageShare(sys_cfg_pkg),
        init_jnt_pos
    ]).perform(context)
    
    # Generate URDF with mode:=mock to include effort command interfaces
    xacro_cmd = [
        "xacro", xacro_file,
        f"robot_name:={robot_name}",
        "mode:=mock",  # Critical: use mock mode to get effort interfaces
        f"system_config_path:={system_config_path}",
        f"initial_joint_positions_path:={initial_positions_path}",
    ]
    
    try:
        urdf_str = subprocess.check_output(xacro_cmd, text=True, stderr=subprocess.PIPE)
    except subprocess.CalledProcessError as e:
        print(f"[ERROR] Failed to generate URDF: {e.stderr}")
        raise
    
    # Parse XML and modify for Gazebo
    try:
        root = ET.fromstring(urdf_str)
    except ET.ParseError as e:
        print(f"[ERROR] Failed to parse URDF XML: {e}")
        raise
    
    # Match the small-command MuJoCo demo while retaining viscous damping.
    joint_friction = LaunchConfiguration("joint_friction").perform(context)
    for joint in root.findall('joint'):
        if joint.get('type') in ('revolute', 'continuous'):
            dynamics = joint.find('dynamics')
            if dynamics is not None:
                dynamics.set('friction', joint_friction)

    # Replace mock_components plugin with gz_ros2_control plugin
    modified = False
    for ros2_control in root.findall('.//ros2_control'):
        hardware = ros2_control.find('hardware')
        if hardware is not None:
            plugin = hardware.find('plugin')
            if plugin is not None and 'mock_components' in plugin.text:
                plugin.text = 'gz_ros2_control/GazeboSimSystem'
                modified = True
                print(f"[INFO] Replaced mock_components with gz_ros2_control/GazeboSimSystem")
    
    if not modified:
        print("[WARNING] No mock_components plugin found to replace")
    
    # Ensure Gazebo ros2_control plugin configuration exists and uses correct controller config
    gazebo_plugin_found = False
    ctrl_cfg_pkg = LaunchConfiguration("ctrl_cfg_pkg").perform(context)
    ctrl_cfg = LaunchConfiguration("ctrl_cfg").perform(context)
    controllers_yaml = PathJoinSubstitution([
        FindPackageShare(ctrl_cfg_pkg),
        ctrl_cfg
    ]).perform(context)
    
    for gazebo in root.findall('.//gazebo'):
        for plugin in gazebo.findall('plugin'):
            if 'gz_ros2_control' in plugin.get('filename', ''):
                gazebo_plugin_found = True
                # Update the parameters path to use compliant_controllers config
                params_elem = plugin.find('parameters')
                if params_elem is not None:
                    params_elem.text = controllers_yaml
                    print(f"[INFO] Updated gz_ros2_control plugin to use: {controllers_yaml}")
                else:
                    print("[WARNING] gz_ros2_control plugin found but no parameters element")
                break
    
    if not gazebo_plugin_found:
        print("[INFO] Adding gz_ros2_control Gazebo plugin configuration")
        gazebo_elem = root.find('.//gazebo')
        if gazebo_elem is None:
            gazebo_elem = ET.SubElement(root, 'gazebo')
        
        plugin = ET.SubElement(gazebo_elem, 'plugin')
        plugin.set('name', 'gz_ros2_control::GazeboSimROS2ControlPlugin')
        plugin.set('filename', 'gz_ros2_control-system')
        
        params = ET.SubElement(plugin, 'parameters')
        # Use controller config from compliant_controllers package
        ctrl_cfg_pkg = LaunchConfiguration("ctrl_cfg_pkg").perform(context)
        ctrl_cfg = LaunchConfiguration("ctrl_cfg").perform(context)
        controllers_yaml = PathJoinSubstitution([
            FindPackageShare(ctrl_cfg_pkg),
            ctrl_cfg
        ]).perform(context)
        params.text = controllers_yaml
        print(f"[INFO] Using controller config: {controllers_yaml}")
        
        ros_ns = ET.SubElement(plugin, 'ros')
        namespace = ET.SubElement(ros_ns, 'namespace')
        namespace.text = f"/{robot_name}"
    
    # Convert back to string
    urdf_modified = ET.tostring(root, encoding='unicode')
    
    print(f"[INFO] Generated robot description with effort interfaces enabled for {model}")
    
    # Create robot_state_publisher node with modified URDF
    from launch_ros.actions import Node
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot_name,
        output='both',
        parameters=[{
            'robot_description': urdf_modified,
            'use_sim_time': True,
        }]
    )
    
    return [robot_state_publisher]


def generate_launch_description() -> LaunchDescription:
    ld = LaunchDescription()

    # Launch arguments
    ld.add_action(LBRDescriptionMixin.arg_model())
    ld.add_action(LBRDescriptionMixin.arg_robot_name())
    ld.add_action(LBRROS2ControlMixin.arg_init_jnt_pos())

    # Generate robot description with effort interfaces using OpaqueFunction
    # This processes the URDF at launch time to enable effort command interfaces
    robot_description_with_effort = OpaqueFunction(
        function=generate_robot_description_with_effort
    )
    ld.add_action(robot_description_with_effort)

    # Gazebo
    ld.add_action(OpaqueFunction(function=include_gazebo))
    ld.add_action(GazeboMixin.node_clock_bridge())
    ld.add_action(GazeboMixin.node_create())

    # Controllers - spawn after Gazebo and ros2_control are ready
    # Create custom spawner nodes with log level support
    from launch_ros.actions import Node
    
    robot_name = LaunchConfiguration("robot_name")
    log_level = LaunchConfiguration("log_level")
    
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "controller_manager",
            "--ros-args", "--log-level", log_level
        ],
        namespace=robot_name,
    )
    ld.add_action(joint_state_broadcaster)
    
    controller = controller_wrapper(
        namespace=robot_name,
        arm_id='lbr',
        controller_name=LaunchConfiguration('ctrl'),
        controller_manager=['/', robot_name, '/controller_manager'],
        impl_library=LaunchConfiguration('impl_library'),
        joints='lbr_A1,lbr_A2,lbr_A3,lbr_A4,lbr_A5,lbr_A6,lbr_A7',
        control_frame='lbr_link_ee',
        base_frame='lbr_link_0',
        robot_description_node=['/', robot_name, '/robot_state_publisher'],
    )
    ld.add_action(controller)
    
    return ld
