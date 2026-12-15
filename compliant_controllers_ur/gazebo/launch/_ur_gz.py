#!/usr/bin/env python3
# Copyright (c) 2021 Stogl Robotics Consulting UG (haftungsbeschränkt)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Denis Stogl
# Modified to use upstream ur_description with runtime XML replacements

import json
import tempfile

import yaml
import xml.etree.ElementTree as ET

from compliant_controllers_gz.launch import controller_wrapper, gazebo as gazebo_action
from launch import LaunchDescription
from launch.actions import (
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def apply_urdf_modifications(urdf_content):
    """
    Apply modifications to upstream UR URDF to match compliant_controllers requirements.
    
    Changes applied:
    1. Add effort command interfaces to all joints.
    2. Change gz_ros2_control plugin name if needed.

    Initial joint positions come from the YAML passed to xacro.
    """
    try:
        root = ET.fromstring(urdf_content)
                
        # 1. Add effort command interfaces to all joints (if not already present)
        joint_names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                       'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
        
        for joint_name in joint_names:
            # Find joints with or without prefix
            for joint in root.findall(f".//joint[@name='{joint_name}']") + \
                         root.findall(f".//joint"):
                if joint.get('name') and joint_name in joint.get('name'):
                    # Check if effort command interface already exists
                    has_effort_cmd = False
                    for cmd_iface in joint.findall("command_interface[@name='effort']"):
                        has_effort_cmd = True
                        break
                    
                    # Add effort command interface if missing
                    if not has_effort_cmd:
                        # Find position command interface to insert after it
                        pos_cmd = joint.find("command_interface[@name='position']")
                        if pos_cmd is not None:
                            index = list(joint).index(pos_cmd) + 1
                            effort_cmd = ET.Element('command_interface', {'name': 'effort'})
                            joint.insert(index, effort_cmd)
        
        # 2. Update plugin name for gz_ros2_control if using old ign_ros2_control
        for plugin in root.findall(".//plugin"):
            if plugin.text == 'ign_ros2_control/IgnitionSystem':
                plugin.text = 'gz_ros2_control/GazeboSimSystem'
        
        return ET.tostring(root, encoding='unicode')
    
    except Exception as e:
        print(f"Warning: URDF modification failed: {e}. Using original content.")
        return urdf_content


def launch_setup(context, *args, **kwargs):
    # Initialize Arguments
    ur_type = LaunchConfiguration("ur_type")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    controllers_file = LaunchConfiguration("controllers_file")
    prefix = LaunchConfiguration("prefix")
    start_joint_controller = LaunchConfiguration("start_joint_controller")
    initial_joint_controller = LaunchConfiguration("initial_joint_controller")
    launch_rviz = LaunchConfiguration("launch_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    world_file = LaunchConfiguration("world_file")
    impl_library = LaunchConfiguration("impl_library")
    
    # Get controllers config from compliant_controllers
    initial_joint_controllers = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package), "config", controllers_file]
    )
    
    # Get initial positions from compliant_controllers
    initial_positions_file = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package), "config", "ur_initial_positions.yaml"]
    )
    
    # Humble's ur_description expects a flat map, while our config groups the
    # joints under initial_positions. Keep the temporary input alive until xacro
    # finishes expanding it; it is removed even when expansion fails.
    with open(initial_positions_file.perform(context), encoding="utf-8") as stream:
        positions_config = yaml.safe_load(stream)
    positions = positions_config.get("initial_positions", positions_config)
    with tempfile.NamedTemporaryFile(mode="w+", suffix=".yaml") as positions_file:
        yaml.safe_dump(positions, positions_file)
        positions_file.flush()
        # Use upstream ur_description package for URDF
        robot_description_content = Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                PathJoinSubstitution(
                    [FindPackageShare("ur_description"), "urdf", "ur.urdf.xacro"]
                ),
                " ",
                "safety_limits:=",
                safety_limits,
                " ",
                "safety_pos_margin:=",
                safety_pos_margin,
                " ",
                "safety_k_position:=",
                safety_k_position,
                " ",
                "name:=",
                "ur",
                " ",
                "ur_type:=",
                ur_type,
                " ",
                "prefix:=",
                prefix,
                " ",
                "sim_gazebo:=false",
                " ",
                "sim_ignition:=true",
                " ",
                "simulation_controllers:=",
                initial_joint_controllers,
                " ",
                "initial_positions_file:=",
                positions_file.name,
            ]
        )
    
        # Generate the URDF and apply modifications
        urdf_str = robot_description_content.perform(context)
    modified_urdf_str = apply_urdf_modifications(urdf_str)
    print(f"DEBUG: URDF modifications applied. Original length: {len(urdf_str)}, Modified length: {len(modified_urdf_str)}")
    
    robot_description = {"robot_description": modified_urdf_str}
    
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("ur_description"), "rviz", "view_robot.rviz"]
    )
    
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"use_sim_time": True}, robot_description],
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(launch_rviz),
    )
    
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )
    
    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        ),
        condition=IfCondition(launch_rviz),
    )
    
    prefix_str = prefix.perform(context).strip('"')
    ur_joints = ','.join([
        f"{prefix_str}shoulder_pan_joint",
        f"{prefix_str}shoulder_lift_joint",
        f"{prefix_str}elbow_joint",
        f"{prefix_str}wrist_1_joint",
        f"{prefix_str}wrist_2_joint",
        f"{prefix_str}wrist_3_joint",
    ])

    include_controller = controller_wrapper(
        namespace='',
        arm_id=ur_type,
        controller_name=initial_joint_controller,
        start_controller=start_joint_controller,
        controller_manager='/controller_manager',
        impl_library=impl_library,
        joints=ur_joints,
        control_frame=f'{prefix_str}tool0',
        base_frame=f'{prefix_str}base_link',
        robot_description_node='/robot_state_publisher',
    )
    
    # GZ nodes
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-string",
            modified_urdf_str,
            "-name",
            "ur",
            "-allow_renaming",
            "true",
        ],
    )
    
    gz_launch = gazebo_action(
        world_file.perform(context), gui=IfCondition(gazebo_gui).evaluate(context),
        verbosity=4, headless_rendering=False,
    )

    gz_sim_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
        ],
        output="screen",
    )
    
    nodes_to_start = [
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        delay_rviz_after_joint_state_broadcaster_spawner,
        include_controller,
        gz_spawn_entity,
        gz_launch,
        gz_sim_bridge,
    ]
    
    return nodes_to_start


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
