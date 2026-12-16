"""Independent, hardware-free FZI catalog with one virtual dock per assembly."""

import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from compliant_controllers_fr3.models import catalog


def generate_launch_description():
    robot, semantic, params = catalog()
    ns = '/fr3/catalog'
    return LaunchDescription(
        [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                namespace=ns,
                parameters=[
                    {
                        'robot_description': ParameterValue(
                            ET.tostring(robot, encoding='unicode'), value_type=str
                        )
                    }
                ],
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                on_exit=Shutdown(),
            ),
            Node(
                package='compliant_controllers_tools',
                executable='srdf_publisher.py',
                namespace=ns,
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
                namespace=ns,
                parameters=[params],
                on_exit=Shutdown(),
            ),
        ]
    )
