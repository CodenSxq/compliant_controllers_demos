"""Load the normal launch with a nonmoving mock to test cancel and stall."""

from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction


def generate_launch_description():
    directory = Path(get_package_share_directory('compliant_controllers_tools')) / 'launch'
    launch = runpy.run_path(str(directory / '_robotiq.py'))

    def frozen(namespace, com_port, mock, parallel):
        if not mock or not parallel:
            raise ValueError('This test only supports a parallel mock')
        description, params = launch['gripper_config'](namespace, com_port, mock, parallel)
        root = ET.fromstring(description)
        hardware = root.find('./ros2_control/hardware')
        ET.SubElement(hardware, 'param', name='disable_commands').text = 'true'
        return ET.tostring(root, encoding='unicode'), params

    return LaunchDescription([OpaqueFunction(function=launch['setup'], kwargs={'config': frozen})])
