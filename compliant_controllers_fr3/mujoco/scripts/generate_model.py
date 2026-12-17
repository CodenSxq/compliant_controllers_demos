#!/usr/bin/env python3
"""Generate matching FR3 URDF/MJCF from franka_description (arm without hand)."""
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory

from compliant_controllers_mujoco.model import generate_from_args


def build_robot(profile):
    description = Path(get_package_share_directory('franka_description'))
    robot = ET.fromstring(
        xacro.process_file(
            str(description / 'robots/fr3/fr3.urdf.xacro'),
            mappings={
                'hand': 'false',
                'ros2_control': 'false',
                'gazebo': 'false',
                'with_sc': 'false',
                'safety_distance': '0.0',
            },
        ).toxml()
    )
    return robot


if __name__ == '__main__':
    generate_from_args('compliant_controllers_fr3', build_robot)
