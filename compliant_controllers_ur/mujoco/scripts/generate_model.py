#!/usr/bin/env python3
"""Generate matching UR5E URDF/MJCF from ur_description (arm without hand)."""
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory

from compliant_controllers_mujoco.model import generate_from_args


def build_robot(profile):
    description = Path(get_package_share_directory('ur_description'))
    robot = ET.fromstring(
        xacro.process_file(
            str(description / 'urdf/ur.urdf.xacro'),
            mappings={'name': 'ur5e', 'ur_type': 'ur5e', 'use_fake_hardware': 'true'},
        ).toxml()
    )
    return robot


if __name__ == '__main__':
    generate_from_args('compliant_controllers_ur', build_robot)
