#!/usr/bin/env python3
"""Generate matching IIWA14 URDF/MJCF from lbr_description (arm without hand)."""
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory

from compliant_controllers_mujoco.model import generate_from_args


def build_robot(profile):
    description = Path(get_package_share_directory('lbr_description'))
    robot = ET.fromstring(
        xacro.process_file(
            str(description / 'urdf/iiwa14/iiwa14.xacro'),
            mappings={'robot_name': 'lbr', 'mode': 'mock'},
        ).toxml()
    )
    return robot


if __name__ == '__main__':
    generate_from_args('compliant_controllers_lbr', build_robot)
