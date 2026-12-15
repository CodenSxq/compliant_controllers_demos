#!/usr/bin/env python3
"""Generate matching Rizon 4s URDF/MJCF from flexiv_description (arm without hand)."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio
import xacro
from ament_index_python.packages import get_package_share_directory

from compliant_controllers_mujoco.model import generate_from_args


def build_robot(profile):
    description = Path(get_package_share_directory('flexiv_description'))
    robot = ET.fromstring(
        xacro.process_file(
            str(description / 'urdf/flexiv.urdf.xacro'),
            mappings={'robot_type': 'Rizon4s', 'load_gripper': 'false'},
        ).toxml()
    )
    # This pinned Flexiv xacro emits origin/mass/inertia directly under link.
    # URDF requires an inertial wrapper; otherwise Pinocchio sees zero mass,
    # Gazebo drops the links, and MuJoCo infers unrelated collision-mesh inertia.
    # Repair only the XML structure, preserving all official numerical values.
    for link in robot.findall('link'):
        if link.find('mass') is not None:
            assert link.find('inertial') is None, 'Ambiguous inertial definition'
            inertial = ET.SubElement(link, 'inertial')
            for tag in ('origin', 'mass', 'inertia'):
                element = link.find(tag)
                assert element is not None, f"Missing {tag} on {link.get('name')}"
                link.remove(element)
                inertial.append(element)
        for index, collision in enumerate(link.findall('collision')):
            collision.set('name', f"{link.get('name')}_collision_{index}")
    for name in profile.home:
        child = robot.find(f"joint[@name='{name}']/child").get('link')
        mass = robot.find(f"link[@name='{child}']/inertial/mass")
        assert mass is not None and float(mass.get('value')) > 0, f'{child}: invalid mass'
    return robot


def validate(profile, robot, output, model, data):
    # Cross-check the dynamics used by the controller against the physics model.
    controller_model = pinocchio.buildModelFromUrdf(str(output / 'rizon4s.urdf'))
    controller_data = controller_model.createData()
    gravity = pinocchio.computeGeneralizedGravity(
        controller_model, controller_data, np.asarray(list(profile.home.values()))
    )
    np.testing.assert_allclose(data.qfrc_bias, gravity, atol=1e-7)
    for link in robot.findall('link'):
        mass = link.find('inertial/mass')
        if mass is not None:
            np.testing.assert_allclose(
                model.body(link.get('name')).mass[0], float(mass.get('value')), atol=1e-9
            )


if __name__ == '__main__':
    generate_from_args('compliant_controllers_flexiv', build_robot, validate)
