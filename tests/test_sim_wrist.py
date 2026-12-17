"""Physical conventions for the FR3 free-space wrist demo."""
import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from compliant_controllers_tools.assembly import tool_xml
from compliant_controllers_tools.sim_tools import origin, reaction, transforms, wrist_load


def test_kwr75b_measurement_axes():
    xml = ET.fromstring(tool_xml('fr3', 'fr3_link8', 'kwr75b_hand_d405'))
    poses = transforms(xml)
    sensor = poses['ft_sensor']
    body = poses['ft_sensor_body']
    # Kunwei KWR75 drawing, viewed from the tool face. The connector
    # points 30 degrees from +X toward +Y. The raised face is +Z.
    relative = np.linalg.inv(sensor) @ body
    connector = xml.find("link[@name='ft_sensor_body']/visual[@name='connector_envelope']")
    p = (relative @ origin(connector))[:3, 3]
    assert math.degrees(math.atan2(p[1], p[0])) == pytest.approx(30)
    np.testing.assert_allclose(relative[:3, 3], [0, 0, -.0315], atol=1e-9)
    np.testing.assert_allclose(sensor[:3, 2], [0, 0, 1], atol=1e-9)
    tip = np.linalg.inv(sensor) @ poses['fr3_hand_tcp']
    np.testing.assert_allclose(tip[:3, 3], [0, 0, .0959], atol=1e-9)


def test_wrist_only_includes_downstream_mass():
    xml = """<robot name="wrist">
        <link name="plate"><inertial><mass value="5"/></inertial></link>
        <link name="ft_sensor"/>
        <joint name="mount" type="fixed"><parent link="plate"/><child link="ft_sensor"/></joint>
        <link name="load"><inertial><mass value="2"/>
          <inertia ixx=".02" ixy="0" ixz="0" iyy=".03" iyz="0" izz=".04"/>
        </inertial></link>
        <joint name="grip" type="fixed"><parent link="ft_sensor"/><child link="load"/>
          <origin xyz=".1 0 0"/></joint>
    </robot>"""
    load = wrist_load(xml)
    assert load[0] == 2
    zero = np.zeros(3)
    f, t = reaction(load, np.eye(3), zero, zero, zero)
    np.testing.assert_allclose(f, [0, 0, -19.62])
    np.testing.assert_allclose(t, [0, 1.962, 0])
    f, t = reaction(load, Rotation.from_euler('x', np.pi).as_matrix(),
                    [0, 0, 1], zero, [0, 1, 0])
    np.testing.assert_allclose(f, [0, 0, 21.62], atol=1e-10)
    np.testing.assert_allclose(t, [0, -2.192, 0], atol=1e-10)
