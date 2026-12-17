import json
import xml.etree.ElementTree as ET

import pytest

from compliant_controllers_mujoco.payload import Payload, fr3_payload


def test_desk_tensor_uses_the_same_flange_axes_in_both_formats(tmp_path):
    path = tmp_path / 'desk.json'
    path.write_text(json.dumps({'inertial': {
        'mass': 1.263,
        'centerOfMass': {'x': -0.01, 'y': 0, 'z': 0.03},
        'inertia': dict(x11=0.001, x12=-0.0001, x13=0.0002,
                        x22=0.0025, x23=0.00005, x33=0.0017),
    }}))
    payload = Payload.from_desk(path)
    scene = ET.fromstring('<mujoco><worldbody><body name="fr3_link8"/></worldbody></mujoco>')
    payload.add_to_mjcf(scene)

    urdf = payload.urdf_inertial()
    mjcf = scene.find('.//inertial')
    assert urdf.find('mass').get('value') == mjcf.get('mass') == '1.263'
    assert urdf.find('origin').get('xyz') == mjcf.get('pos') == '-0.01 0.0 0.03'
    tensor = tuple(float(urdf.find('inertia').get(key))
                   for key in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'))
    assert tuple(map(float, mjcf.get('fullinertia').split())) == tensor
    assert tensor == (0.001, 0.0025, 0.0017, -0.0001, 0.0002, 0.00005)

    with pytest.raises(ValueError, match='massless fr3_link8'):
        payload.add_to_mjcf(scene)


def test_payload_mode_validation():
    assert fr3_payload('bare', 'hand', 'fr3_link8') is None
    with pytest.raises(ValueError, match='must be bare or desk'):
        fr3_payload('unknown', 'bare', 'fr3_link8')
    with pytest.raises(ValueError, match='requires assembly'):
        fr3_payload('desk', 'bare', 'fr3_link8')
