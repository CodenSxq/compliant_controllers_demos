from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from check_end_effector_config import compare, profile_config, tool_model

BODY = """
<inertial>
  <mass value="1"/>
  <inertia ixx="1" ixy="0" ixz="0" iyy="2" iyz="0" izz="3"/>
</inertial>
"""
XML = f"""
<robot name="fixture">
  <link name="flange">{BODY}</link>
  <link name="tcp">{BODY}</link>
  <link name="side">{BODY}</link>
  <joint type="fixed" name="first">
    <parent link="flange"/><child link="tcp"/>
    <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/>
  </joint>
  <joint type="fixed" name="second">
    <parent link="flange"/><child link="side"/><origin xyz="-1 0 0"/>
  </joint>
</robot>
"""
PROFILE = {
    'tcp': {
        'translation': dict(x=1, y=0, z=0),
        'rotation': dict(roll=0, pitch=0, yaw=-3 * np.pi / 2),
    },
    'inertial': {
        'mass': 2,
        'centerOfMass': dict(x=0, y=0, z=0),
        'inertia': dict(x11=3, x12=0, x13=0, x22=5, x23=0, x33=8),
    },
}


def check(xml):
    return compare(profile_config(PROFILE), xml, 'flange', 'tcp', [1e-9] * 5)['checks']


def test_parallel_axis_rotated_branch_and_equivalent_angles():
    assert all(v['status'] == 'match' for v in check(XML).values())


def test_missing_inertia_is_incomplete():
    xml = XML.replace(f'<link name="side">{BODY}', '<link name="side"><visual/>')
    result = check(xml)
    assert result['translation_mm']['status'] == 'match'
    assert result['mass_kg']['status'] == 'incomplete'
    assert result['inertia_kg_m2']['status'] == 'incomplete'


def test_tcp_mismatch():
    result = check(XML.replace('xyz="1 0 0"', 'xyz="1.001 0 0"').replace('1.5707963267948966', '0'))
    assert result['translation_mm']['error'] == pytest.approx(1)
    assert result['rotation_deg']['error'] == pytest.approx(90)


def test_tcp_must_be_fixed_and_reachable():
    with pytest.raises(ValueError, match='rigidly'):
        tool_model(XML.replace('fixed', 'prismatic'), 'flange', 'tcp')
    with pytest.raises(ValueError, match='descendant'):
        tool_model(XML, 'flange', 'missing')


def test_state_uses_effective_pose_and_excludes_load():
    from types import SimpleNamespace as NS
    from check_end_effector_config import state_config

    pose = NS(position=NS(x=1, y=0, z=0), orientation=NS(x=0, y=0, z=np.sqrt(0.5), w=np.sqrt(0.5)))
    inertia = NS(m=2, com=NS(x=0, y=0, z=0), ixx=3, ixy=0, ixz=0, iyy=5, iyz=0, izz=8)
    sample = NS(
        f_t_ee=NS(pose=pose), inertia_ee=NS(inertia=inertia), inertia_total=NS(inertia=NS(m=4))
    )
    result = compare(state_config(sample), XML, 'flange', 'tcp', [1e-9] * 5)
    assert all(v['status'] == 'match' for v in result['checks'].values())
