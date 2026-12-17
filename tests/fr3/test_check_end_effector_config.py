"""Check the installed Desk profile command using only local files."""
import json
from math import pi
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import pytest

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
        'rotation': dict(roll=0, pitch=0, yaw=-3 * pi / 2),
    },
    'inertial': {
        'mass': 2,
        'centerOfMass': dict(x=0, y=0, z=0),
        'inertia': dict(x11=3, x12=0, x13=0, x22=5, x23=0, x33=8),
    },
}


def check(tmp_path, xml, code):
    package = 'compliant_controllers_fr3'
    executable = Path(get_package_prefix(package)) / 'lib' / package / 'check_end_effector_config.py'
    model = tmp_path / 'model.urdf'
    profile = tmp_path / 'profile.json'
    model.write_text(xml)
    profile.write_text(json.dumps(PROFILE))
    result = subprocess.run(
        [executable, '--profile', profile, '--urdf', model, '--flange', 'flange', '--tcp', 'tcp', '--json'],
        capture_output=True, text=True, timeout=10,
    )
    assert result.returncode == code, result.stderr or result.stdout
    return json.loads(result.stdout)['checks']


def test_matching_profile(tmp_path):
    assert all(item['status'] == 'match' for item in check(tmp_path, XML, 0).values())


def test_missing_inertia(tmp_path):
    report = check(tmp_path, XML.replace(f'<link name="side">{BODY}', '<link name="side"><visual/>'), 3)
    assert report['mass_kg']['status'] == 'incomplete'
    assert report['translation_mm']['status'] == 'match'


def test_tcp_mismatch(tmp_path):
    report = check(tmp_path, XML.replace('xyz="1 0 0"', 'xyz="1.01 0 0"'), 1)
    assert report['translation_mm']['error'] == pytest.approx(10)
