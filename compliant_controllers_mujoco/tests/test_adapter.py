"""Check the generated ros2_control block without loading its plugin."""
import xml.etree.ElementTree as ET

from compliant_controllers_mujoco.launch import robot_description
from compliant_controllers_mujoco.profile import Profile


def test_hardware_description(tmp_path):
    profile = Profile(tmp_path, 'arm', 'ArmSystem', 'arm.yaml', {'b': 1.0, 'a': -0.25})
    (tmp_path / 'arm.urdf').write_text(
        '<robot name="arm"><link name="base"/><link name="tcp"/></robot>'
    )
    xml = ET.fromstring(robot_description(profile, tmp_path, 'true'))
    assert [link.get('name') for link in xml.findall('link')] == ['base', 'tcp']
    (control,) = xml.findall('ros2_control')
    assert control.get('name') == 'ArmSystem'
    assert control.findtext('hardware/plugin') == 'mujoco_ros2_control/MujocoSystemInterface'
    assert control.findtext("hardware/param[@name='headless']") == 'true'
    assert control.findtext("hardware/param[@name='mujoco_model']") == str(tmp_path / 'scene.xml')
    joints = control.findall('joint')
    assert [joint.get('name') for joint in joints] == list(profile.home)
    for joint in joints:
        assert [c.get('name') for c in joint.findall('command_interface')] == ['effort']
        initial = joint.findtext("state_interface[@name='position']/param[@name='initial_value']")
        assert float(initial) == profile.home[joint.get('name')]
