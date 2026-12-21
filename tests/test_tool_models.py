"""Expand the installed end-effector models for each supported robot."""
import itertools
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
from compliant_controllers_tools.assembly import identity


STACKS = [','.join(filter(None, parts)) for parts in itertools.product(
    ('', 'onrobot', 'kwr75b'), ('', 'robotiq', 'hand'), ('', 'd405')) if any(parts)]


@pytest.mark.parametrize('tools', STACKS)
def test_demo_tool_models(robot, parent, tools):
    share = Path(get_package_share_directory('compliant_controllers_tools'))
    parts = tools.split(',')
    model = xacro.process_file(str(share / 'urdf/end_effector.urdf.xacro'), mappings={
        'robot': robot, 'parent': parent, 'tools': tools,
    })
    root = ET.fromstring(model.toxml())
    assert root.find('ros2_control') is None
    links = [link.get('name') for link in root.findall('link')]
    assert len(links) == len(set(links))
    parents = {j.find('child').get('link'): j.find('parent').get('link')
               for j in root.findall('joint')}
    assert set(parents) == set(links) - {parent}
    for child in parents:
        seen = set()
        while child != parent:
            assert child not in seen
            seen.add(child)
            child = parents[child]
    for part, link in [('onrobot', 'onrobot_tool_mount_link'), ('kwr75b', 'ft_sensor'),
                       ('robotiq', 'robotiq_85_base_link'), ('hand', robot + '_hand_tcp'),
                       ('d405', 'd405_preview_optical_frame')]:
        assert (link in links) == (part in parts)
    assert len(parents) == len(root.findall('joint'))
    name, tips, tcp = identity(robot, tools)
    assert name == tools.replace(',', '_')
    assert tcp == tips[0]
    assert set(tips) <= set(links)


def test_d405_mounts(tmp_path):
    share = Path(get_package_share_directory('compliant_controllers_tools'))
    model = tmp_path / 'mount.urdf.xacro'
    model.write_text('''<robot name="fixture" xmlns:xacro="http://www.ros.org/wiki/xacro">
      <link name="fixture_flange"/>
      <xacro:include filename="$(find compliant_controllers_tools)/urdf/platform_flange.xacro"/>
      <xacro:include filename="$(find compliant_controllers_tools)/urdf/d405_tool.xacro"/>
      <xacro:platform_flange parent="fixture_flange" name="plate"/>
      <xacro:d405_tool parent="plate" on_platform="true"/>
    </robot>''')
    platform = ET.fromstring(xacro.process_file(str(model)).toxml())
    assert platform.find("joint[@name='d405_holder_joint']/parent").get('link') == 'plate'
    camera = 'package://realsense2_description/meshes/d405.stl'
    assert (Path(get_package_share_directory('realsense2_description')) / 'meshes/d405.stl').is_file()
    assert [m.get('filename') for m in platform.findall('.//mesh')] == [camera]
    mappings = {'platform_mesh': 'package://example/plate.stl',
                'holder_mesh': 'package://example/holder.stl'}
    custom = ET.fromstring(xacro.process_file(str(model), mappings=mappings).toxml())
    assert [m.get('filename') for m in custom.findall('.//mesh')] == [*mappings.values(), camera]

    hand = ET.fromstring(xacro.process_file(str(share / 'urdf/d405.urdf.xacro')).toxml())
    assert hand.find("link[@name='d405_holder']") is not None
    assert hand.find("link[@name='d405_holder']/visual") is None
    for robot in (platform, hand):
        visual = robot.find("link[@name='d405_camera_envelope']/visual")
        assert visual.find('geometry/mesh').attrib == {'filename': camera, 'scale': '0.001 0.001 0.001'}
        assert visual.find('origin').get('xyz') == '0.0115 0 0'
        assert robot.find("link[@name='d405_preview_optical_frame']") is not None
        assert robot.find("joint[@name='d405_camera_envelope_joint']/parent").get('link') == 'd405_holder'
