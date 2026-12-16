"""Expand driver actions and Xacros without running hardware processes."""

from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.launch_description_sources import get_launch_description_from_any_launch_file
from launch.actions import DeclareLaunchArgument
import pytest

ROOT = Path(__file__).resolve().parents[1]


def driver(name):
    return runpy.run_path(str(ROOT / 'launch' / ('_' + name + '.py')))


def actions(name, **args):
    context = LaunchContext()
    context.launch_configurations.update(args)
    description = get_launch_description_from_any_launch_file(
        str(ROOT / 'launch' / (name + '.launch.xml'))
    )
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return driver(name)['setup'](context)


@pytest.mark.parametrize('name', ['robotiq', 'onrobot', 'kunwei', 'd405'])
def test_hardware_must_be_explicit(name):
    with pytest.raises(RuntimeError, match='hardware'):
        actions(name)


@pytest.mark.parametrize('mock', [False, True])
def test_gripper_is_independent(mock):
    namespace = '/cell/robotiq'
    xml, config = driver('robotiq')['gripper_config'](namespace, '/dev/test-port', mock)
    root = ET.fromstring(xml)
    plugin = (
        'mock_components/GenericSystem'
        if mock
        else 'robotiq_driver/RobotiqGripperHardwareInterface'
    )
    assert [node.text for node in root.findall('ros2_control/hardware/plugin')] == [plugin]
    assert all('fr3' not in link.attrib['name'] for link in root.findall('link'))
    assert root.find("link[@name='robotiq_85_base_link']") is not None
    if not mock:
        assert root.find(".//param[@name='COM_port']").text == '/dev/test-port'
    assert all(key.startswith(namespace + '/') for key in config)
    assert (namespace + '/robotiq_activation_controller' in config) == (not mock)
    joint = config[namespace + '/robotiq_gripper_controller']['ros__parameters']['joint']
    assert root.find(f"ros2_control/joint[@name='{joint}']") is not None


def test_sensor_launch_parameters(monkeypatch):
    monkeypatch.setenv('WRENCH_TARGET_FRAME', 'tool0')
    assert len(actions('kunwei', hardware='real')) == 2
    monkeypatch.delenv('WRENCH_TARGET_FRAME')
    (driver_action,) = actions('kunwei', hardware='real')
    assert dict(driver_action.launch_arguments)['wrench_topic'] == '/ft_sensor/wrench'
    sensor, transform = actions(
        'kunwei', hardware='real', target_frame='tool0', sensor_prefix='load'
    )
    assert dict(sensor.launch_arguments)['wrench_topic'] == '/load/wrench'
    assert transform.node_executable == 'republish_tcp_wrench.py'
    camera, mount = actions('d405', hardware='real', camera_serial_no='_1234')
    assert dict(camera.launch_arguments)['serial_no'] == '_1234'
    assert mount.node_executable == 'static_transform_publisher'
    assert len(actions('d405', hardware='real', mount_frame='')) == 1
    with pytest.raises(ValueError, match='ip_address'):
        actions('onrobot', hardware='real', ip_address='')
    (sensor,) = actions('onrobot', hardware='real', ip_address='example.invalid')
    assert sensor.node_executable == 'onrobot_ft_udp_node'


@pytest.mark.parametrize('name', ['robotiq', 'onrobot'])
def test_compose_namespace(name, monkeypatch):
    monkeypatch.setenv('TOOL_NAMESPACE', 'cell/accessory')
    context = LaunchContext()
    description = get_launch_description_from_any_launch_file(
        str(ROOT / 'launch' / (name + '.launch.xml'))
    )
    action = next(
        item
        for item in description.entities
        if isinstance(item, DeclareLaunchArgument) and item.name == 'namespace'
    )
    action.execute(context)
    assert context.launch_configurations['namespace'] == 'cell/accessory'


@pytest.mark.parametrize('robot,parent', [
    ('ur', 'tool0'), ('lbr', 'lbr_link_ee'), ('flexiv', 'flange'), ('fr3', 'fr3_link8'),
])
def test_demo_tool_models(robot, parent):
    import itertools
    import xacro

    selection = driver('demo')['selection']
    for parts in itertools.product(('', 'onrobot', 'kwr75b'), ('', 'robotiq', 'hand'), ('', 'd405')):
        tools = ','.join(filter(None, parts))
        if not tools:
            continue
        assert selection(tools) == set(filter(None, parts))
        model = xacro.process_file(str(ROOT / 'urdf/end_effector.urdf.xacro'), mappings={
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


@pytest.mark.parametrize('tools', ['hand,robotiq', 'kwr75b,onrobot', 'hand,hand', 'bad', ''])
def test_invalid_tool_selection(tools):
    with pytest.raises(ValueError):
        driver('demo')['selection'](tools)


def test_d405_mounts(tmp_path):
    from ament_index_python.packages import get_package_share_directory
    import xacro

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
    meshes = platform.findall('.//mesh')
    assert len(meshes) == 2
    for mesh in meshes:
        uri = mesh.get('filename')
        assert uri.startswith('package://compliant_controllers_tools/meshes/mounts/')
        assert (share / uri.split('/', 3)[3]).is_file()

    hand = ET.fromstring(xacro.process_file(str(share / 'urdf/d405.urdf.xacro')).toxml())
    assert hand.find("link[@name='d405_holder']") is not None
    assert hand.find("link[@name='d405_holder']/visual") is None
    for robot in (platform, hand):
        assert robot.find("link[@name='d405_preview_optical_frame']") is not None
        assert robot.find("joint[@name='d405_camera_envelope_joint']/parent").get('link') == 'd405_holder'
