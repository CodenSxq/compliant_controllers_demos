"""Use a temporary ament prefix to exercise the public tool package convention."""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
from compliant_controllers_tools.assembly import driver_parts, identity, load_assemblies, tool_xml


@pytest.mark.parametrize('tools', [
    'unknown', 'hand,hand', 'kwr75b,onrobot', 'hand,robotiq', 'hand,', 'd405_d405',
])
def test_invalid_assembly(tools):
    with pytest.raises(ValueError):
        identity('fr3', tools)


def test_tcp(robot, parent):
    tools = 'kwr75b,hand,d405'
    assert identity(robot, tools)[2] == robot + '_hand_tcp'
    for frame in ('ft_sensor', 'd405_preview_optical_frame', parent):
        assert identity(robot, tools, frame, parent)[2] == frame
    with pytest.raises(ValueError, match='not a tip'):
        identity(robot, tools, 'onrobot_fts_link', parent)


@pytest.mark.skipif(os.getenv('FR3_ASSEMBLY_PACKAGE') != 'rlcl_workcell', reason='Requires the FR3 workcell')
def test_xense_closed_tcp():
    from compliant_controllers_fr3.models import FLANGE, TIPS
    from compliant_controllers_tools.sim_tools import transforms

    tools = 'plate,kwr75b,robotiq,xense,d405'
    name, tips, tcp = identity('fr3', tools)
    assert TIPS[name] == tips
    assert tcp == 'robotiq_xense_tcp'
    assert identity('fr3', tools, tcp, FLANGE)[2] == tcp
    model = ET.fromstring(tool_xml('fr3', FLANGE, name))
    joint = model.find(f"joint/child[@link='{tcp}']/..")
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'robotiq_85_base_link'
    poses = transforms(model, FLANGE)
    assert poses[tcp][:3, 3] == pytest.approx([0, -.000375, .232626], abs=1e-6)
    for unused in ('robotiq_tcp', 'robotiq_original_tcp'):
        assert unused not in poses
        with pytest.raises(ValueError, match='not a tip'):
            identity('fr3', tools, unused, FLANGE)


@pytest.fixture
def package(tmp_path, monkeypatch):
    prefix = tmp_path / 'independent tool prefix'
    share = prefix / 'share'
    index = share / 'ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / 'fixture_tools').touch()
    root = share / 'fixture_tools'
    (root / 'config').mkdir(parents=True)
    (root / 'urdf').mkdir()
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(prefix) + os.pathsep + os.environ['AMENT_PREFIX_PATH'])
    monkeypatch.setenv('TOOL_ASSEMBLY_PACKAGE', 'fixture_tools')
    yield root
    load_assemblies.cache_clear()


def test_custom_tool(package, robot, parent):
    (package / 'config/assemblies.yaml').write_text(
        'probe_hand: {urdf: probe.xacro, tips: [probe_tcp, alternate]}\n')
    (package / 'urdf/probe.xacro').write_text("""<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="probe">
      <link name="$(arg parent)"/>
      <link name="probe_tcp"/><link name="alternate"/>
      <joint name="$(arg robot)_mount" type="fixed">
        <parent link="$(arg parent)"/><child link="probe_tcp"/><origin xyz="0 0 0.12"/>
      </joint>
      <joint name="offset" type="fixed">
        <parent link="probe_tcp"/><child link="alternate"/><origin xyz="0.01 0 0"/>
      </joint></robot>""")
    name, tips, tcp = identity(robot, 'probe_hand')
    assert (name, tips, tcp) == ('probe_hand', ['probe_tcp', 'alternate'], 'probe_tcp')
    assert identity(robot, name, 'alternate')[2] == 'alternate'
    assert not driver_parts(name)
    xml = ET.fromstring(tool_xml(robot, parent, name))
    mount = xml.find(f"joint[@name='{robot}_mount']")
    assert mount.find('parent').get('link') == parent
    assert mount.find('child').get('link') == tcp
    assert mount.find('origin').get('xyz') == '0 0 0.12'

    if robot == 'fr3':
        # The FR3 module loads its catalog once at import time.
        subprocess.run([sys.executable, '-c', '''
from compliant_controllers_fr3.models import render, TIPS
assert TIPS["probe_hand"] == ["probe_tcp", "alternate"]
model = render("probe_hand")
assert model.find("link[@name='alternate']") is not None
assert model.find("joint[@name='fr3_mount']/parent").get("link") == "fr3_link8"
'''], check=True, timeout=15)


@pytest.mark.parametrize('tips', ['[]', 'tcp', '[null]', '[""]'])
def test_bad_catalog(package, tips):
    (package / 'config/assemblies.yaml').write_text(f'probe: {{urdf: probe.xacro, tips: {tips}}}')
    with pytest.raises(ValueError, match='TCP frames'):
        identity('ur', 'probe')
