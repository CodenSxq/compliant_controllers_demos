"""Inspect Compose configurations and expanded hardware descriptions without running drivers."""

import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
import numpy as np
import xacro
from fr3_frames import FLANGE, pose
from compliant_controllers_tools.assembly import identity, tool_xml
from compliant_controllers_fr3.models import description, render, TIPS, with_arm_interface

DEPLOY = Path(__file__).resolve().parents[1] / 'compliant_controllers_fr3' / 'deploy'


@pytest.mark.parametrize('assembly,tcp', [(name, 'auto') for name in TIPS] + [
    ('kwr75b_hand_d405', 'ft_sensor'),
    ('kwr75b_hand_d405', 'd405_preview_optical_frame'),
    ('onrobot_robotiq', 'onrobot_fts_link'),
])
def test_deployment(assembly, tcp):
    # Only parse compose files. Do not invoke any hardware launch or create containers.
    env = dict(
        PATH=os.environ['PATH'], HOME=os.environ['HOME'], TCP=tcp,
        D405_DEVICE='/dev/v4l/by-id/test-camera', VIDEO_GID='987',
        USER_UID='2143',
        USER_GID='3254',
        ROBOT_IP='example.invalid',
        ONROBOT_IP='example.invalid',
        START_CONTROLLER='false',
        COMPOSE_DISABLE_ENV_FILE='1',
    )
    output = subprocess.check_output(
        ['bash', DEPLOY / 'hardware.bash', assembly.replace('_', ','), 'config', '--format', 'json'], env=env
    )
    services = json.loads(output)['services']
    aliases = {'kwr75b': 'kunwei'}
    addons = set() if assembly == 'bare' else {aliases.get(k, k) for k in assembly.split('_')}
    assert set(services) == {'model', 'robot'} | addons
    for name, service in services.items():
        assert service['user'] == '2143:3254', name
        cmd = service['command']
        assert not any(token.endswith(':=') for token in cmd)
        if name in addons:
            package = 'compliant_controllers_fr3' if name == 'hand' else 'compliant_controllers_tools'
            launch = {'hand': 'franka_hand'}.get(name, name)
            assert cmd[:4] == ['ros2', 'launch', package, launch + '.launch.xml']
            assert 'hardware:=real' in cmd
            if name != 'hand':
                assert service['image'] != services['robot']['image']
                assert not any(arg.startswith('robot_ip:=') for arg in cmd)
        else:
            assert f'component:={name}' in cmd
            assert 'tcp:=' + tcp in cmd
            assert 'assembly:=' + assembly in cmd
        if name == 'd405':
            assert service['devices'] == [
                {'source': f"{env['D405_DEVICE']}-video-index{i}", 'target': f'/dev/video{i}', 'permissions': 'rw'}
                for i in range(6)
            ]
            assert env['VIDEO_GID'] in service['group_add']
            assert service['device_cgroup_rules'] == ['c 189:* rmw']
            assert any(v['source'] == v['target'] == '/dev/bus/usb' for v in service['volumes'])
        else:
            assert not service.get('device_cgroup_rules')
            if name != 'robotiq':
                assert not service.get('devices')
    assert 'start_controller:=false' in services['robot']['command']
    if 'robotiq' in addons:
        assert services['robotiq']['environment']['TOOL_NAMESPACE'] == 'fr3/robotiq'
    if 'onrobot' in addons:
        assert services['onrobot']['environment']['TOOL_NAMESPACE'] == 'fr3'
    if 'kunwei' in addons:
        cmd = services['kunwei']['command']
        assert 'acquisition_mode:=continuous' in cmd
        assert 'polling_rate_hz:=200' in cmd
        frame = 'fr3_hand_tcp' if 'hand' in addons else ''
        if tcp != 'auto':
            frame = '' if tcp == 'ft_sensor' else tcp
        assert services['kunwei']['environment']['WRENCH_TARGET_FRAME'] == frame


@pytest.mark.parametrize('assembly', TIPS)
def test_description_parity(assembly):
    model = render(assembly)
    assert not model.findall('ros2_control')
    assert set(TIPS[assembly]) <= {link.get('name') for link in model.findall('link')}
    path, args = description(assembly)
    args.update(robot_ip='example.invalid', ros2_control='true')
    driver = xacro.process_file(str(path), mappings=args).toxml()
    mounted = ET.fromstring(with_arm_interface(ET.tostring(model), driver))
    assert [p.text for p in mounted.findall('ros2_control/hardware/plugin')] == [
        'franka_hardware/FrankaHardwareInterface'
    ]
    if assembly == 'bare':
        assert TIPS[assembly] == [FLANGE]
        return
    tools = assembly.replace('_', ',')
    tips = TIPS[assembly]
    assert identity('fr3', tools) == (assembly, tips, tips[0])
    sim = ET.fromstring(tool_xml('fr3', FLANGE, assembly))
    for tip in tips:
        expected = pose(model, tip)
        np.testing.assert_allclose(pose(mounted, tip), expected, atol=1e-8, rtol=0)
        np.testing.assert_allclose(pose(sim, tip), expected, atol=1e-8, rtol=0)
