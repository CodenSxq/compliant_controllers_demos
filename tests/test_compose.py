"""Render configurations without contacting a Docker daemon."""
import json
import os
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('workcell', [False, True])
def test_fr3_gazebo_sensors(workcell):
    arm = 'franka-gazebo'
    directory = ROOT / 'compliant_controllers_fr3' / 'gazebo'
    command = ['docker', 'compose', '--profile', 'tools', '-f', 'docker-compose.yml',
               '-f', 'compose.sensors.yaml']
    if workcell:
        command += ['-f', 'compose.workcell.yaml']
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'], COMPOSE_DISABLE_ENV_FILE='1',
               USER_UID='1001', USER_GID='1001', FR3_WORKCELL_INSTALL='/example/install',
               ASSEMBLY=('plate,' if workcell else '') + 'kwr75b,hand,d405')
    services = json.loads(subprocess.check_output(
        command + ['config', '--format', 'json'], cwd=directory, env=env))['services']
    for name in [arm, 'tools']:
        service = services[name]
        assert service['environment']['FR3_SIM_SENSORS'] == 'true'
        assert service['environment']['DEMO_TOOLS'] == env['ASSEMBLY']
        mounts = {v['target']: v for v in service.get('volumes', [])}
        if name == arm:
            assert mounts['/models']['read_only']
            assert mounts['/models']['source'] == services['tools']['image']
        if workcell:
            assert mounts['/workcell']['read_only']
            assert service['environment']['FR3_ASSEMBLY_PACKAGE'] == 'rlcl_workcell'
        else:
            assert '/workcell' not in mounts


@pytest.mark.parametrize('payload', [None, 'desk'])
def test_fr3_mujoco_base(payload):
    directory = ROOT / 'compliant_controllers_fr3' / 'mujoco'
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'], COMPOSE_DISABLE_ENV_FILE='1',
               USER_UID='1001', USER_GID='1001', ASSEMBLY='plate,kwr75b,hand,d405')
    if payload:
        env['FR3_SIM_PAYLOAD'] = payload
    services = json.loads(subprocess.check_output([
        'docker', 'compose', '--profile', 'tools', 'config', '--format', 'json'
    ], cwd=directory, env=env))['services']
    assert services['fr3-mujoco']['environment']['FR3_SIM_PAYLOAD'] == (payload or 'bare')
    for name in ('fr3-mujoco', 'tools'):
        service = services[name]
        assert service['environment']['DEMO_TOOLS'] == env['ASSEMBLY']
        targets = {v['target'] for v in service.get('volumes', [])}
        assert targets.isdisjoint({'/models', '/workcell'})


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('assembly,tcp,rviz', [
    ('bare', 'auto', None),
    ('hand', 'auto', None),
    ('kwr75b,hand,d405', 'ft_sensor', 'true'),
    ('onrobot,robotiq,d405', 'onrobot_fts_link', 'false'),
])
def test_simulator_config(robot, parent, backend, assembly, tcp, rviz):
    path = ROOT / f'compliant_controllers_{robot}' / backend / 'docker-compose.yml'
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'], COMPOSE_DISABLE_ENV_FILE='1',
               USER_UID='2143', USER_GID='3254', ASSEMBLY=assembly, TCP=tcp, ROS_DOMAIN_ID='183')
    if rviz:
        env['SHOW_RVIZ'] = rviz
    services = json.loads(subprocess.check_output([
        'docker', 'compose', '-f', path, '--profile', '*', 'config', '--format', 'json'
    ], env=env))['services']
    for name, service in services.items():
        assert service['user'] == '2143:3254', name
        assert service['environment']['ROS_DOMAIN_ID'] == '183', name
    arm, = [s['environment'] for s in services.values()
            if s.get('environment', {}).get('EXTERNAL_TOOLS') == 'true']
    model = services['tools']['environment']
    for values in (arm, model):
        assert values['DEMO_TOOLS'] == assembly
        assert values['TOOL_TCP'] == tcp
        assert values['TOOL_PARENT'] == parent
    if backend == 'mujoco':
        assert arm['SHOW_RVIZ'] == (rviz or 'false')
    assert model['TOOL_ROBOT'] == robot
    grip = services['robotiq']
    assert grip['environment']['TOOL_NAMESPACE'] == robot + '/robotiq'
    assert 'hardware:=mock' in grip['command']
    for name in ('tools', 'robotiq'):
        assert not services[name].get('devices')


@pytest.mark.parametrize('gui', [False, True])
def test_fr3_mujoco_workcell(gui):
    directory = ROOT / 'compliant_controllers_fr3/mujoco'
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'])
    if gui:
        env.update(COMPOSE_FILE='docker-compose.yml:compose.workcell.yaml:config/compose.local.example.yaml',
                   FR3_MUJOCO_IMAGE='trial:arm', FR3_TOOLS_IMAGE='trial:tools',
                   FR3_ROBOTIQ_IMAGE='trial:mock', FR3_WORKCELL_INSTALL='/test/install',
                   DISPLAY=':123', XAUTHORITY='/test/xauth')
    services = json.loads(subprocess.check_output([
        'docker', 'compose', '--env-file', '.env.example', '--profile', '*', 'config', '--format', 'json'
    ], cwd=directory, env=env))['services']
    arm = services['fr3-mujoco']
    tools = services['tools']
    assert arm['image'] == ('trial:arm' if gui else 'compliant-controllers:fr3-mujoco-sim')
    assert tools['image'] == ('trial:tools' if gui else 'compliant-controllers:demo-tools')
    assert services['robotiq']['image'] == ('trial:mock' if gui else 'compliant-controllers:robotiq')
    assert 'hardware:=mock' in ' '.join(services['robotiq']['command'])
    assert bool(arm.get('gpus')) == gui
    assert arm['environment']['HEADLESS'] == ('false' if gui else 'true')
    assert arm['environment']['FR3_SIM_PAYLOAD'] == 'desk'
    for name, service in services.items():
        assert service['network_mode'] == ('none' if name == 'workcell' else 'service:workcell')
        assert service['ipc'] == ('shareable' if name == 'workcell' else 'service:workcell')
        assert service['environment']['ROS_LOCALHOST_ONLY'] == '1'
        assert not service.get('devices')
    for service, image, count in [(arm, tools['image'], 1), (tools, arm['image'], 2)]:
        mounts = [m for m in service['volumes'] if m['type'] == 'image']
        assert len(mounts) == count
        assert all(m['source'] == image and m['read_only'] for m in mounts)
        install, = [m for m in service['volumes'] if m['target'] == '/workcell']
        assert install['read_only']
        if gui:
            assert install['source'] == '/test/install'


@pytest.mark.parametrize('override', [False, True])
@pytest.mark.parametrize('profile, expected', [
    ('d405', {'d405'}), ('d435', {'d435'}), ('cameras', {'d405', 'd435'}),
])
@pytest.mark.parametrize('path', [
    '/dev/v4l/by-path/pci-0000:00:14.0-usb-0:5:1',
    '/dev/realsense/d435i-123456789012',
])
def test_realsense_services(override, profile, expected, path):
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'], COMPOSE_DISABLE_ENV_FILE='1',
               USER_UID='1001', USER_GID='1001', CAMERA_SERIAL='111', D435_SERIAL='222',
               D405_DEVICE='/dev/v4l/by-id/test', D435_DEVICE=path)
    if override:
        env['D405_SERIAL'] = '333'
    services = json.loads(subprocess.check_output([
        'docker', 'compose', '--profile', profile, 'config', '--format', 'json'
    ], cwd=ROOT / 'compliant_controllers_tools', env=env))['services']
    assert set(services) == expected
    serials = {'d405': '333' if override else '111', 'd435': '222'}
    for name, service in services.items():
        assert service['image'] == 'compliant-controllers:camera'
        assert service['command'][3:] == [name + '.launch.xml', 'hardware:=real',
                                          'camera_serial_no:=' + serials[name]]
        sources = ([f"{env['D405_DEVICE']}-video-index{i}" for i in range(6)] if name == 'd405' else
                   [f'{path}.{interface}-video-index{i}' for interface, count in [(0, 4), (3, 2)] for i in range(count)])
        assert service['devices'] == [
            {'source': source, 'target': f'/dev/video{i}', 'permissions': 'rw'}
            for i, source in enumerate(sources)
        ]


def test_wired_sensor_services():
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'], COMPOSE_DISABLE_ENV_FILE='1',
               USER_UID='1001', USER_GID='1001', DDS_IP='192.0.2.10',
               KUNWEI_ACQUISITION_MODE='polling', KUNWEI_POLLING_RATE_HZ='500')
    services = json.loads(subprocess.check_output([
        'docker', 'compose', '--profile', '*', 'config', '--format', 'json'
    ], cwd=ROOT / 'compliant_controllers_tools', env=env))['services']
    assert {'acquisition_mode:=polling', 'polling_rate_hz:=500'} <= set(services['kunwei']['command'])
    for name, service in services.items():
        if name not in ('d405', 'd435', 'xense'):
            assert 'DDS_IP' not in service['environment']
            continue
        entry = '/xense-entrypoint' if name == 'xense' else '/tool-entrypoint'
        assert service['entrypoint'] == [entry, 'python3', '/sensor_dds.py']
        assert service['environment']['DDS_IP'] == env['DDS_IP']
        mounts = {v['target'] for v in service['volumes'] if v.get('read_only')}
        assert {'/sensor_dds.py', '/sensor_transports.xml'} <= mounts


@pytest.mark.parametrize('address', ['', '192.0.2.10'])
def test_sensor_profile(monkeypatch, tmp_path, address):
    tools = ROOT / 'compliant_controllers_tools'
    monkeypatch.syspath_prepend(str(tools / 'docker'))
    import sensor_dds

    monkeypatch.setattr(sensor_dds, 'wired_address', lambda value: value)
    output = tmp_path / 'profile.xml'
    sensor_dds.configure(tools / 'config/sensor_transports.xml', output, address)
    profile = ET.parse(output)
    assert profile.findtext('.//{*}segment_size') == '67108864'
    assert profile.findtext('.//{*}useBuiltinTransports') == 'false'
    udp = profile.find(".//{*}transport_descriptor[{*}type='UDPv4']")
    assert [a.text for a in udp.findall('{*}interfaceWhiteList/{*}address')] == (
        [address] if address else [])


@pytest.mark.parametrize('capture,expected', [(None, 'false'), ('true', 'true'), ('false', 'false')])
def test_xense_service(capture, expected):
    env = dict(PATH=os.environ['PATH'], HOME=os.environ['HOME'], COMPOSE_DISABLE_ENV_FILE='1',
               USER_UID='1001', USER_GID='1001', ROS_DOMAIN_ID='72',
               XENSE_LEFT_SERIAL='LEFT', XENSE_RIGHT_SERIAL='RIGHT', XENSE_USB_GID='1111')
    if capture is not None:
        env['XENSE_CAPTURE_ONLY'] = capture
    services = json.loads(subprocess.check_output([
        'docker', 'compose', '--profile', 'xense', 'config', '--format', 'json'
    ], cwd=ROOT / 'compliant_controllers_tools', env=env))['services']
    assert set(services) == {'xense'}
    service = services['xense']
    assert service['network_mode'] == service['ipc'] == 'host'
    assert service['environment']['ROS_DOMAIN_ID'] == '72'
    assert service['environment']['XENSESDK_INFER_DEVICE'] == 'gpu'
    assert service['command'][:4] == ['ros2', 'launch', 'xense_tac_driver', 'publish.launch.py']
    assert service['command'][4:] == [
        'left_serial:=LEFT', 'right_serial:=RIGHT', 'calibrate:=true', f'capture_only:={expected}'
    ]
    assert service['environment']['TMPDIR'] == '/run/xense-calibration'
    assert service['tmpfs'] == ['/run/xense-calibration:mode=1777,size=16m']
    assert service['environment']['XENSE_GROUPS'] == '44,1111'
    assert service['environment']['FASTRTPS_DEFAULT_PROFILES_FILE'] == '/tmp/sensor_transports.xml'
    assert service['cap_drop'] == ['ALL']
    assert set(service['cap_add']) == {'SETGID', 'SETUID'}
    assert service['devices'] == [
        {'source': f'/dev/v4l/by-id/usb-Xense_Robotics_Co_._Ltd._{side}_{side}-video-index0',
         'target': f'/dev/xense-{side.lower()}', 'permissions': 'rw'}
        for side in ('LEFT', 'RIGHT')
    ]
