"""Inspect Compose configurations and expanded hardware descriptions without running drivers."""

import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import xacro
from fr3_demos.models import description, render, TIPS

DEPLOY = Path(__file__).resolve().parents[1] / 'deploy'


def plugins(path, **mappings):
    doc = xacro.process_file(str(path), mappings=mappings).toxml()
    return [tag.text for tag in ET.fromstring(doc).findall('ros2_control/hardware/plugin')]


def verify(assembly):
    # Only parse compose files. Do not invoke any hardware launch or create containers.
    env = dict(
        os.environ,
        ROBOT_IP='example.invalid',
        ONROBOT_IP='example.invalid',
        START_CONTROLLER='false',
        COMPOSE_DISABLE_ENV_FILE='1',
    )
    output = subprocess.check_output(
        ['bash', DEPLOY / 'hardware.bash', assembly, 'config', '--format', 'json'], env=env
    )
    services = json.loads(output)['services']
    aliases = {'kwr75b': 'kunwei', 'd405': 'camera'}
    addons = set() if assembly == 'bare' else {aliases.get(k, k) for k in assembly.split('_')}
    assert set(services) == {'model', 'robot'} | addons
    for name, service in services.items():
        cmd = service['command']
        assert 'assembly:=' + assembly in cmd
        assert not any(token.endswith(':=') for token in cmd)
        if name in addons:
            assert 'component:=accessories' in cmd
        else:
            assert f'component:={name}' in cmd
        if name != 'robotiq':
            assert not service.get('devices')
        if name != 'camera':
            assert not service.get('device_cgroup_rules')
    assert 'start_controller:=false' in services['robot']['command']
    model = render(assembly)
    assert not model.findall('ros2_control')
    assert set(TIPS[assembly]) <= {link.get('name') for link in model.findall('link')}
    path, args = description(assembly)
    args.update(robot_ip='example.invalid', ros2_control='true')
    assert plugins(path, **args) == ['franka_hardware/FrankaHardwareInterface']
    if 'robotiq' in addons:
        args.update(ros2_control='false', include_ros2_control='true')
        assert plugins(path, **args) == ['robotiq_driver/RobotiqGripperHardwareInterface']
    print('PASS', assembly, sorted(services))


if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Python assertions required')
    for assembly in TIPS:
        verify(assembly)
