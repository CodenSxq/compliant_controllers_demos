"""Inspect Compose configurations and expanded hardware descriptions without running drivers."""

import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import xacro
from compliant_controllers_fr3.models import description, render, TIPS, with_arm_interface

DEPLOY = Path(__file__).resolve().parents[1] / 'deploy'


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
        assert not any(token.endswith(':=') for token in cmd)
        if name in addons:
            package = 'compliant_controllers_fr3' if name == 'hand' else 'compliant_controllers_tools'
            launch = {'hand': 'franka_hand', 'camera': 'd405'}.get(name, name)
            assert cmd[:4] == ['ros2', 'launch', package, launch + '.launch.xml']
            assert 'hardware:=real' in cmd
            if name != 'hand':
                assert service['image'] != services['robot']['image']
                assert not any(arg.startswith('robot_ip:=') for arg in cmd)
        else:
            assert f'component:={name}' in cmd
            assert 'assembly:=' + assembly in cmd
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
    driver = xacro.process_file(str(path), mappings=args).toxml()
    mounted = ET.fromstring(with_arm_interface(ET.tostring(model), driver))
    assert [p.text for p in mounted.findall('ros2_control/hardware/plugin')] == [
        'franka_hardware/FrankaHardwareInterface'
    ]
    if 'robotiq' in addons:
        assert services['robotiq']['environment']['TOOL_NAMESPACE'] == 'fr3/robotiq'
    if 'onrobot' in addons:
        assert services['onrobot']['environment']['TOOL_NAMESPACE'] == 'fr3'
    if 'kunwei' in addons:
        frame = 'fr3_hand_tcp' if 'hand' in addons else ''
        assert services['kunwei']['environment']['WRENCH_TARGET_FRAME'] == frame
    print('PASS', assembly, sorted(services))


if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Python assertions required')
    for assembly in TIPS:
        verify(assembly)
