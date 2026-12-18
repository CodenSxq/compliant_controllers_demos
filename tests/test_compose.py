"""Render configurations without contacting a Docker daemon."""
import json
import os
from pathlib import Path
import subprocess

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
