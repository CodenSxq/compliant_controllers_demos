from dataclasses import replace
import json

import pytest

from compliant_controllers_mujoco.profile import Profile


@pytest.fixture
def profile(tmp_path, monkeypatch):
    monkeypatch.setenv('FR3_ASSEMBLY_PACKAGE', 'rlcl_workcell')
    monkeypatch.setattr('compliant_controllers_mujoco.profile.get_package_share_directory',
                        lambda package: str(tmp_path))
    (tmp_path / 'desk/task').mkdir(parents=True)
    home = {f'fr3_joint{i}': 0.0 for i in range(7, 0, -1)}
    return Profile(tmp_path, 'fr3', 'hardware', 'controllers.yaml', home)


def write_task(path, angles):
    pose = {'pose_with_joint_angles': {'joint_angles': angles}}
    path.write_text(json.dumps({'parameter': {'parameterized_poses': [pose]}}))


@pytest.mark.parametrize('payload', ['desk', 'bare'])
@pytest.mark.parametrize('assembly, task, j7', [
    ('plate,kwr75b,hand,d405', 'q_home.task', 0.785),
    ('plate_kwr75b_robotiq_xense_d405', 'q_home_robotiq.task', 1.570),
])
def test_home_by_assembly(profile, monkeypatch, payload, assembly, task, j7):
    monkeypatch.setenv('FR3_SIM_PAYLOAD', payload)
    angles = [0.1, -0.7, 0.2, -2.3, 0.3, 1.6, j7]
    write_task(profile.share / 'desk/task' / task, angles)
    selected = profile.with_assembly_home(assembly)
    assert list(selected.home) == list(profile.home)
    assert list(selected.home.values()) == angles[::-1]
    assert profile.home['fr3_joint7'] == 0


def test_default_home(profile, monkeypatch):
    hand = 'plate_kwr75b_hand_d405'
    assert profile.with_assembly_home('bare') is profile
    assert profile.with_assembly_home('kwr75b_fixture') is profile
    other = replace(profile, model='ur')
    assert other.with_assembly_home(hand) is other
    monkeypatch.delenv('FR3_ASSEMBLY_PACKAGE')
    assert profile.with_assembly_home(hand) is profile


@pytest.mark.parametrize('angles', [None, [0] * 6, [False] * 7, [float('nan')] * 7])
def test_missing_or_invalid_task(profile, angles):
    if angles is not None:
        write_task(profile.share / 'desk/task/q_home.task', angles)
    with pytest.raises(ValueError, match='q_home.task'):
        profile.with_assembly_home('plate,kwr75b,hand,d405')
