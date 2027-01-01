"""Inspect installed launch actions without executing drivers or control processes."""
import runpy

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import FrontendLaunchDescriptionSource
import pytest

LAUNCH = get_package_share_path('compliant_controllers_fr3') / 'launch'


def plan(*, robotiq_args=None, kunwei_args=None, **settings):
    context = LaunchContext()
    context.launch_configurations.update(dict(
        hardware='real', assembly='kwr75b,hand,d405', robot_ip='example.invalid', zero='true',
    ))
    context.launch_configurations.update(settings)
    source = FrontendLaunchDescriptionSource(str(LAUNCH / 'local.launch.xml'))
    for arg in source.get_launch_description(context).entities:
        if isinstance(arg, DeclareLaunchArgument):
            arg.execute(context)

    local = runpy.run_path(str(LAUNCH / '_local.py'))['setup']
    models = []
    local.__globals__['model_nodes'] = lambda *args: models.append(args) or []
    local.__globals__['start_with_model'] = lambda *args: []
    drivers = []

    def inspect_driver(name, **kw):
        if name == 'robotiq' and robotiq_args is not None:
            robotiq_args.update(kw)
        if name == 'kunwei' and kunwei_args is not None:
            kunwei_args.update(kw)
        return name

    for action in local(context):
        if isinstance(action, IncludeLaunchDescription):
            context.launch_configurations.update(action.launch_arguments)
            accessories = runpy.run_path(str(LAUNCH / '_accessories.py'))['setup']
            accessories.__globals__['include'] = inspect_driver
            for child in accessories(context):
                drivers.append('zero' if isinstance(child, ExecuteProcess) else child)
    return models, drivers


def test_default_and_remote_camera():
    models, drivers = plan()
    assert drivers == ['kunwei', 'zero', 'franka_hand', 'd405']
    assert plan(exclude_drivers='d405') == (models, ['kunwei', 'zero', 'franka_hand'])
    assert plan(exclude_drivers='kwr75b, d405') == (models, ['franka_hand'])
    assert plan(exclude_drivers='robotiq', driver='d405') == (models, ['d405'])
    assert plan(exclude_drivers='kwr75b,hand,d405') == (models, [])


@pytest.mark.parametrize('settings,mode,rate', [
    ({}, 'continuous', '200'),
    ({'sensor_polling_rate_hz': '500'}, 'continuous', '500'),
    ({'sensor_acquisition_mode': 'polling', 'sensor_polling_rate_hz': '1000'}, 'polling', '1000'),
])
def test_kunwei(settings, mode, rate):
    args = {}
    plan(kunwei_args=args, **settings)
    assert args == dict(host='192.168.1.88', port='5152', target_frame='fr3_hand_tcp',
                        acquisition_mode=mode, polling_rate_hz=rate)


def test_workcell(monkeypatch):
    from compliant_controllers_fr3.models import TIPS
    name = 'plate_kwr75b_robotiq_xense_d405'
    monkeypatch.setitem(TIPS, name, ['robotiq_xense_tcp'])
    args = {}
    _, drivers = plan(assembly=name, component='accessories', exclude_drivers='d405',
                      com_port='unused', robotiq_args=args)
    assert args == {'namespace': 'fr3/robotiq', 'com_port': 'unused'}
    assert drivers == ['kunwei', 'zero', 'robotiq']


def test_onrobot_ip_only_for_local_driver():
    with pytest.raises(ValueError, match='onrobot_ip_address'):
        plan(assembly='onrobot,robotiq')
    assert plan(assembly='onrobot,robotiq', exclude_drivers='onrobot')[1] == ['robotiq']


def test_invalid_selection():
    with pytest.raises(ValueError, match='Unknown exclude_drivers'):
        plan(exclude_drivers='d450')
    with pytest.raises(ValueError, match='both selected and excluded'):
        plan(driver='d405', exclude_drivers='d405')


@pytest.mark.parametrize('hardware', ['preview', 'mock'])
def test_nonphysical_model(hardware, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    models, drivers = plan(hardware=hardware)
    assert models and not drivers
    assert plan(hardware=hardware, exclude_drivers='d405') == (models, [])
