"""Inspect launch actions offline, with no simulator or ROS node."""
from pathlib import Path

from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import get_launch_description_from_any_launch_file
from launch.utilities import perform_substitutions
import pytest


@pytest.mark.parametrize(
    'kwargs, flags',
    [
        ({'headless': 'false', 'paused': 'true'}, []),
        ({'headless': 'false'}, ['-r']),
        ({'paused': 'true'}, ['-v', '2', '-s', '--headless-rendering']),
        ({'controller_debug': 'true'}, ['-r', '-v', '4', '-s', '--headless-rendering']),
        ({'verbosity_flags': '-v 4', 'server_flags': '-s'}, ['-r', '-v', '4', '-s']),
    ],
)
def test_world_launch_arguments(kwargs, flags):
    source = Path(__file__).resolve().parents[1] / 'launch/world.launch.xml'
    description = get_launch_description_from_any_launch_file(str(source))
    context = LaunchContext()
    context.launch_configurations.update(world='example.sdf', **kwargs)
    for action in description.entities:
        if isinstance(action, IncludeLaunchDescription):
            args = {perform_substitutions(context, key): perform_substitutions(context, value)
                    for key, value in action.launch_arguments}
            assert args['gz_args'].split() == ['example.sdf', *flags]
            return
        action.visit(context)
    pytest.fail('Missing Gazebo include')


@pytest.mark.parametrize('joint', [True, False])
def test_wrapper_options(joint):
    from compliant_controllers_gz.launch import controller_wrapper

    action = controller_wrapper(joint=joint, control_frame='tool0', namespace='cell')
    args = dict(action.launch_arguments)
    mode = 'joint' if joint else 'cartesian'
    assert args['impl_library'] == f'lib{mode}_impedance_impl.so'
    assert args['control_frame'] == 'tool0'
    assert args['namespace'] == 'cell'
    assert ('gravity_compensation_enabled' in args) == (not joint)
