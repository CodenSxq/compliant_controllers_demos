"""Inspect launch actions offline, with no simulator or ROS node."""
import pytest

from compliant_controllers_gz.launch import gazebo


@pytest.mark.parametrize(
    'kwargs, flags',
    [
        ({'gui': True, 'paused': True}, []),
        ({'gui': True}, ['-r']),
        ({'gui': False, 'paused': True}, ['-s', '--headless-rendering']),
        ({'gui': False, 'verbosity': 4, 'headless_rendering': False}, ['-r', '-v', '4', '-s']),
    ],
)
def test_world_launch_arguments(kwargs, flags):
    action = gazebo('example.sdf', **kwargs)
    assert dict(action.launch_arguments)['gz_args'].split() == ['example.sdf', *flags]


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
