"""Exercise both Robotiq Action types strictly against GenericSystem."""

import os
from pathlib import Path
import runpy
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import GripperCommand, ParallelGripperCommand
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers
from launch import LaunchContext
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

JOINT = 'robotiq_85_left_knuckle_joint'
CONTROLLER = 'robotiq_gripper_controller'
LIMITS = ['set_gripper_max_velocity', 'set_gripper_max_effort']


def wait(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=4)
    assert future.done(), 'ROS service or action timed out'
    return future.result()


def until(node, condition, timeout=4):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, node.get_topic_names_and_types()
        rclpy.spin_once(node, timeout_sec=0.1)


def check_active(node, namespace, parallel):
    client = node.create_client(ListControllers, namespace + '/controller_manager/list_controllers')
    assert client.wait_for_service(timeout_sec=10)
    deadline = time.monotonic() + 10
    while True:
        controllers = wait(node, client.call_async(ListControllers.Request())).controller
        if {c.name: c.state for c in controllers} == {
            'joint_state_broadcaster': 'active', CONTROLLER: 'active'
        }:
            break
        assert time.monotonic() < deadline, controllers
        time.sleep(0.1)

    gripper = next(c for c in controllers if c.name == CONTROLLER)
    plugin = 'position_controllers'
    if parallel:
        share = Path(get_package_share_directory('robotiq_description'))
        plugin = (
            'robotiq_controllers' if (share / 'config/robotiq_controllers.humble.yaml').is_file()
            else 'parallel_gripper_action_controller'
        )
    assert gripper.type == plugin + '/GripperActionController'
    interfaces = ['position'] + (LIMITS if parallel else [])
    assert sorted(gripper.claimed_interfaces) == sorted(f'{JOINT}/{i}' for i in interfaces)
    print(gripper.type, gripper.claimed_interfaces)


def exercise(node, namespace, mode):
    parallel = mode != 'legacy'
    check_active(node, namespace, parallel)
    action = ParallelGripperCommand if parallel else GripperCommand
    client = ActionClient(node, action, namespace + '/' + CONTROLLER + '/gripper_cmd')
    assert client.wait_for_server(timeout_sec=4)

    def send(position, speed=None, force=None):
        goal = action.Goal()
        if parallel:
            goal.command.name = [JOINT]
            goal.command.position = [position]
            goal.command.velocity = [] if speed is None else [speed]
            goal.command.effort = [] if force is None else [force]
        else:
            goal.command.position = position
        handle = wait(node, client.send_goal_async(goal))
        assert handle.accepted
        return handle

    if mode == 'frozen':
        handle = send(0.4)
        assert wait(node, handle.cancel_goal_async()).goals_canceling
        canceled = wait(node, handle.get_result_async())
        assert canceled.status == GoalStatus.STATUS_CANCELED
        assert not canceled.result.reached_goal
        response = wait(node, send(0.4).get_result_async())
        assert response.status == GoalStatus.STATUS_ABORTED
        assert response.result.stalled and not response.result.reached_goal
        assert list(response.result.state.position) == [0.0]
        print('canceled then stalled', response.result.state.position)
        return

    joints = set()
    node.create_subscription(
        JointState, namespace + '/joint_states',
        lambda msg: joints.update(msg.name), qos_profile_sensor_data,
    )
    until(node, lambda: JOINT in joints)

    values = {}

    def observe(msg):
        interfaces = msg.interface_values[msg.joint_names.index(JOINT)]
        values.update(zip(interfaces.interface_names, interfaces.values))

    if parallel:
        node.create_subscription(
            DynamicJointState, namespace + '/dynamic_joint_states', observe,
            qos_profile_sensor_data,
        )
    cases = [(0.4, None, None), (0.0, None, None)]
    if parallel:
        cases = [(0.4, 0.08, 60.0), (0.4, 0.04, 60.0), (0.4, 0.04, 30.0)] + cases
    for position, speed, force in cases:
        response = wait(node, send(position, speed, force).get_result_async())
        result = response.result
        assert response.status == GoalStatus.STATUS_SUCCEEDED
        assert result.reached_goal and not result.stalled
        if not parallel:
            assert result.position == pytest.approx(position)
            print('legacy reached', result.position)
            continue
        assert list(result.state.position) == pytest.approx([position])
        # Check actual mock hardware echoes, independently of the Action result.
        expected = [
            position, speed if speed is not None else 0.15, force if force is not None else 117.5,
        ]
        values.clear()
        until(node, lambda: [values.get(k) for k in ['position', *LIMITS]] == pytest.approx(expected))
        print('reached, observed', [values[k] for k in ['position', *LIMITS]],
              'result effort', list(result.state.effort))

    if parallel:
        # Characterize raw Action validation separately from driver clamping.
        # These probes must stay in the disconnected GenericSystem test.
        for speed, force in [(-0.1, 236.0), (float('inf'), float('nan'))]:
            goal = action.Goal()
            goal.command.name = [JOINT]
            goal.command.position = [0.0]
            goal.command.velocity = [speed]
            goal.command.effort = [force]
            handle = wait(node, client.send_goal_async(goal))
            print('invalid limits', speed, force, 'accepted', handle.accepted)
            if handle.accepted:
                wait(node, handle.get_result_async())


def test_parallel_requires_mock():
    # Evaluate only the launch guard. No launch service or child process runs.
    directory = Path(get_package_share_directory('compliant_controllers_tools')) / 'launch'
    setup = runpy.run_path(str(directory / '_robotiq.py'))['setup']
    context = LaunchContext()
    context.launch_configurations.update(namespace='robotiq', hardware='real', parallel='true')
    with pytest.raises(ValueError, match='requires hardware:=mock'):
        setup(context)


@pytest.mark.parametrize('mode', ['legacy', 'parallel', 'frozen'])
def test_mock_gripper(tmp_path, monkeypatch, mode):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '186')
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'log'))
    namespace = f'/cell_{os.getpid()}_{mode}/robotiq'
    args = ['compliant_controllers_tools', 'robotiq.launch.xml']
    if mode == 'frozen':
        args = [str(Path(__file__).with_name('frozen_gripper.launch.py')), 'com_port:=unused']
    args += ['hardware:=mock', 'namespace:=' + namespace]
    if mode != 'legacy':
        args.append('parallel:=true')
    logfile = tmp_path / 'mock.log'
    with logfile.open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', *args], stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        rclpy.init()
        node = rclpy.create_node('verify_gripper')
        try:
            exercise(node, namespace, mode)
        except Exception:
            print(logfile.read_text())
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
