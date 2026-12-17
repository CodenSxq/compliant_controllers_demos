"""Verify the standalone mock gripper without sending commands."""

import os
import signal
import subprocess
import time

from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def test_mock_gripper(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '186')
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'log'))
    namespace = f'/cell_{os.getpid()}/robotiq'
    with (tmp_path / 'mock.log').open('w') as log:
        process = subprocess.Popen(
            [
                'ros2',
                'launch',
                'compliant_controllers_tools',
                'robotiq.launch.xml',
                'hardware:=mock',
                'namespace:=' + namespace,
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        rclpy.init()
        node = rclpy.create_node('verify_gripper')
        try:
            client = node.create_client(
                ListControllers, namespace + '/controller_manager/list_controllers'
            )
            joints = set()
            node.create_subscription(
                JointState,
                namespace + '/joint_states',
                lambda msg: joints.update(msg.name),
                qos_profile_sensor_data,
            )
            deadline = time.monotonic() + 15
            while 'robotiq_85_left_knuckle_joint' not in joints:
                assert process.poll() is None
                assert time.monotonic() < deadline, node.get_topic_names_and_types()
                rclpy.spin_once(node, timeout_sec=0.2)

            assert client.wait_for_service(timeout_sec=3)
            controllers = {}
            while time.monotonic() < deadline:
                future = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                assert future.done()
                controllers = {c.name: c.state for c in future.result().controller}
                if controllers == {
                    'joint_state_broadcaster': 'active',
                    'robotiq_gripper_controller': 'active',
                }:
                    return
                time.sleep(0.2)
            raise AssertionError(controllers)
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
