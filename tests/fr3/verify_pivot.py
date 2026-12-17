"""Verify that the isolated FR3 mock consumes FZI's model and pivot commands."""

import os
import runpy
import signal
import subprocess
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
from rclpy.node import Node
from pathlib import Path
import math
import numpy as np
from scipy.spatial.transform import Rotation
from compliant_controllers_msgs.msg import CartesianCommand
import rclpy
from compliant_controllers_msgs.srv import GetControllerState

if (
    not __debug__
    or os.environ.get('ROS_DOMAIN_ID') != '191'
    or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
):
    raise SystemExit('Requires localhost domain 191 and Python assertions')
Path('reports/fr3_migration/pivot').mkdir(parents=True, exist_ok=True)
rclpy.init()
node = rclpy.create_node('check_integrated')
received = []
node.create_subscription(CartesianCommand, '/fr3/cartesian_command', received.append, 5)
c = node.create_client(
    GetControllerState, '/fr3/cartesian_impedance_controller/get_controller_state'
)


class TestSender(Node):
    """Wait for both the mock controller and the observer before the one-shot send."""

    def create_publisher(self, *args, **kwargs):
        publisher = super().create_publisher(*args, **kwargs)
        if publisher.topic_name == '/fr3/cartesian_command':
            deadline = time.monotonic() + 5
            while publisher.get_subscription_count() < 2:
                if time.monotonic() >= deadline:
                    raise RuntimeError('Controller and test observer did not both subscribe')
                rclpy.spin_once(self, timeout_sec=0.05)
        return publisher


def read():
    f = c.call_async(GetControllerState.Request(include_robot_description=True))
    rclpy.spin_until_future_complete(node, f, timeout_sec=2)
    return f.result()


with Path('reports/fr3_migration/pivot/integrated.log').open('w') as log:
    p = subprocess.Popen(
        [
            'ros2',
            'launch',
            'compliant_controllers_fr3',
            'local.launch.xml',
            'assembly:=kwr75b,hand,d405',
            'hardware:=mock',
            'start_controller:=true',
        ],
        start_new_session=True,
        stdout=log,
        stderr=subprocess.STDOUT,
    )
    try:
        end = time.monotonic() + 22
        while time.monotonic() < end and p.poll() is None:
            if c.wait_for_service(timeout_sec=0.3):
                r = read()
                if r and r.available and r.lifecycle_state_label == 'active':
                    break
        else:
            raise RuntimeError('No active controller')
        assert (
            r.control_frame == 'fr3_link8'
            and r.compliance_frame == 'fr3_hand_tcp'
            and r.compliance_frame_enabled
        )
        assert abs(r.control_to_compliance.translation.z - 0.1364) < 1e-7
        assert (
            'kwr75b_hand_d405_tool_adapter_fr3_link8_joint' in r.robot_description
            and '<ros2_control' not in r.robot_description
        )
        print('FZI URDF confirmed, active TCP compliance', r.control_to_compliance.translation)
        package = 'compliant_controllers_tools'
        script = Path(get_package_prefix(package)) / 'lib' / package / 'tcp_pivot.py'
        run = runpy.run_path(str(script))['run']
        for send, reset, kp, ko in [
            (False, False, 200.0, 10.0),
            (True, False, 1000.0, 0.0),
            (True, True, 200.0, 10.0),
        ]:
            sender = TestSender('tcp_pivot', namespace='/fr3')
            try:
                run(sender, SimpleNamespace(frame='fr3_hand_tcp', send=send, reset=reset, stiffness=1000.0))
            finally:
                sender.destroy_node()
            r = read()
            assert list(r.stiffness) == [
                kp if i == j and i < 3 else ko if i == j else 0.0
                for i in range(6)
                for j in range(6)
            ]
            np.testing.assert_allclose(
                np.array(r.damping).reshape(6, 6),
                np.diag([2 * math.sqrt(kp)] * 3 + [2 * math.sqrt(ko)] * 3),
            )
            if send:
                deadline = time.monotonic() + 2
                while not received and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert len(received) == 1
                wire = received.pop()
                assert (
                    wire.target_frame == 'fr3_hand_tcp'
                    and wire.header.frame_id == r.reference_frame
                )
                assert list(wire.damping_ori) == list(r.cartesian_command.damping_ori)

                # Verify the full reference round trip, including the Hand yaw.
                def xyz(p):
                    return np.array([p.x, p.y, p.z])

                def rot(q):
                    return Rotation.from_quat([q.x, q.y, q.z, q.w])

                offset = r.control_to_compliance
                control = rot(r.pose.orientation)
                np.testing.assert_allclose(
                    xyz(wire.pose.position),
                    xyz(r.pose.position) + control.apply(xyz(offset.translation)),
                    atol=1e-9,
                )
                expected = control * rot(offset.rotation)
                assert (expected.inv() * rot(wire.pose.orientation)).magnitude() < 1e-8
                applied = r.cartesian_command.pose
                np.testing.assert_allclose(xyz(applied.position), xyz(r.pose.position), atol=1e-9)
                assert (control.inv() * rot(applied.orientation)).magnitude() < 1e-8
                print('PASS TCP topic pose, flange round trip and damping')
            else:
                assert not received
        print('PASS integrated controller')
    finally:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=9)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        node.destroy_node()
        rclpy.shutdown()
