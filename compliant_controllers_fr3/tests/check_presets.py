"""Exercise installed presets with GenericSystem, without loading hardware drivers."""

import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from compliant_controllers_msgs.srv import GetControllerState
from check_catalog import CASES, FLANGE, pose, render
import numpy as np


def verify(stack, output):
    assembly = stack.replace(',', '_') if stack != 'none' else 'bare'
    tcp = CASES.get(stack, [FLANGE])[0]
    node = rclpy.create_node('check_' + assembly)
    service = node.create_client(
        GetControllerState, '/fr3/cartesian_impedance_controller/get_controller_state'
    )
    descriptions = []
    node.create_subscription(
        String, '/fr3/robot_description', lambda msg: descriptions.append(msg.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    with (output / (assembly + '.log')).open('w') as log:
        child = subprocess.Popen(
            [
                'ros2',
                'launch',
                'compliant_controllers_fr3',
                'local.launch.xml',
                'assembly:=' + assembly.replace('_', ','),
                'hardware:=mock',
                'start_controller:=true',
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            end = time.monotonic() + 24
            while child.poll() is None and time.monotonic() < end:
                if not service.wait_for_service(timeout_sec=0.3):
                    continue
                future = service.call_async(
                    GetControllerState.Request(include_robot_description=True)
                )
                rclpy.spin_until_future_complete(node, future, timeout_sec=2)
                state = future.result()
                if state and state.available and state.lifecycle_state_label == 'active':
                    break
            else:
                raise RuntimeError(f'No active mock controller for {assembly}. See {log.name}')
            assert state.control_frame == FLANGE and state.compliance_frame == tcp
            actual = ET.fromstring(state.robot_description)
            assert actual.find('ros2_control') is None
            if stack != 'none':
                assert (
                    actual.find(f"joint[@name='{assembly}_tool_adapter_fr3_link8_joint']")
                    is not None
                )
            reference = render(stack)
            deadline = time.monotonic() + 5
            while not descriptions and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            assert descriptions, f'Missing public robot description for {assembly}'
            public = ET.fromstring(descriptions[-1])

            def tree(robot):
                return {j.get('name'): (j.find('parent').get('link'), j.find('child').get('link'))
                        for j in robot.findall('joint')}

            assert tree(public) == tree(reference), assembly
            assert public.findtext('ros2_control/hardware/plugin') == 'mock_components/GenericSystem'

            for tip in CASES.get(stack, [FLANGE]):
                np.testing.assert_allclose(
                    pose(actual, tip), pose(reference, tip), atol=2e-5, rtol=0
                )
            # Wait for both one-shot helpers to exit before interrupting launch.
            deadline = time.monotonic() + 6
            while time.monotonic() < deadline:
                finished = [
                    line
                    for line in Path(log.name).read_text().splitlines()
                    if 'process has finished cleanly' in line
                ]
                if all(
                    any(f'[{name}-' in line for line in finished)
                    for name in ('configure_tool_controller.py', 'spawner')
                ):
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            else:
                raise RuntimeError(f'Controller setup did not finish cleanly. See {log.name}')
            print('PASS', assembly, tcp, flush=True)
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=9)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            node.destroy_node()


if __name__ == '__main__':
    if (
        not __debug__
        or os.getenv('ROS_LOCALHOST_ONLY') != '1'
        or os.getenv('ROS_DOMAIN_ID') != '191'
    ):
        raise SystemExit('Run on localhost domain 191 with assertions enabled')
    output = Path('reports/fr3_migration/presets')
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    try:
        for stack in ['none', *CASES]:
            verify(stack, output)
    finally:
        rclpy.shutdown()
