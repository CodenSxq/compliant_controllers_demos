"""Offline Robotiq 2F-85 PTY diagnostic. Exit 0 on pass, 2 for a demonstrated
driver/controller mismatch, 1 for a setup, transport or control-case error.

Run inside the isolated Humble test image with --network none, no devices.
"""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import runpy
import select
import signal
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
import threading
from time import monotonic
import tty
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from control_msgs.action import ParallelGripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml

JOINT = 'robotiq_85_left_knuckle_joint'
NS = '/pty_test/robotiq'
CONTROLLER = 'robotiq_gripper_controller'
# Explicit expected (rPR, rSP, rFR) bytes for the pinned PickNik 2F-85 profile.
# The contact and slow simulations are selected by the requested position byte.
CASES = [
    ('close', (0.25, 0.10, 60.), (74, 170, 65)),
    ('open', (0.10, 0.04, 25.), (31, 68, 27)),
    ('contact', (0.53, 0.07, 35.), (154, 119, 37)),
    ('slow', (0.74, 0.03, 70.), (214, 51, 75)),
]


def frame(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return data + crc.to_bytes(2, 'little')


class Device:
    """Respond only to the two register ranges used by the pinned driver."""

    def __init__(self):
        self.writes = []
        self.reads = []
        self.position = self.target = 3
        self.mode = 'idle'
        self.error = None
        self.stop = threading.Event()

    def respond(self, request):
        if request != frame(request[:-2]):
            raise ValueError(f'Invalid CRC: {request.hex()}')
        if request[:7] == bytes.fromhex('09 10 03 e8 00 03 06'):
            if request[7] == 9:
                command = tuple(request[10:13])
                self.writes.append((monotonic(), command))
                self.target = command[0]
                self.mode = next((k for k, _, x in CASES if x[0] == self.target), 'idle')
            return frame(request[:6])
        if request[:-2] != bytes.fromhex('09 03 07 d0 00 06'):
            raise ValueError(f'Unexpected request: {request.hex()}')
        if self.mode == 'contact':
            obj = 2  # Contact while closing. Never advance toward the target.
        elif self.mode == 'slow' and self.position < self.target:
            self.position += 1  # About one encoder count every 10 ms.
            obj = 0 if self.position < self.target else 3
        else:
            self.position = self.target
            obj = 3
        self.reads.append((monotonic(), self.target, self.position, obj))
        status = [0x39 | (obj << 6), 0, 0, self.target, self.position, 0]
        return frame(bytes([9, 3, 12, *status, 0, 0, 0, 0, 0, 0]))

    def serve(self, master):
        buffer = bytearray()
        try:
            while not self.stop.is_set():
                if not select.select([master], [], [], 0.1)[0]:
                    continue
                buffer.extend(os.read(master, 256))
                while len(buffer) >= 2:
                    size = {3: 8, 16: 15}[buffer[1]]
                    if len(buffer) < size:
                        break
                    reply = self.respond(bytes(buffer[:size]))
                    del buffer[:size]
                    if os.write(master, reply) != len(reply):
                        raise OSError('Short PTY write')
        except Exception as exc:
            self.error = exc


@contextmanager
def controller(device, work, controller_library='libparallel_gripper_action_controller.so'):
    master, slave = os.openpty()
    tty.setraw(slave)
    port = os.ttyname(slave)
    worker = threading.Thread(target=device.serve, args=(master,), daemon=True)
    worker.start()
    try:
        directory = Path(get_package_share_directory('compliant_controllers_tools')) / 'launch'
        configure = runpy.run_path(str(directory / '_robotiq.py'))['gripper_config']
        description, params = configure(NS, port, mock=False, parallel=True)
        hardware, = ET.fromstring(description).findall('./ros2_control/hardware')
        ports = hardware.findall("param[@name='COM_port']")
        if (not port.startswith('/dev/pts/') or [p.text for p in ports] != [port]
                or hardware.findtext('plugin') != 'robotiq_driver/RobotiqGripperHardwareInterface'
                or hardware.findtext("param[@name='use_dummy']") != 'false'):
            raise RuntimeError('Expected the serial driver on our private PTY only')
        manager = NS + '/controller_manager'
        params[manager]['ros__parameters']['robot_description'] = description
        config = work / 'config.yaml'
        config.write_text(yaml.safe_dump(params))
        directory = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager'
        cmd = [directory / 'ros2_control_node', '--ros-args', '-r', '__ns:=' + NS,
               '--params-file', config]
        process = subprocess.Popen(cmd, stdout=sys.stderr)
        try:
            for name in ('joint_state_broadcaster', CONTROLLER):
                subprocess.run([directory / 'spawner', name, '-c', manager], check=True,
                               timeout=12, stdout=sys.stderr)
            maps = Path(f'/proc/{process.pid}/maps').read_text()
            for lib in ('librobotiq_driver.so', controller_library):
                assert '/tools_ws/install/lib/' + lib in maps, lib
            yield maps
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                    raise
            if device.error:
                raise device.error
    finally:
        device.stop.set()
        worker.join(timeout=1)
        os.close(master)
        os.close(slave)


def diagnose(node, device):
    states = []

    def observe(msg):
        i = msg.name.index(JOINT)
        states.append((monotonic(), msg.position[i], msg.velocity[i]))

    def wait(predicate, timeout=5):
        end = monotonic() + timeout
        while not predicate():
            if device.error:
                raise device.error
            if monotonic() > end:
                raise TimeoutError(f'Last writes: {device.writes[-3:]}')
            rclpy.spin_once(node, timeout_sec=0.02)

    node.create_subscription(JointState, NS + '/joint_states', observe, qos_profile_sensor_data)
    client = ActionClient(node, ParallelGripperCommand, NS + '/' + CONTROLLER + '/gripper_cmd')
    assert client.wait_for_server(timeout_sec=5)
    previous = (3, 255, 127)
    wait(lambda: states and [v for _, v in device.writes[-3:]] == [previous] * 3)
    issues = []
    for case, goal, expected in CASES:
        position, speed, force = goal
        start = monotonic()
        command = JointState(name=[JOINT], position=[position], velocity=[speed], effort=[force])
        sent = client.send_goal_async(ParallelGripperCommand.Goal(command=command))
        wait(sent.done)
        assert sent.result().accepted
        result = sent.result().get_result_async()
        wait(result.done)
        end = monotonic()
        outcome = result.result()
        status, reply = outcome.status, outcome.result
        # Keep sampling past the 1s deadline even if a faulty controller aborts early.
        if case == 'slow':
            wait(lambda: monotonic() - start > 1.2)
        reads = [
            (t, p, obj) for t, target, p, obj in device.reads
            if t >= start and target == expected[0]
        ]
        assert reads, (case, device.writes[-3:])
        samples = [(t, p, v) for t, p, v in states if t >= reads[0][0]]
        wait(lambda: [v for _, v in device.writes[-3:]] == [expected] * 3)
        transition = [(t, v) for t, v in device.writes if t >= start]
        writes = [(t, v) for t, v in transition if v[0] == expected[0]]
        wrong = [
            v for t, v in transition if v != (previous if t < writes[0][0] else expected)
        ]
        first_correct = next(t for t, v in writes if v == expected)
        if wrong:
            issues.append(case + ': mixed registers')
        reached = status == GoalStatus.STATUS_SUCCEEDED and reply.reached_goal and not reply.stalled
        stalled = status == GoalStatus.STATUS_ABORTED and reply.stalled and not reply.reached_goal
        if case == 'slow':
            assert samples and len({p for _, p, _ in samples}) > 30
            assert reads[-1][0] - reads[0][0] > 1.0
            assert samples[-1][1] > samples[0][1]
            if stalled:
                assert all(obj == 0 for _, _, obj in reads)
                assert all(abs(position - p) > 0.01 for _, p, _ in samples)
                issues.append('slow: stalled while moving')
            else:
                assert reached and abs(reply.state.position[0] - position) <= 0.01
        elif case == 'contact':
            assert stalled and all(obj == 2 for _, _, obj in reads)
            assert len({p for _, p, _ in reads}) == 1
        else:
            assert reached and abs(reply.state.position[0] - position) <= 0.01
        print(json.dumps(dict(
            case=case, goal=goal, previous=previous, expected=expected, first=writes[0][1],
            stable=writes[-1][1], mixed_frames=len(wrong), total_frames=len(transition),
            first_correct_ms=round((first_correct - writes[0][0]) * 1000, 2),
            elapsed_s=round(end - start, 3), status='stalled' if stalled else 'reached',
            gOBJ=sorted({obj for _, _, obj in reads}), result_rad=round(reply.state.position[0], 4),
            velocity=sorted({v for _, _, v in samples}),
            timeline_s_rad=[(round(t - start, 3), round(p, 4)) for t, p, _ in samples[::100]],
            last_sample_s_rad=(round(samples[-1][0] - start, 3), round(samples[-1][1], 4))
            if samples else None,
        )), flush=True)
        previous = expected
    print(json.dumps({'blockers': issues}), flush=True)
    return 2 if issues else 0


def main():
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {'lo'}:
        raise RuntimeError('Use an isolated container with --network none and assertions enabled')
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='185')
    os.environ.pop('ROS_DISCOVERY_SERVER', None)
    with TemporaryDirectory() as tmp:
        device = Device()
        with controller(device, Path(tmp)):
            rclpy.init()
            node = rclpy.create_node('serial_probe')
            try:
                return diagnose(node, device)
            finally:
                node.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
