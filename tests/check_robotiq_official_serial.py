"""Isolated 2F-85 PTY test for Robotiq ROS 1.4.1 + SDK 3.2.0.

Run in the official Humble test image with --network none and no devices.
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
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.action import ActionClient
from rclpy.action.graph import get_action_names_and_types
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml

JOINT = 'robotiq_85_left_knuckle_joint'
NS = '/fr3/robotiq'
CONTROLLER = 'robotiq_gripper_controller'

# Independent 2F-85 byte expectations, rounded over the profile's spans:
# 0..0.7929 rad -> 3..230, 0.02..0.15 m/s and 0..235 N -> 0..255.
# Each row specifies goal, expected FC23 command, final encoder count and gOBJ.
CASES = [
    ('close', (.25, .10, 60.), (75, 157, 65), 75, 3),
    ('open', (.10, .04, 25.), (32, 39, 27), 32, 3),
    ('closing_contact', (.53, .07, 35.), (155, 98, 38), 65, 2),
    ('opening_contact', (.05, .09, 85.), (17, 137, 92), 48, 1),
    ('slow', (.74, .03, 70.), (215, 20, 76), 215, 3),
    ('cancel', (.18, .11, 105.), (55, 177, 114), 190, 0),
]
DEFAULT = (3, 255, 128)


def frame(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return data + crc.to_bytes(2, 'little')


class Device:
    """Emulate only the SDK's initial FC03 and cyclic FC23 exchanges."""

    def __init__(self):
        self.frames = []
        self.position = 3
        self.target = None
        self.error = None
        self.stop = threading.Event()

    def move(self, target, now):
        if target != self.target:
            self.target = target
            self.start = now
            self.origin = self.position
        for case, _, command, stop, obj in CASES:
            if command[0] != target:
                continue
            duration = 2.4 if case == 'slow' else 0.15
            fraction = (now - self.start) / duration
            if fraction >= 1:
                self.position = stop
                return obj
            # Remain outside the 0.02 rad position tolerance until settling.
            travel = stop - self.origin
            margin = 8 if travel > 0 else -8
            self.position = round(self.origin + fraction * (travel - margin))
            return 0
        self.position = target  # Post-activation open or cancel hold.
        return 3

    def respond(self, request):
        if request != frame(request[:-2]):
            raise ValueError(f'Invalid CRC: {request.hex()}')
        if request[:-2] == bytes.fromhex('09 03 07 d0 00 03'):
            return frame(bytes([9, 3, 6, 0, 0, 0, 3, 3, 0]))
        if request[:11] != bytes.fromhex('09 17 07 d0 00 03 03 e8 00 03 06'):
            raise ValueError(f'Unexpected request: {request.hex()}')
        now = monotonic()
        action = request[11]
        command = tuple(request[14:17])
        flags = {0: 0, 1: 0x31, 9: 0x39}[action]
        if action == 9:
            obj = self.move(command[0], now)
            flags |= obj << 6
            self.frames.append((now, command, self.position, obj, request.hex()))
        return frame(bytes([9, 23, 6, flags, 0, 0, command[0], self.position, 0]))

    def serve(self, master):
        buffer = bytearray()
        try:
            while not self.stop.is_set():
                if not select.select([master], [], [], .1)[0]:
                    continue
                buffer.extend(os.read(master, 256))
                while len(buffer) >= 2:
                    size = {3: 8, 23: 19}[buffer[1]]
                    if len(buffer) < size:
                        break
                    reply = self.respond(bytes(buffer[:size]))
                    del buffer[:size]
                    if os.write(master, reply) != len(reply):
                        raise OSError('Short PTY write')
        except Exception as exc:
            self.error = exc


@contextmanager
def controller(device, work):
    master, slave = os.openpty()
    tty.setraw(slave)
    port = os.ttyname(slave)
    worker = threading.Thread(target=device.serve, args=(master,), daemon=True)
    worker.start()
    try:
        directory = Path(get_package_share_directory('compliant_controllers_tools')) / 'launch'
        configure = runpy.run_path(str(directory / '_robotiq.py'))['gripper_config']
        description, params = configure(NS, port, mock=False)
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


def diagnose(node, device, maps):
    states = []

    def observe(msg):
        values = msg.interface_values[msg.joint_names.index(JOINT)]
        state = dict(zip(values.interface_names, values.values))
        states.append((monotonic(), state['position'], state['object_status']))

    def wait(predicate, timeout=5):
        end = monotonic() + timeout
        while not predicate():
            if device.error:
                raise device.error
            if monotonic() > end:
                raise TimeoutError((device.frames[-3:], states[-3:]))
            rclpy.spin_once(node, timeout_sec=.02)

    node.create_subscription(DynamicJointState, NS + '/dynamic_joint_states',
                             observe, qos_profile_sensor_data)
    action = NS + '/' + CONTROLLER + '/gripper_cmd'
    wait(lambda: dict(get_action_names_and_types(node)).get(action) == ['control_msgs/action/ParallelGripperCommand'])
    client = ActionClient(node, ParallelGripperCommand, action)
    assert client.wait_for_server(timeout_sec=5)
    listing = node.create_client(ListControllers, NS + '/controller_manager/list_controllers')
    assert listing.wait_for_service(timeout_sec=5)
    response = listing.call_async(ListControllers.Request())
    wait(response.done)
    gripper, = [c for c in response.result().controller if c.name == CONTROLLER]
    assert gripper.type == 'robotiq_controllers/GripperActionController'
    assert gripper.state == 'active'
    libraries = sorted({line.split()[-1] for line in maps.splitlines()
                        if '/librobotiq' in line or '/libparallel_gripper' in line})
    for lib in ('robotiq_controllers', 'robotiq_driver'):
        expected = Path(get_package_prefix(lib)) / 'lib' / f'lib{lib}.so'
        assert str(expected.resolve(strict=True)) in libraries, libraries
    print(json.dumps(dict(action=action, plugin=gripper.type, interfaces=gripper.claimed_interfaces,
                          libraries=libraries)), flush=True)
    previous = DEFAULT
    wait(lambda: states and [f[1] for f in device.frames[-3:]] == [previous] * 3)
    issues = []
    for case, goal, expected, stop, final_obj in CASES:
        position, speed, force = goal
        start = monotonic()
        command = JointState(name=[JOINT], position=[position], velocity=[speed], effort=[force])
        sent = client.send_goal_async(ParallelGripperCommand.Goal(command=command))
        wait(sent.done)
        handle = sent.result()
        assert handle.accepted
        result = handle.get_result_async()
        cancel = case == 'cancel'
        if cancel:
            wait(lambda: states[-1][2] == 0 and abs(states[-1][1] - radians(stop)) < 1e-6)
            assert not result.done()
            canceled = handle.cancel_goal_async()
            wait(canceled.done)
            assert canceled.result().goals_canceling
        wait(result.done)
        end = monotonic()
        outcome = result.result()
        reply = outcome.result

        # Even a premature result must not truncate evidence of continuing motion.
        stable = (stop, *DEFAULT[1:]) if cancel else expected
        wait(lambda: [f[1] for f in device.frames[-3:]] == [stable] * 3
             and states[-1][2] == (3 if cancel else final_obj)
             and abs(states[-1][1] - radians(stop)) < 1e-6)
        frames = [f for f in device.frames if f[0] >= start]
        first = next(i for i, f in enumerate(frames) if f[1][0] == expected[0])
        hold = next((i for i, f in enumerate(frames) if cancel and f[1][0] == stop), len(frames))
        mixed = [f for i, f in enumerate(frames)
                 if f[1] != (previous if i < first else expected if i < hold else stable)]
        if mixed:
            issues.append(case + ': mixed command')
        motion = frames[first:hold]
        samples = [(t, p, obj) for t, p, obj in states if t >= motion[0][0]]
        moving = [(t, p) for t, p, obj in samples if obj == 0]
        assert moving and {f[3] for f in motion} == {0, final_obj}
        if case == 'slow':
            assert moving[-1][0] - moving[0][0] > 2
            assert len({p for _, p in moving}) > 30 and moving[-1][1] > moving[0][1]
            assert all(abs(p - position) > .02 for _, p in moving)
        if cancel:
            assert outcome.status == GoalStatus.STATUS_CANCELED and not reply.reached_goal
        else:
            settled = next(f[0] for f in motion if f[3] == final_obj)
            reached = final_obj == 3
            if (end < settled or outcome.status != GoalStatus.STATUS_SUCCEEDED
                    or reply.reached_goal != reached or reply.stalled == reached
                    or not reply.state.position
                    or abs(reply.state.position[0] - radians(stop)) > 1e-6):
                issues.append(case + ': unexpected action result')
        timeline = [samples[0]]
        for sample in samples[1:]:
            if sample[2] != timeline[-1][2] or sample[0] - timeline[-1][0] >= .25:
                timeline.append(sample)
        print(json.dumps(dict(
            case=case, goal=goal, previous=previous, expected=expected,
            first=motion[0][1], first_hex=motion[0][4], last=frames[-1][1],
            mixed_frames=len(mixed), mixed_hex=[f[4] for f in mixed[:3]],
            total_frames=len(frames), elapsed_s=round(end - start, 3),
            moving_s=round(moving[-1][0] - moving[0][0], 3),
            settled_s=None if cancel else round(settled - start, 3),
            status=outcome.status, stalled=reply.stalled, reached_goal=reply.reached_goal,
            result_rad=list(reply.state.position), gOBJ=sorted({f[3] for f in motion}),
            timeline_s_rad_object_status=[(round(t - start, 3), round(p, 4), obj)
                                          for t, p, obj in timeline],
        )), flush=True)
        previous = expected
    print(json.dumps({'blockers': issues}), flush=True)
    return 2 if issues else 0


def radians(count):
    return (count - 3) * .7929 / 227


def main():
    if not __debug__ or {name for _, name in socket.if_nameindex()} != {'lo'}:
        raise RuntimeError('Use --network none with assertions enabled')
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='185')
    os.environ.pop('ROS_DISCOVERY_SERVER', None)
    device = Device()
    with TemporaryDirectory() as tmp, controller(device, Path(tmp)) as maps:
        rclpy.init()
        node = rclpy.create_node('official_serial_probe')
        try:
            return diagnose(node, device, maps)
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
