"""Start each isolated simulator demo and require live robot-specific joint states."""

import argparse
from contextlib import contextmanager, suppress
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix

from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from compliant_controllers_mujoco.profile import Profile

ROBOTS = ('fr3', 'lbr', 'ur', 'flexiv')


@contextmanager
def simulation(sim, robot, package, output, tools):
    args = [f'{sim}.launch.xml', 'headless:=true']
    if tools:
        args.append('assembly:=' + tools)
    if sim == 'mujoco':
        model = output / robot
        generator = Path(get_package_prefix(package)) / 'lib' / package / 'generate_model.py'
        subprocess.run([sys.executable, str(generator), '--output', str(model)], check=True)
        args.append('model_dir:=' + str(model))
    elif robot == 'flexiv':
        model = output / 'flexiv-gz'
        subprocess.run(['ros2', 'run', package, 'generate_gazebo_model.py', '--output', str(model)],
                       check=True)
        args.append('model_dir:=' + str(model))
    with (output / (robot + '.log')).open('w') as log:
        child = subprocess.Popen(['ros2', 'launch', package, *args], start_new_session=True,
                                 stdout=log, stderr=subprocess.STDOUT)
        try:
            yield child
        finally:
            if child.poll() is None:
                if sim == 'gazebo':
                    subprocess.run(
                        ['ign', 'service', '-s', '/server_control', '--reqtype',
                         'ignition.msgs.ServerControl', '--reptype', 'ignition.msgs.Boolean',
                         '--timeout', '2000', '--req', 'stop: true'],
                        stdout=subprocess.DEVNULL, check=False,
                    )
                with suppress(ProcessLookupError):
                    child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=14)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            # The Fortress Ruby launcher may exit before its server process.
            with suppress(ProcessLookupError):
                os.killpg(child.pid, signal.SIGKILL)


def verify(sim, robot, output, tools=False):
    package = 'compliant_controllers_' + robot
    namespace = '/lbr' if robot == 'lbr' and sim == 'gazebo' else ''
    domain = (201 if sim == 'gazebo' else 205) + ROBOTS.index(robot)
    partition = f'offline_{robot}_{os.getpid()}'
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(domain),
                      IGN_PARTITION=partition, GZ_PARTITION=partition,
                      IGN_IP='127.0.0.1', GZ_IP='127.0.0.1', IGN_HOMEDIR=str(output),
                      LIBGL_ALWAYS_SOFTWARE='1', EGL_PLATFORM='surfaceless')
    os.environ.pop('ROS_DISCOVERY_SERVER', None)
    required = set(Profile.load(package).home)
    samples = set()
    clock = []

    def tick(msg):
        stamp = msg.clock.sec * 10**9 + msg.clock.nanosec
        if clock and stamp < clock[-1]:
            clock.clear()
            samples.clear()
        clock.append(stamp)

    def joint_state(msg):
        if required <= set(msg.name) and len(msg.position) == len(msg.name):
            assert all(math.isfinite(q) for q in msg.position)
            samples.add(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)

    rclpy.init(args=[])
    node = rclpy.create_node('check_' + robot)
    node.create_subscription(JointState, namespace + '/joint_states', joint_state, qos_profile_sensor_data)
    if sim == 'mujoco':
        node.create_subscription(Clock, '/clock', tick, qos_profile_sensor_data)
    client = node.create_client(ListControllers, namespace + '/controller_manager/list_controllers')
    try:
        with simulation(sim, robot, package, output, tools) as child:
            deadline = time.monotonic() + 50
            while child.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.2)
                if sim == 'mujoco' and (not clock or clock[-1] - clock[0] < 1_000_000_000):
                    continue
                if len(samples) < 3 or max(samples) - min(samples) < 250_000_000 or not client.service_is_ready():
                    continue
                future = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=2)
                if future.done():
                    active = {c.name for c in future.result().controller if c.state == 'active'}
                    if {'joint_state_broadcaster', 'cartesian_impedance_controller'} <= active:
                        print('PASS', sim, robot, len(required), 'joints', sorted(active), flush=True)
                        if tools:
                            from simulator_tools import verify_tools
                            verify_tools(node, robot, tools, client)
                        return
                time.sleep(0.2)
            raise RuntimeError(f'{robot}: {len(samples)} joint samples. See {output}/{robot}.log')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sim', choices=['mujoco', 'gazebo'])
    parser.add_argument('--tools', choices=['d405', 'kwr75b', 'onrobot,robotiq,d405', 'kwr75b,hand,d405'],
                        help='Check the attached tool model, finger states and wrench transform')
    parser.add_argument('--robot', choices=ROBOTS)
    parser.add_argument('--output', type=Path, default=Path('reports'))
    args = parser.parse_args()
    args.output = args.output / args.sim
    args.output.mkdir(parents=True, exist_ok=True)
    for name in [args.robot] if args.robot else ROBOTS:
        verify(args.sim, name, args.output.resolve(), args.tools)
