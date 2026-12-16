"""Check demo attachments against a live simulator without commanding motion."""

import time

from compliant_controllers_msgs.srv import GetControllerState
from controller_manager_msgs.srv import ListControllers
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import WrenchStamped
import numpy as np
import rclpy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener


PARENTS = {'fr3': 'fr3_link8', 'ur': 'tool0', 'lbr': 'lbr_link_ee', 'flexiv': 'flange'}


def active(node, client):
    future = client.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    if not future.done():
        return set()
    return {c.name for c in future.result().controller if c.state == 'active'}


def verify_snapshot(node, robot, tools, parent, tcp, manager):
    def read(service, name, request):
        client = node.create_client(service, name)
        assert client.wait_for_service(timeout_sec=4), name
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=4)
        assert future.done(), name
        return future.result()

    snapshot = read(GetParameters, f'/{robot}/fzi/mounted_model/get_parameters',
                    GetParameters.Request(names=['assembly', 'active_tcp', 'robot_description']))
    assembly, tip, xml = [v.string_value for v in snapshot.values]
    assert assembly == '_'.join(sorted(tools.split(','))) and tip == tcp
    assert f'{assembly}_tool_adapter_{parent}_joint' in xml and '<ros2_control' not in xml
    ns = manager.srv_name.split('/controller_manager/')[0]
    state = read(GetControllerState, ns + '/cartesian_impedance_controller/get_controller_state',
                 GetControllerState.Request(include_robot_description=True))
    assert state.available and state.lifecycle_state_label == 'active', state.message
    assert state.control_frame == parent and state.compliance_frame == tcp, (
        state.control_frame, state.compliance_frame)
    assert state.robot_description == xml, 'Controller did not use the FZI snapshot'
    print('PASS FZI controller snapshot', robot, assembly, tcp, flush=True)


def verify_tools(node, robot, tools, arm_client):
    parent = PARENTS[robot]
    if tools in ('d405', 'kwr75b'):
        tip = 'd405_preview_optical_frame' if tools == 'd405' else 'ft_sensor'
        verify_snapshot(node, robot, tools, parent, tip, arm_client)
        return
    gripper = None
    if 'robotiq' in tools:
        source, target = 'onrobot_fts_link', 'robotiq_85_base_link'
        finger = 'robotiq_85_left_knuckle_link'
        gripper = node.create_client(
            ListControllers, f'/{robot}/robotiq/controller_manager/list_controllers')
    else:
        source, target = 'ft_sensor', robot + '_hand_tcp'
        finger = robot + '_leftfinger'
    verify_snapshot(node, robot, tools, parent, target, arm_client)
    tf = Buffer()
    listener = TransformListener(tf, node)
    topic = f'/{robot}/tools/wrench'
    received = []
    node.create_subscription(WrenchStamped, topic + '_tcp', received.append, 10)
    sensor = node.create_publisher(WrenchStamped, topic, 10)
    sample = WrenchStamped()
    sample.header.frame_id = source
    sample.wrench.force.x, sample.wrench.force.y, sample.wrench.force.z = 1., 2., 3.
    sample.wrench.torque.x, sample.wrench.torque.y, sample.wrench.torque.z = 4., 5., 6.
    deadline = time.monotonic() + 15
    frames = [source, target, finger, 'd405_preview_optical_frame']
    next_sample = 0
    while time.monotonic() < deadline:
        if not received and time.monotonic() > next_sample:
            sensor.publish(sample)
            next_sample = time.monotonic() + 0.1
        rclpy.spin_once(node, timeout_sec=0.1)
        missing = [f for f in frames if not tf.can_transform(parent, f, Time())]
        if missing or not received:
            continue
        if gripper is None or (gripper.service_is_ready() and
                {'joint_state_broadcaster', 'robotiq_gripper_controller'} <= active(node, gripper)):
            break
        time.sleep(0.1)
    else:
        raise RuntimeError(f'{robot}: missing TF {missing}, received {len(received)} wrenches')
    assert {'joint_state_broadcaster', 'cartesian_impedance_controller'} <= active(node, arm_client)
    transform = tf.lookup_transform(target, source, Time()).transform
    p, q = transform.translation, transform.rotation
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    force = rotation.apply([1., 2., 3.])
    torque = rotation.apply([4., 5., 6.]) + np.cross([p.x, p.y, p.z], force)
    result = received[-1]
    assert result.header.frame_id == target
    for actual, expected in [(result.wrench.force, force), (result.wrench.torque, torque)]:
        np.testing.assert_allclose([actual.x, actual.y, actual.z], expected, atol=1e-8)
    listener.unregister()
    print('PASS', robot, tools, 'TF and wrench', source, '->', target, flush=True)
