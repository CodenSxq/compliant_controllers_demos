"""Check demo attachments against a live simulator without commanding motion."""

import time

from controller_manager_msgs.srv import ListControllers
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


def verify_tools(node, robot, tools, arm_client):
    parent = PARENTS[robot]
    gripper = None
    if 'robotiq' in tools:
        source, target = 'onrobot_fts_link', 'robotiq_85_base_link'
        finger = 'robotiq_85_left_knuckle_link'
        gripper = node.create_client(
            ListControllers, f'/{robot}/robotiq/controller_manager/list_controllers')
    else:
        source, target = 'ft_sensor', robot + '_hand_tcp'
        finger = robot + '_leftfinger'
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
