"""Read the independent FR3 tool tree and evaluate its zero-displacement geometry."""

from collections import defaultdict
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def read_tools(timeout=30.0):
    """Called by simulator preparation processes, outside the ROS launch loop."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    context = Context()
    context.init(args=[])
    node = rclpy.create_node('read_fr3_tools', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    topic = '/fr3/tools/robot_description'
    result = rclpy.task.Future()
    try:
        node.create_subscription(
            String, topic, lambda msg: result.set_result(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        executor.spin_until_future_complete(result, timeout_sec=timeout)
        if not result.done():
            raise RuntimeError(f'Missing {topic}. Start Tools with the same assembly and ROS domain.')
        return result.result()
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()


def origin(element):
    """Return the transform of an element's optional URDF origin, in metres."""
    tag = element.find('origin')
    pose = np.eye(4)
    if tag is not None:
        pose[:3, 3] = list(map(float, tag.get('xyz', '0 0 0').split()))
        angles = list(map(float, tag.get('rpy', '0 0 0').split()))
        pose[:3, :3] = Rotation.from_euler('xyz', angles).as_matrix()
    return pose


def transforms(root, parent='fr3_link8'):
    """Return poses of descendants relative to parent, including parent."""
    children = defaultdict(list)
    for joint in root.findall('joint'):
        children[joint.find('parent').get('link')].append(joint)
    if root.find(f"link[@name='{parent}']") is None:
        raise ValueError(f'Missing tool frame {parent}')
    poses = {parent: np.eye(4)}
    stack = [parent]
    while stack:
        name = stack.pop()
        for joint in children[name]:
            child = joint.find('child').attrib['link']
            if child in poses:
                raise ValueError(f'Duplicate tool link {child}')
            poses[child] = poses[name] @ origin(joint)
            stack.append(child)
    return poses


def wrist_load(xml):
    """Combine inertias downstream of the measuring face in ft_sensor axes."""
    root = ET.fromstring(xml)
    poses = transforms(root, 'ft_sensor')
    bodies = []
    for link in root.findall('link'):
        name = link.get('name')
        body = link.find('inertial')
        if name not in poses or name == 'ft_sensor' or body is None:
            continue
        mass = float(body.find('mass').attrib['value'])
        if mass <= 0:
            continue
        pose = poses[name] @ origin(body)
        rot = pose[:3, :3]
        tensor = body.find('inertia').attrib
        xx, xy, xz, yy, yz, zz = (float(tensor[k]) for k in 'ixx ixy ixz iyy iyz izz'.split())
        inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        bodies.append((mass, pose[:3, 3], rot @ inertia @ rot.T))
    total = sum(m for m, _, _ in bodies)
    if not total:
        raise ValueError('KWR simulation requires downstream inertia, e.g. Franka Hand')
    center = sum(m * p for m, p, _ in bodies) / total
    inertia = np.zeros((3, 3))
    for mass, point, tensor in bodies:
        d = point - center
        inertia += tensor + mass * (d @ d * np.eye(3) - np.outer(d, d))
    return total, center, inertia


def reaction(load, rotation, acceleration, omega, alpha):
    """Free-space load on the wrist. Acceleration of COM in base, angular terms in sensor."""
    mass, center, tensor = load
    force = mass * (rotation.T @ (np.array([0., 0., -9.81]) - acceleration))
    torque = np.cross(center, force) - tensor @ alpha - np.cross(omega, tensor @ omega)
    return force, torque
