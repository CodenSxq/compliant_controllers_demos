#!/usr/bin/env python3
"""Expose the validated, startup-only FZI assembly to configure_tool_controller."""
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tool_change_interfaces.msg import State


def joints(root):
    result = {}
    for joint in root.findall('joint'):
        child = joint.find('child').attrib['link']
        if child in result:
            raise ValueError(f'Duplicate parent for {child}')
        origin = joint.find('origin')
        attrs = origin.attrib if origin is not None else {}
        rotation = Rotation.from_euler('xyz', np.array(attrs.get('rpy', '0 0 0').split(), float))
        result[child] = (
            joint.find('parent').attrib['link'],
            joint.attrib['type'],
            np.array(attrs.get('xyz', '0 0 0').split(), float),
            rotation,
        )
    return result


def validate(reference, actual):
    a, b = joints(reference), joints(actual)
    if set(a) != set(b) or actual.find('ros2_control') is not None:
        raise ValueError('FZI must provide the mounted kinematic tree without driver interfaces')
    for child, (parent, kind, pos, rot) in a.items():
        p, k, xyz, orientation = b[child]
        if (
            (p, k) != (parent, kind)
            or not np.allclose(xyz, pos, atol=1e-5, rtol=0)
            or (rot.inv() * orientation).magnitude() > 2e-5
        ):
            raise ValueError(f'FZI disagrees with the mounted model at {child}')


def main():
    rclpy.init()
    reader = rclpy.create_node('validate_model')
    reference = ET.fromstring(reader.declare_parameter('reference_xml', '').value)
    assembly = reader.declare_parameter('assembly', '').value
    parent = reader.declare_parameter('parent_link', '').value
    tcp = reader.declare_parameter('active_tcp', '').value
    tips = reader.declare_parameter('tips', ['']).value
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    samples = {}
    for topic, kind in [
        ('robot_description', String),
        ('robot_description_semantic', String),
        ('tool_change_manager/state', State),
    ]:
        reader.create_subscription(kind, topic, lambda m, t=topic: samples.update({t: m}), qos)
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        rclpy.spin_once(reader, timeout_sec=0.1)
        if assembly == 'bare' and 'robot_description' in samples:
            xml = samples['robot_description'].data
            validate(reference, ET.fromstring(xml))
            break
        if len(samples) != 3:
            continue
        states = samples['tool_change_manager/state'].tool_states
        if (
            len(states) != 1
            or not states[0].active
            or states[0].name != assembly
            or (states[0].parent != parent or states[0].active_parent_group != 'arm')
        ):
            raise ValueError(f'Expected {assembly} mounted on {parent}')
        xml = samples['robot_description'].data
        model = ET.fromstring(xml)
        semantic = ET.fromstring(samples['robot_description_semantic'].data)
        joint = f'{assembly}_tool_adapter_{parent}_joint'
        if model.find(f"joint[@name='{joint}']") is None:
            continue
        if any(
            semantic.find(f"group[@name='arm_{tip}']/chain[@tip_link='{tip}']") is None
            for tip in tips
        ):
            continue
        validate(reference, model)
        break
    else:
        raise RuntimeError('FZI did not provide a validated assembly')
    namespace = reader.get_namespace()
    reader.destroy_node()
    node = rclpy.create_node('mounted_model', namespace=namespace, use_global_arguments=False)
    node.declare_parameter('robot_description', xml, ParameterDescriptor(read_only=True))
    node.declare_parameter('assembly', assembly, ParameterDescriptor(read_only=True))
    node.declare_parameter('active_tcp', tcp, ParameterDescriptor(read_only=True))
    node.get_logger().info(f'Mounted model ready: {assembly} TCP {tcp}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
