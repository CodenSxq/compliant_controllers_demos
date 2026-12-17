"""Read and check a tool snapshot before touching the controller manager."""

import xml.etree.ElementTree as ET

import rclpy
from rcl_interfaces.srv import GetParameters


def fetch(node, service, assembly, tcp, parent):
    client = node.create_client(GetParameters, service)
    if not client.wait_for_service(timeout_sec=20):
        raise RuntimeError(f'{service} is unavailable')
    request = GetParameters.Request(names=['assembly', 'active_tcp', 'robot_description'])
    # DDS can discover a parameter service before the response path is ready.
    # Only repeat this read-only query, never controller operations.
    for _ in range(3):
        result = client.call_async(request)
        rclpy.spin_until_future_complete(node, result, timeout_sec=3)
        if result.done() and result.result() is not None:
            break
        client.remove_pending_request(result)
    else:
        raise RuntimeError('No response from the mounted model')
    mounted, active, xml = (p.string_value for p in result.result().values)
    if (mounted, active) != (assembly, tcp):
        raise ValueError(f'Expected {assembly} at {tcp}, received {mounted} at {active}')
    validate_mount(xml, assembly, tcp, parent)
    return xml


def validate_mount(xml, assembly, tcp, parent):
    robot = ET.fromstring(xml)
    links = {link.get('name') for link in robot.findall('link')}
    if robot.find('ros2_control') is not None or not {parent, tcp} <= links:
        raise ValueError('Invalid mounted kinematic model')
    if assembly == 'bare':
        if tcp != parent:
            raise ValueError('A bare arm must use its own end frame')
        return
    joint = robot.find("joint/child[@link='tool_adapter']/..")
    if (joint is None or joint.get('type') != 'fixed'
            or joint.get('name') != f'{assembly}_tool_adapter_{parent}_joint'
            or joint.find('parent').get('link') != parent):
        raise ValueError(f'Expected {assembly} attached at {parent}')
    parents = {j.find('child').get('link'): j.find('parent').get('link')
               for j in robot.findall('joint')}
    frame = tcp
    seen = set()
    while frame != 'tool_adapter':
        if frame == parent:
            if tcp == parent:
                return
            break
        if frame in seen or frame not in parents:
            break
        seen.add(frame)
        frame = parents[frame]
    else:
        return
    raise ValueError(f'{tcp} is outside the selected tool')
