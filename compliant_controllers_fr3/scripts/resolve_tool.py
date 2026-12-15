#!/usr/bin/env python3
"""Fetch one validated kinematic snapshot before starting the FR3 control node."""

import argparse
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import rclpy
from rcl_interfaces.srv import GetParameters


def fetch(node, service, assembly, tcp):
    client = node.create_client(GetParameters, service)
    if not client.wait_for_service(timeout_sec=20):
        raise RuntimeError(f'{service} is unavailable')
    request = GetParameters.Request(names=['assembly', 'active_tcp', 'robot_description'])
    result = client.call_async(request)
    rclpy.spin_until_future_complete(node, result, timeout_sec=10)
    if not result.done() or result.result() is None:
        raise RuntimeError('No response from the mounted model')
    mounted, active, xml = (p.string_value for p in result.result().values)
    if (mounted, active) != (assembly, tcp):
        raise ValueError(f'Expected {assembly} at {tcp}, received {mounted} at {active}')
    robot = ET.fromstring(xml)
    links = {link.get('name') for link in robot.findall('link')}
    if robot.find('ros2_control') is not None or not {'fr3_link8', tcp} <= links:
        raise ValueError('Invalid mounted kinematic model')
    return xml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-node', default='/fr3/fzi/mounted_model')
    parser.add_argument('--assembly', required=True)
    parser.add_argument('--tcp', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('resolve_tool')
    try:
        xml = fetch(node, args.model_node.rstrip('/') + '/get_parameters', args.assembly, args.tcp)
        args.output.write_text(xml, encoding='utf-8')
        node.get_logger().info(f'Received {args.assembly} at {args.tcp}')
    except (RuntimeError, ValueError, ET.ParseError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
