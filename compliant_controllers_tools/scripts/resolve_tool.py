#!/usr/bin/env python3
"""Fetch one validated kinematic snapshot before starting the control node."""

import argparse
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import rclpy
from compliant_controllers_tools.snapshot import fetch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-node', required=True)
    parser.add_argument('--assembly', required=True)
    parser.add_argument('--parent', required=True)
    parser.add_argument('--tcp', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('resolve_tool')
    try:
        xml = fetch(node, args.model_node.rstrip('/') + '/get_parameters', args.assembly, args.tcp, args.parent)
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
