#!/usr/bin/env python3
"""Capture the simulator's transient-local model without blocking the launch loop."""
import argparse
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('topic')
    parser.add_argument('output', type=Path)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = rclpy.create_node('read_arm')
    try:
        result = rclpy.task.Future()
        node.create_subscription(
            String, args.topic, lambda msg: result.set_result(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        rclpy.spin_until_future_complete(node, result, timeout_sec=45)
        if not result.done():
            raise RuntimeError(f'Missing arm description on {args.topic}')
        args.output.write_text(result.result())
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
