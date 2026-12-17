#!/usr/bin/env python3
"""Serve FZI's semantic parameter and publish updates for offline inspection."""
import rclpy
from rcl_interfaces.srv import ListParameters
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tool_change_interfaces.msg import State


def main():
    rclpy.init()
    node = rclpy.create_node('srdf_publisher')
    key = 'robot_description_semantic'
    node.declare_parameter(key, '')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, key, qos)
    reader = node.create_client(ListParameters, 'tool_change_manager/list_parameters')
    last = None

    def update():
        nonlocal last
        value = node.get_parameter(key).value
        if last != value:
            publisher.publish(String(data=value))
            last = value

    def wake_executor():
        # Humble does not wake spin_until_future_complete for std::async alone.
        if reader.service_is_ready():
            reader.call_async(ListParameters.Request())

    startup = node.create_timer(0.2, wake_executor)

    def report(msg):
        startup.cancel()
        for tool in msg.tool_states:
            node.get_logger().info(f'FZI {tool.name} on {tool.parent}, active={tool.active}')

    node.create_subscription(State, 'tool_change_manager/state', report, qos)
    node.create_timer(0.1, update)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
