#!/usr/bin/env python3
"""Publish a spawn-only FR3 description and map Fortress RGB-D images to ROS frames."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from compliant_controllers_gz.fr3_preview import FOCAL, OPTICAL, preview_model
from compliant_controllers_tools.sim_tools import read_tools


def bridge_image(node, source, channel, suffix):
    base = '/camera/d405/' + channel
    image = node.create_publisher(Image, base + '/' + suffix, 2)
    calibration = node.create_publisher(CameraInfo, base + '/camera_info', 2)

    def relay(msg):
        # Fortress can use a scoped entity name in the header. Use the existing TF.
        msg.header.frame_id = OPTICAL
        info = CameraInfo(header=msg.header, width=msg.width, height=msg.height)
        f, x, y = FOCAL, (msg.width - 1) / 2, (msg.height - 1) / 2
        info.distortion_model, info.d = 'plumb_bob', [0.] * 5
        info.k = [f, 0., x, 0., f, y, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [f, 0., x, 0., 0., f, y, 0., 0., 0., 1., 0.]
        calibration.publish(info)
        image.publish(msg)

    node.create_subscription(Image, '/fr3/d405/' + source, relay, qos_profile_sensor_data)


def main():
    tools = read_tools()
    rclpy.init()
    node = rclpy.create_node('fr3_gazebo_preview')
    try:
        arm = node.declare_parameter('arm_xml', '').value
        model = preview_model(arm, tools)
        publisher = node.create_publisher(
            String, '/fr3/gazebo_description',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        publisher.publish(String(data=model))
        bridge_image(node, 'image', 'color', 'image_raw')
        bridge_image(node, 'depth_image', 'depth', 'image_rect_raw')
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
