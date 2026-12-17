#!/usr/bin/env python3
"""Model the FR3 Hand's gravity and inertial reaction at the KWR measurement face."""

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener

from compliant_controllers_tools.sim_tools import reaction, wrist_load


class Wrist(Node):
    def __init__(self):
        super().__init__('sim_wrist')
        self.load = wrist_load(self.declare_parameter('tool_xml', '').value)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(WrenchStamped, 'wrench', 10)
        self.wrist = self.create_publisher(WrenchStamped, '/ft_sensor/wrench', 10)
        self.tip = self.create_publisher(WrenchStamped, '/ft_sensor/wrench_tcp', 10)
        self.create_subscription(WrenchStamped, 'wrench_tcp', self.tip.publish, 10)
        self.previous = None
        self.create_timer(0.01, self.sample)

    def sample(self):
        try:
            pose = self.buffer.lookup_transform('fr3_link0', 'ft_sensor', Time())
        except TransformException:
            return
        stamp = Time.from_msg(pose.header.stamp).nanoseconds
        p, q = pose.transform.translation, pose.transform.rotation
        rot = Rotation.from_quat([q.x, q.y, q.z, q.w])
        center = np.array([p.x, p.y, p.z]) + rot.apply(self.load[1])
        dt = (stamp - self.previous[0]) * 1e-9 if self.previous else 0.
        if self.previous and 0 <= dt < .005:
            return  # No fresh TF sample yet.
        if 0 < dt < .25:
            _, last_center, last_rot = self.previous
            # Differentiate in base axes. Filter velocity and acceleration to limit TF jitter.
            measured = np.r_[center - last_center, (rot * last_rot.inv()).as_rotvec()] / dt
            if self.velocity is not None:
                delta = (measured - self.velocity) * dt / (.03 + dt)
                self.velocity += delta
                self.acceleration += (delta / dt - self.acceleration) * dt / (.03 + dt)
            else:
                self.velocity = measured
        else:
            self.velocity = None
            self.acceleration = np.zeros(6)
        self.previous = stamp, center, rot
        angular = self.velocity[3:] if self.velocity is not None else np.zeros(3)
        force, torque = reaction(self.load, rot.as_matrix(), self.acceleration[:3],
                                 rot.inv().apply(angular), rot.inv().apply(self.acceleration[3:]))
        msg = WrenchStamped()
        msg.header.stamp = pose.header.stamp
        msg.header.frame_id = 'ft_sensor'
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, force)
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, torque)
        self.publisher.publish(msg)
        self.wrist.publish(msg)


def main():
    rclpy.init()
    node = Wrist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
