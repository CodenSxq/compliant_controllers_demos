"""Live DDS loopback test. Requires ROS_DOMAIN_ID=196 and ROS_LOCALHOST_ONLY=1."""
import os
import sys
from pathlib import Path
import tempfile
import time

import rclpy
from compliant_controllers_msgs.msg import CartesianCommand
from workspace_guard.cartesian_example import WorkspaceGuard
from workspace_guard.srv import CheckCommand
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "196" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Set ROS_DOMAIN_ID=196 and ROS_LOCALHOST_ONLY=1 for the mock test")

    sensor = "--sensor" in sys.argv
    rclpy.init(args=["--ros-args", "-p", "output_topic:=/mock/sink", "-p",
                     "input_topic:=/mock/proposed", "-p", "forwarding_enabled:=true",
                     "-p", "range_topic:=/mock/range", "-p", "range_frame:=mock_optical",
                     "-p", "max_age_s:=0.5"] + (["-p", "use_range_sensor:=true"] if sensor else []))
    guard = WorkspaceGuard()
    probe = Node("workspace_guard_test", use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(guard)
    executor.add_node(probe)
    tf = TransformBroadcaster(probe)
    static = StaticTransformBroadcaster(probe)

    def transform(child, xyz):
        value = TransformStamped()
        value.header.frame_id = "world"
        value.header.stamp = probe.get_clock().now().to_msg()
        value.child_frame_id = child
        value.transform.rotation.w = 1.
        value.transform.translation.x, value.transform.translation.y, value.transform.translation.z = xyz
        return value

    anchor = guard.box["center_xyz_m"]
    static.sendTransform(transform("mock_optical", [0., 0., 0.]))
    inputs = probe.create_publisher(CartesianCommand, "/mock/proposed", 1)
    ranges = probe.create_publisher(Range, "/mock/range", qos_profile_sensor_data)
    received = []
    subscription = probe.create_subscription(CartesianCommand, "/mock/sink", received.append, 1)
    check = probe.create_client(CheckCommand, "/fr3_workspace_guard/check_command")
    distance = 0.5

    def samples():
        tf.sendTransform(transform(guard.tcp, anchor))
        if not sensor:
            return
        r = Range()
        r.header.frame_id = "mock_optical"
        r.header.stamp = probe.get_clock().now().to_msg()
        r.min_range, r.max_range, r.range, r.field_of_view = 0.01, 1., distance, .1
        ranges.publish(r)

    def spin(seconds):
        end = time.monotonic() + seconds
        next_sample = 0.
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_sample:
                samples()
                next_sample = now + .025
            executor.spin_once(timeout_sec=.005)

    def command(offset=0., stale=False):
        msg = CartesianCommand()
        msg.header.frame_id = "world"
        msg.header.stamp = probe.get_clock().now().to_msg()
        if stale:
            msg.header.stamp.sec -= 2
        msg.target_frame = guard.tcp
        msg.pose.orientation.w = 1.
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = anchor
        msg.pose.position.x += offset
        msg.nj = 7
        msg.nullspace_position = [0.]*7
        msg.nullspace_stiffness = [0.]*7
        msg.nullspace_damping = [0.]*7
        msg.torques_ff = [0.]*7
        return msg

    def verify(msg, expected, label):
        request = CheckCommand.Request(command=msg)
        pending = check.call_async(request)
        executor.spin_until_future_complete(pending, timeout_sec=2.)
        result = pending.result()
        assert result is not None and result.safe == expected, (label, result)
        received.clear()
        inputs.publish(msg)
        spin(.15)
        assert received == ([msg] if expected else []), (label, len(received))
        print(label, result.safe, str(result.reason), flush=True)

    try:
        with tempfile.TemporaryDirectory(dir=os.getcwd()) as folder:
            guard.marker = Path(folder) / "mock_permission"
            guard.marker.touch()
            spin(1.)
            assert inputs.get_subscription_count() > 0 and probe.count_publishers("/mock/sink") > 0
            assert check.wait_for_service(timeout_sec=2.)
            verify(command(), True, "inside")
            verify(command(offset=.08), False, "outside")
            verify(command(stale=True), False, "stale command")
            distance = .025
            spin(.3)
            verify(command(), not sensor, "sensor mode" if sensor else "box only, no Range samples")
    finally:
        executor.shutdown()
        guard.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
