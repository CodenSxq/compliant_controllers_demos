"""Run after sourcing the built Humble workspace. No DDS or hardware required."""
import json
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

from compliant_controllers_msgs.msg import CartesianCommand
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import Range
from workspace_guard.cartesian_example import WorkspaceGuard
from workspace_guard.admission import WorkspaceAdmission


class AdmissionFixture(SimpleNamespace):
    fresh = WorkspaceGuard.fresh
    evaluate = WorkspaceGuard.evaluate
    evaluate_pose = WorkspaceGuard.evaluate_pose
    check_range = WorkspaceGuard.check_range

    def check_bounds(self, measured, target):
        WorkspaceAdmission.check_bounds(self, measured, target)


class AdmissionTest(unittest.TestCase):
    def setUp(self):
        self.box = json.loads((Path(__file__).parents[1]/'config/fixed_box.json').read_text())
        self.t = Time(seconds=10)
        tf = TransformStamped()
        tf.header.stamp = self.t.to_msg()
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = self.box['center_xyz_m']
        tf.transform.rotation.w = 1.
        self.g = AdmissionFixture(
            get_clock=lambda: SimpleNamespace(now=lambda: self.t),
            expected_side_m=.1, max_age=.1, clearance=.002, min_range=.05, frame='world', tcp='fr3_hand_tcp',
            use_range_sensor=True, range_frame='sensor', box=self.box,
            buffer=SimpleNamespace(lookup_transform=lambda *args: tf))
        self.r = Range()
        self.r.header.frame_id = 'sensor'
        self.r.header.stamp = self.t.to_msg()
        self.r.range = .2
        self.r.max_range = 1.
        self.g.latest_range = self.r, time.monotonic()
        self.cmd = CartesianCommand()
        self.cmd.header.frame_id = 'relative_pose_frame'
        self.cmd.header.stamp = self.t.to_msg()
        self.cmd.target_frame = self.g.tcp
        self.cmd.pose.orientation.w = 1.

    def allowed(self):
        return self.g.evaluate(self.cmd)[0]

    def test_relative_target(self):
        self.assertTrue(self.allowed())
        self.cmd.pose.position.x = .06
        self.assertFalse(self.allowed())

    def test_sensor(self):
        self.r.range = float('inf')
        self.assertFalse(self.allowed())
        self.r.range = .01
        self.assertFalse(self.allowed())
        self.r.range = .2
        self.r.header.frame_id = 'wrong'
        self.assertFalse(self.allowed())
        self.g.latest_range = None
        self.assertFalse(self.allowed())

    def test_stamps(self):
        self.cmd.header.stamp = Time(seconds=9).to_msg()
        self.assertFalse(self.allowed())
        self.cmd.header.stamp = self.t.to_msg()
        self.r.header.stamp = Time(seconds=11).to_msg()
        self.assertFalse(self.allowed())


if __name__ == '__main__':
    unittest.main()
