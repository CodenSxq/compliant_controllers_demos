"""ROS admission for timestamped tool positions."""
import json
import math
import time
from pathlib import Path

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Range
from tf2_ros import Buffer, TransformException, TransformListener

from workspace_guard.geometry import check_box


def xyz(point):
    return (point.x, point.y, point.z)


def quaternion(q):
    values = (q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values) or abs(math.hypot(*values) - 1) > 1e-4:
        raise ValueError('invalid pose quaternion')
    return values


def transform_point(transform, point):
    x, y, z, w = quaternion(transform.rotation)
    a, b, c = point
    u, v, s = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    tx, ty, tz = xyz(transform.translation)
    return (tx+a+w*u+y*s-z*v, ty+b+w*v+z*u-x*s, tz+c+w*s+x*v-y*u)


class WorkspaceAdmission(Node):
    """Check tool poses in a configured workspace using TF and optional Range."""

    def __init__(self, node_name, *, default_box_file="", expected_side_m=None):
        super().__init__(node_name)
        self.expected_side_m = expected_side_m
        param = self.startup_parameter
        self.box = json.loads(Path(param('box_file', str(default_box_file))).read_text())
        self.max_age = param('max_age_s', 0.1)
        self.clearance = param('clearance_m', 0.002)
        self.min_range = param('min_range_clearance_m', 0.05)
        self.range_frame = param('range_frame', '')
        if not all(math.isfinite(v) and v > 0 for v in (self.max_age, self.clearance, self.min_range)):
            raise ValueError('age and clearance parameters must be positive and finite')
        self.frame = self.box['reference_frame']
        self.tcp = self.box['tcp_frame']
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.use_range_sensor = param('use_range_sensor', False)
        self.latest_range = None
        self.range_sub = self.create_subscription(Range, param('range_topic', '~/range'),
                                                  self.receive_range, qos_profile_sensor_data) if self.use_range_sensor else None

    def startup_parameter(self, name, default):
        return self.declare_parameter(
            name, default, ParameterDescriptor(read_only=True)
        ).value

    def receive_range(self, msg):
        self.latest_range = (msg, time.monotonic())

    def fresh(self, stamp):
        t = Time.from_msg(stamp)
        age = (self.get_clock().now().nanoseconds-t.nanoseconds)/1e9
        if t.nanoseconds <= 0 or not 0 <= age <= self.max_age:
            raise ValueError('missing, stale or future timestamp')
        return t

    def evaluate_pose(self, header, target_frame, pose):
        """Return the admission decision for an adapter-supplied pose."""
        try:
            t = self.fresh(header.stamp)
            if target_frame != self.tcp or not header.frame_id:
                raise ValueError('command must identify the configured TCP and reference frame')
            quaternion(pose.orientation)
            target = xyz(pose.position)
            if header.frame_id != self.frame:
                tf = self.buffer.lookup_transform(self.frame, header.frame_id, t)
                target = transform_point(tf.transform, target)
            measured = self.buffer.lookup_transform(self.frame, self.tcp, Time())
            self.fresh(measured.header.stamp)
            self.check_bounds(xyz(measured.transform.translation), target)
            if not self.use_range_sensor:
                return True, 'TCP within configured workspace'
            self.check_range()
            return True, 'TCP position and Range checks passed'
        except (TransformException, ValueError, KeyError, TypeError, OverflowError) as exc:
            return False, str(exc)


    def check_bounds(self, measured, target):
        check_box(self.box, measured, target, self.clearance,
                  expected_side_m=self.expected_side_m)

    def check_range(self):
        if not self.latest_range:
            raise ValueError('no Range sample')
        sample, receipt = self.latest_range
        ts = self.fresh(sample.header.stamp)
        if time.monotonic()-receipt > self.max_age:
            raise ValueError('Range receipt stale')
        if not sample.header.frame_id or (self.range_frame and sample.header.frame_id != self.range_frame):
            raise ValueError('Range frame missing or unexpected')
        self.buffer.lookup_transform(self.frame, sample.header.frame_id, ts)
        if not all(map(math.isfinite, (sample.min_range, sample.range, sample.max_range))):
            raise ValueError('finite Range required')
        if not 0 <= sample.min_range < sample.max_range or not sample.min_range <= sample.range <= sample.max_range:
            raise ValueError('Range outside calibrated limits')
        if sample.range <= self.min_range:
            raise ValueError('proximity threshold reached')
