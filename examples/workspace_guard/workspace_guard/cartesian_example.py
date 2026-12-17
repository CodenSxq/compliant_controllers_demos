"""CartesianCommand service and opt-in relay for the FR3 example."""
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from compliant_controllers_msgs.msg import CartesianCommand
from rclpy.time import Time
from workspace_guard.admission import WorkspaceAdmission

from workspace_guard.srv import CheckCommand


class WorkspaceGuard(WorkspaceAdmission):
    def __init__(self):
        share = Path(get_package_share_directory('workspace_guard'))
        super().__init__('fr3_workspace_guard',
                         default_box_file=share / 'config/fixed_box.json',
                         expected_side_m=0.1)
        param = self.startup_parameter
        self.last_forwarded_ns = 0
        self.marker = Path.home() / 'OK_10cm3'
        output = self.resolve_topic_name(param('output_topic', '/fr3/cartesian_command'))
        input_name = self.resolve_topic_name(param('input_topic', '~/proposed_command'))
        if output == input_name:
            raise ValueError('relay input and output resolve to the same topic')
        self.output = None
        if param('forwarding_enabled', False):
            self.output = self.create_publisher(CartesianCommand, output, 1)
        self.input = self.create_subscription(CartesianCommand, input_name, self.forward, 1)
        self.service = self.create_service(CheckCommand, '~/check_command', self.check)

    def evaluate(self, command):
        return self.evaluate_pose(command.header, command.target_frame, command.pose)

    def check_bounds(self, measured, target):
        if self.frame != 'world' or self.tcp != 'fr3_hand_tcp':
            raise ValueError('Unexpected workspace frames')
        super().check_bounds(measured, target)

    def check(self, request, response):
        response.safe, response.reason = self.evaluate(request.command)
        return response

    def forward(self, cmd):
        if self.output is None:
            return
        safe, reason = self.evaluate(cmd)
        if not safe:
            self.get_logger().warning(reason, throttle_duration_sec=1.)
            return
        if not self.marker.is_file():
            self.get_logger().warning('Enable marker missing', throttle_duration_sec=1.)
            return
        stamp_ns = Time.from_msg(cmd.header.stamp).nanoseconds
        if stamp_ns <= self.last_forwarded_ns:
            return
        self.output.publish(cmd)
        self.last_forwarded_ns = stamp_ns


def main(args=None):
    rclpy.init(args=args)
    node = WorkspaceGuard()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
