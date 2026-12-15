#!/usr/bin/env python3
"""Set a stationary Cartesian reference with translation damping only at the Hand TCP.

The controller must already use fr3_hand_tcp as its compliance point.
Without --send this only reads the current controller configuration.
"""
import argparse
import math
import sys
import time

import rclpy
from scipy.spatial.transform import Rotation
from compliant_controllers_msgs.msg import CartesianCommand
from compliant_controllers_msgs.srv import GetControllerState
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

TCP = 'fr3_hand_tcp'


def diagonal(x):
    return [x, 0.0, 0.0, 0.0, x, 0.0, 0.0, 0.0, x]


def command_for(state, kp, kr):
    if (
        not state.available
        or state.lifecycle_state_label != 'active'
        or (state.implementation != 'CartesianImpedanceImpl')
    ):
        raise ValueError('An active CartesianImpedanceImpl with a measured pose is required')
    if not state.age_valid or not 0 <= state.sample_age <= 0.1:
        raise ValueError('No fresh controller sample')
    pivot = state.compliance_frame if state.compliance_frame_enabled else state.control_frame
    if pivot != TCP:
        raise ValueError(
            f'Pivot is {pivot!r}. Configure compliance_frame:={TCP} at bringup. '
            'The command topic cannot change the pivot.'
        )
    if not state.reference_frame or not state.control_frame:
        raise ValueError('Missing controller frames')
    if not math.isfinite(kp) or kp <= 0 or not math.isfinite(kr) or kr < 0:
        raise ValueError('Expected positive translation and nonnegative rotation stiffness')
    pose = state.pose
    p, q = pose.position, pose.orientation
    if not all(math.isfinite(x) for x in (p.x, p.y, p.z)) or not math.isclose(
        math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=1e-5
    ):
        raise ValueError('Invalid measured pose')

    msg = CartesianCommand()
    msg.header.frame_id = state.reference_frame
    msg.target_frame = TCP
    if state.control_frame == TCP:
        msg.pose = pose
    else:
        # T_reference_TCP = T_reference_control * T_control_compliance.
        offset = state.control_to_compliance
        t, r = offset.translation, offset.rotation
        if not all(math.isfinite(x) for x in (t.x, t.y, t.z)) or not math.isclose(
            math.hypot(r.x, r.y, r.z, r.w), 1.0, abs_tol=1e-5
        ):
            raise ValueError('Invalid control-to-TCP transform')
        control = Rotation.from_quat([q.x, q.y, q.z, q.w])
        tcp = control * Rotation.from_quat([r.x, r.y, r.z, r.w])
        position = msg.pose.position
        position.x, position.y, position.z = (
            control.apply([t.x, t.y, t.z]) + [p.x, p.y, p.z]
        ).tolist()
        orientation = msg.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = tcp.as_quat().tolist()
    msg.stiffness_pos = diagonal(kp)
    msg.stiffness_ori = diagonal(kr)
    msg.damping_pos = diagonal(2 * math.sqrt(kp))
    msg.damping_ori = diagonal(2 * math.sqrt(kr))
    # Keep nullspace gains, re-anchor at the current posture. Twist, wrench
    # and feedforward terms remain zero.
    msg.nj = len(state.joint_state.position)
    msg.nullspace_position = state.joint_state.position
    msg.nullspace_stiffness = state.cartesian_command.nullspace_stiffness
    msg.nullspace_damping = state.cartesian_command.nullspace_damping
    return msg


def run(node, args):
    controller = 'cartesian_impedance_controller/'
    snapshots = node.create_client(GetControllerState, controller + 'get_controller_state')
    params = node.create_client(GetParameters, controller + 'get_parameters')

    def call(client, request):
        if not client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError(
                f'{client.srv_name} unavailable. Check namespace and ai_ws controller version.'
            )
        # DDS can discover a request endpoint before the response path.
        # Retry only the read-only queries. Never repeat the command.
        for _ in range(3):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            if future.done():
                return future.result()
            client.remove_pending_request(future)
        raise RuntimeError(f'Timed out on {client.srv_name}')

    values = call(params, GetParameters.Request(names=['init_k_pos', 'init_k_ori'])).values
    initial_p, initial_r = map(parameter_value_to_python, values)
    kp, kr = (initial_p, initial_r) if args.reset else (args.stiffness, 0.0)
    if args.send:
        pub = node.create_publisher(CartesianCommand, 'cartesian_command', 1)
        deadline = time.monotonic() + 8
        while not pub.get_subscription_count():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'No subscriber on {pub.topic_name}')
            rclpy.spin_once(node, timeout_sec=0.05)

    before = call(snapshots, GetControllerState.Request())
    msg = command_for(before, kp, kr)
    print(
        f'Control: {before.control_frame}, target: {msg.target_frame}, '
        f'Kpos={kp:g}, Kori={kr:g}, Dpos={msg.damping_pos[0]:g}, Dori={msg.damping_ori[0]:g}'
    )
    if not args.send:
        print('Preview only. No command sent.')
        return
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)
    print(f'Published once to {pub.topic_name}. Gains persist until changed.')
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        after = call(snapshots, GetControllerState.Request())
        applied = after.cartesian_command
        if (
            after.available
            and after.sequence > before.sequence
            and after.lifecycle_state_label == 'active'
            and all(
                list(getattr(applied, k)) == list(getattr(msg, k))
                for k in ('stiffness_pos', 'stiffness_ori', 'damping_pos', 'damping_ori')
            )
        ):
            print('Confirmed gains in controller step inputs.')
            return
    raise RuntimeError('Command sent, but updated gains were not confirmed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='/fr3')
    parser.add_argument('--send', action='store_true', help='Publish one command')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        '--stiffness', type=float, default=1000.0, help='Isotropic position stiffness in N/m'
    )
    mode.add_argument(
        '--reset', action='store_true', help='Use configured initial gains at the current pose'
    )
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('tcp_pivot', namespace=args.namespace)
    try:
        run(node, args)
    except (RuntimeError, ValueError, TypeError) as exc:
        sys.exit(str(exc))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
