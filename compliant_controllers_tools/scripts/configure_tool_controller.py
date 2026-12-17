#!/usr/bin/env python3
"""Configure an impedance controller with a validated FZI snapshot."""

import argparse
import json
from pathlib import Path
import sys
from xml.etree import ElementTree

import rclpy
import yaml
from controller_manager import (
    configure_controller,
    list_controllers,
    load_controller,
    switch_controllers,
    unload_controller,
)
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter


def call(node, service, name, request):
    client = node.create_client(service, name)
    try:
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(f'{name} is unavailable')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'{name} did not respond')
        return future.result()
    finally:
        node.destroy_client(client)


def profile_parameters(path, name):
    if not path or not name:
        return {}
    document = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    profile = document.get(name, {}).get('ros__parameters')
    if not isinstance(profile, dict):
        raise ValueError(f'Profile {name!r} is missing from {path}')

    def flatten(values, prefix=''):
        for key, value in values.items():
            if isinstance(value, dict):
                yield from flatten(value, f'{prefix}{key}.')
            else:
                yield prefix + key, value

    return dict(flatten(profile))


def lump_tool_inertia(robot, parent, inertial):
    """Replace the mounted part masses with a single load at the flange."""
    flange = robot.find(f"link[@name='{parent}']")
    if flange.find('inertial') is not None or inertial.tag != 'inertial':
        raise ValueError(f'Expected a massless {parent} and one tool inertial element')
    flange.append(inertial)
    pending = ['tool_adapter']
    while pending:
        name = pending.pop()
        link = robot.find(f"link[@name='{name}']")
        for inertial in link.findall('inertial'):
            link.remove(inertial)
        pending.extend(
            joint.find('child').get('link') for joint in robot.findall(f"joint/parent[@link='{name}']/..")
        )
    return ElementTree.tostring(robot, encoding='unicode')


def configure(node, args):
    manager = args.manager
    target = manager.rsplit('/', 1)[0] + '/' + args.controller
    if args.model_file:
        model = args.model_file.read_text(encoding='utf-8')
    else:
        from compliant_controllers_tools.assembly import identity
        from compliant_controllers_tools.snapshot import fetch

        assembly, _, tcp = identity(args.robot, args.tools, args.compliance_frame or 'auto', args.control_frame)
        service = f'/{args.robot}/fzi/mounted_model/get_parameters'
        model = fetch(node, service, assembly, tcp, args.control_frame)
        args.compliance_frame = tcp
        node.get_logger().info(f'Validated {assembly} at {tcp} before controller load')
    robot = ElementTree.fromstring(model)
    links = {link.attrib['name'] for link in robot.findall('link')}
    for frame in (args.control_frame, args.compliance_frame):
        if frame and frame not in links:
            raise ValueError(f'{frame!r} is absent from the FZI model')
    if args.tool_inertial:
        model = lump_tool_inertia(robot, args.control_frame, ElementTree.parse(args.tool_inertial).getroot())

    parameters = profile_parameters(args.profile_file, args.profile)
    parameters.update(json.loads(args.overrides))
    parameters.update(robot_description=model, control_frame=args.control_frame)
    if args.friction_compensation:
        parameters['friction_compensation_enabled'] = args.friction_compensation.lower() == 'true'
    if args.controller == 'cartesian_impedance_controller':
        parameters['compliance_frame'] = args.compliance_frame
        if args.gravity:
            parameters['gravity_compensation_enabled'] = args.gravity == 'true'
    else:
        parameters.pop('dithering_enabled', None)

    controllers = list_controllers(node, manager, service_timeout=30).controller
    current = next((item for item in controllers if item.name == args.controller), None)
    if current and current.state == 'active':
        raise RuntimeError(f'Deactivate {args.controller} before changing its model')
    if current and not unload_controller(node, manager, args.controller).ok:
        raise RuntimeError(f'Could not unload {args.controller}')
    if not load_controller(node, manager, args.controller).ok:
        raise RuntimeError(f'Could not load {args.controller}')
    try:
        result = call(
            node,
            SetParametersAtomically,
            target + '/set_parameters_atomically',
            SetParametersAtomically.Request(
                parameters=[
                    Parameter(name, value=value).to_parameter_msg()
                    for name, value in parameters.items()
                ]
            ),
        ).result
        if not result.successful:
            raise RuntimeError(result.reason)
        if not configure_controller(node, manager, args.controller).ok:
            raise RuntimeError(f'Could not configure {args.controller}')
    except Exception:
        if not unload_controller(node, manager, args.controller).ok:
            node.get_logger().error(
                f'Could not unload {args.controller} after configuration failed'
            )
        raise

    node.get_logger().info(
        f'Configured {args.controller} inactive at {args.control_frame} '
        'with the current model from FZI'
    )
    if (
        args.activate
        and not switch_controllers(node, manager, [], [args.controller], True, True, 5.0).ok
    ):
        raise RuntimeError(f'Could not activate {args.controller}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manager', required=True)
    parser.add_argument('--gravity', choices=['true', 'false', ''], default='')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--model-file', type=Path)
    source.add_argument('--tools')
    parser.add_argument('--robot')
    parser.add_argument('--overrides', default='{}')
    parser.add_argument(
        '--controller',
        default='cartesian_impedance_controller',
        choices=['cartesian_impedance_controller', 'joint_impedance_controller'],
    )
    parser.add_argument('--control-frame', required=True)
    parser.add_argument('--compliance-frame', default='')
    parser.add_argument('--profile-file', default='')
    parser.add_argument('--profile', default='friction_compensation_sigmoid')
    parser.add_argument('--friction-compensation', choices=['true', 'false', ''], default='')
    parser.add_argument('--activate', action='store_true')
    parser.add_argument('--tool-inertial', type=Path)
    args, ros_args = parser.parse_known_args()
    if args.tools and not args.robot:
        parser.error('tools require a robot name')
    if args.tool_inertial and not args.tools:
        parser.error('--tool-inertial requires a mounted Tools snapshot')
    if ros_args and ros_args[0] != '--ros-args':
        parser.error(f'Unexpected arguments {ros_args}')
    rclpy.init(args=[])
    node = rclpy.create_node('configure_tool_controller')
    try:
        configure(node, args)
    except (OSError, RuntimeError, ValueError, ElementTree.ParseError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
