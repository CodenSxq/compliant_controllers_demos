#!/usr/bin/env python3
"""Configure an FR3 impedance controller with a validated FZI snapshot."""

import argparse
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
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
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


def configure(node, args):
    manager = '/fr3/controller_manager'
    target = f'/fr3/{args.controller}'
    names = ['robot_description']
    if args.assembly:
        names += ['assembly', 'active_tcp']
    values = call(
        node,
        GetParameters,
        args.model_node.rstrip('/') + '/get_parameters',
        GetParameters.Request(names=names),
    ).values
    if len(values) != len(names):
        raise ValueError('Missing mounted model parameters')
    if args.assembly and (values[1].string_value, values[2].string_value) != (
        args.assembly,
        args.compliance_frame,
    ):
        raise ValueError('Mounted assembly or TCP differs from the requested configuration')
    model = values[0].string_value
    robot = ElementTree.fromstring(model)
    links = {link.attrib['name'] for link in robot.findall('link')}
    for frame in (args.control_frame, args.compliance_frame):
        if frame and frame not in links:
            raise ValueError(f'{frame!r} is absent from the tool model at {args.model_node}')

    parameters = profile_parameters(args.profile_file, args.profile)
    parameters.update(robot_description=model, control_frame=args.control_frame)
    if args.friction_compensation:
        parameters['friction_compensation_enabled'] = args.friction_compensation.lower() == 'true'
    if args.controller == 'cartesian_impedance_controller':
        parameters.update(
            gravity_compensation_enabled=False, compliance_frame=args.compliance_frame
        )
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
        f'with the current model from {args.model_node}'
    )
    if (
        args.activate
        and not switch_controllers(node, manager, [], [args.controller], True, True, 5.0).ok
    ):
        raise RuntimeError(f'Could not activate {args.controller}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assembly', default='')
    parser.add_argument('--model-node', default='/fr3/fzi/mounted_model')
    parser.add_argument(
        '--controller',
        default='cartesian_impedance_controller',
        choices=['cartesian_impedance_controller', 'joint_impedance_controller'],
    )
    parser.add_argument('--control-frame', default='fr3_link8')
    parser.add_argument('--compliance-frame', default='')
    parser.add_argument('--profile-file', default='')
    parser.add_argument('--profile', default='friction_compensation_sigmoid')
    parser.add_argument('--friction-compensation', choices=['true', 'false', ''], default='')
    parser.add_argument('--activate', action='store_true')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('configure_tool_controller')
    try:
        configure(node, args)
    except (RuntimeError, ValueError, ElementTree.ParseError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
