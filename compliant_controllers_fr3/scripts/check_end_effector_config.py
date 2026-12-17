#!/usr/bin/env python3
"""Compare a Franka Desk profile or a FrankaRobotState sample with a tool URDF."""

import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def numbers(values):
    result = np.asarray(values, dtype=float)
    if not np.isfinite(result).all():
        raise ValueError('Expected finite numeric values')
    return result


def xyz(mapping):
    return numbers([mapping[k] for k in 'xyz'])


def tensor(values, keys):
    xx, xy, xz, yy, yz, zz = numbers([values[k] for k in keys.split()])
    return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])


def profile_config(data):
    tcp, body = data['tcp'], data['inertial']
    angles = numbers([tcp['rotation'][k] for k in ('roll', 'pitch', 'yaw')])
    return (
        xyz(tcp['translation']),
        Rotation.from_euler('xyz', angles),
        float(body['mass']),
        xyz(body['centerOfMass']),
        tensor(body['inertia'], 'x11 x12 x13 x22 x23 x33'),
    )


def state_config(msg):
    pose = msg.f_t_ee.pose
    q = pose.orientation
    body = msg.inertia_ee.inertia
    return (
        numbers([pose.position.x, pose.position.y, pose.position.z]),
        Rotation.from_quat(numbers([q.x, q.y, q.z, q.w])),
        body.m,
        numbers([body.com.x, body.com.y, body.com.z]),
        numbers(
            [
                [body.ixx, body.ixy, body.ixz],
                [body.ixy, body.iyy, body.iyz],
                [body.ixz, body.iyz, body.izz],
            ]
        ),
    )


def origin(element):
    tag = element.find('origin')
    attrs = tag.attrib if tag is not None else {}
    transform = np.eye(4)
    for key in ('xyz', 'rpy'):
        values = numbers(attrs.get(key, '0 0 0').split())
        if values.shape != (3,):
            raise ValueError(f'Invalid origin {key}')
        if key == 'xyz':
            transform[:3, 3] = values
        else:
            transform[:3, :3] = Rotation.from_euler('xyz', values).as_matrix()
    return transform


def tool_model(xml, flange, tcp):
    """Accumulate all branches below the flange at zero tool joint displacement."""
    root = ET.fromstring(xml)
    links = {link.attrib['name']: link for link in root.findall('link')}
    if flange not in links or len(links) != len(root.findall('link')):
        raise ValueError(f'Missing flange {flange} or duplicate URDF links')
    children = defaultdict(list)
    parents = set()
    for joint in root.findall('joint'):
        parent = joint.find('parent').attrib['link']
        child = joint.find('child').attrib['link']
        if parent not in links or child not in links or child in parents:
            raise ValueError(f'Invalid joint {parent} -> {child}')
        parents.add(child)
        children[parent].append((child, joint))

    bodies, missing, movable = [], [], []
    transforms = {}
    pending = [(flange, np.eye(4), True)]
    while pending:
        name, transform, fixed = pending.pop()
        if name in transforms:
            raise ValueError(f'URDF cycle at {name}')
        transforms[name] = transform
        if name == tcp and not fixed:
            raise ValueError(f'{tcp} is not rigidly attached to {flange}')
        for child, joint in children[name]:
            rigid = joint.attrib['type'] == 'fixed'
            if not rigid:
                movable.append(joint.attrib['name'])
            pending.append((child, transform @ origin(joint), fixed and rigid))
        if name == flange:
            continue
        link = links[name]
        body = link.find('inertial')
        if body is None:
            if link.find('visual') is not None or link.find('collision') is not None:
                missing.append(name)
            continue
        mass = float(body.find('mass').attrib['value'])
        if not np.isfinite(mass) or mass < 0:
            raise ValueError(f'Invalid mass on {name}')
        if mass == 0:
            missing.append(name)
            continue
        pose = transform @ origin(body)
        rotation = pose[:3, :3]
        inertia = tensor(body.find('inertia').attrib, 'ixx ixy ixz iyy iyz izz')
        bodies.append((mass, pose[:3, 3], rotation @ inertia @ rotation.T))

    if tcp not in transforms:
        raise ValueError(f'{tcp} is not a descendant of {flange}')
    pose = transforms[tcp]
    mass = sum(m for m, _, _ in bodies)
    com = inertia = None
    if mass:
        com = sum(m * p for m, p, _ in bodies) / mass
        inertia = np.zeros((3, 3))
        for m, p, moment in bodies:
            d = p - com
            inertia += moment + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return (
        (pose[:3, 3], Rotation.from_matrix(pose[:3, :3]), mass, com, inertia),
        sorted(missing),
        sorted(movable),
    )


def compare(config, xml, flange, tcp, limits):
    model, missing, movable = tool_model(xml, flange, tcp)
    if not np.isfinite(config[2]) or config[2] < 0:
        raise ValueError('Invalid configured mass')
    incomplete = bool(missing or not model[2])
    checks = {}
    for index, (name, scale) in enumerate(
        [
            ('translation_mm', 1000),
            ('rotation_deg', 1),
            ('mass_kg', 1),
            ('com_mm', 1000),
            ('inertia_kg_m2', 1),
        ]
    ):
        a, b = config[index], model[index]
        if index == 1:
            error = np.degrees((a.inv() * b).magnitude())
            a, b = a.as_matrix(), b.as_matrix()
        elif b is None:
            error = None
        else:
            diff = (a - b) * scale
            error = np.max(np.abs(diff)) if index == 4 else np.linalg.norm(diff)
        if index >= 2 and incomplete:
            status = 'incomplete'
        else:
            status = 'match' if error <= limits[index] + 1e-12 else 'mismatch'
        checks[name] = dict(
            configured=np.asarray(a * scale).tolist(),
            urdf=None if b is None else np.asarray(b * scale).tolist(),
            error=error,
            tolerance=limits[index],
            status=status,
        )
    return dict(
        flange=flange, tcp=tcp, missing_inertials=missing, joints_at_zero=movable, checks=checks
    )


def read_ros(args):
    import rclpy
    from rcl_interfaces.srv import GetParameters, ListParameters
    from rclpy.parameter import parameter_value_to_python
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init(args=[])
    node = rclpy.create_node(
        'check_end_effector_config', start_parameter_services=False, enable_rosout=False
    )
    params, samples = {}, []
    try:
        if args.model_node:

            def query(service, suffix, request):
                client = node.create_client(service, args.model_node.rstrip('/') + suffix)
                if not client.wait_for_service(timeout_sec=5):
                    raise ValueError(f'No parameter service at {args.model_node}')
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                if not future.done():
                    raise ValueError('Model query timed out')
                return future.result()

            declared = query(
                ListParameters, '/list_parameters', ListParameters.Request()
            ).result.names
            names = [
                name
                for name in ('robot_description', 'active_tcp', 'control_frame', 'assembly')
                if name in declared
            ]
            response = query(GetParameters, '/get_parameters', GetParameters.Request(names=names))
            params = dict(zip(names, map(parameter_value_to_python, response.values)))
        if args.state_topic:
            from franka_msgs.msg import FrankaRobotState

            node.create_subscription(
                FrankaRobotState, args.state_topic, samples.append, qos_profile_sensor_data
            )
            end = time.monotonic() + 5
            while not samples and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=max(0, end - time.monotonic()))
            if not samples:
                raise ValueError(f'No FrankaRobotState on {args.state_topic}')
        return params, samples[0] if samples else None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--profile', type=Path, help='Franka Desk end-effector profile JSON')
    source.add_argument('--state-topic', help='Read one franka_msgs/msg/FrankaRobotState')
    model = parser.add_mutually_exclusive_group(required=True)
    model.add_argument('--urdf', type=Path, help='Expanded robot description')
    model.add_argument('--model-node', help='End effector manager or controller node')
    parser.add_argument('--flange', default='fr3_link8')
    parser.add_argument('--tcp', help='Override active_tcp or control_frame')
    parser.add_argument('--json', action='store_true')
    parser.add_argument(
        '--tolerances',
        type=float,
        nargs=5,
        default=[0.1, 0.1, 0.001, 0.1, 1e-5],
        metavar=('MM', 'DEG', 'KG', 'COM_MM', 'KG_M2'),
    )
    args = parser.parse_args()
    if not np.isfinite(args.tolerances).all() or min(args.tolerances) < 0:
        parser.error('Tolerances must be nonnegative')
    params, sample = read_ros(args) if args.model_node or args.state_topic else ({}, None)
    xml = args.urdf.read_text() if args.urdf else params.get('robot_description')
    selected = params.get('active_tcp') or params.get('control_frame')
    tcp = args.tcp or selected
    if not xml or not tcp:
        parser.error(
            'Provide an expanded robot_description and specify --tcp if no TCP is selected'
        )
    if args.profile:
        data = json.loads(args.profile.read_text())
        source_name = 'Desk profile ' + data.get('name', args.profile.name)
        config = profile_config(data)
    else:
        source_name = 'FrankaRobotState ' + args.state_topic
        config = state_config(sample)
    report = compare(config, xml, args.flange, tcp, args.tolerances)
    report.update(source=source_name, selected_frame=selected, assembly=params.get('assembly'))
    if sample is not None:
        report.update(
            sample_stamp_ns=sample.header.stamp.sec * 10**9 + sample.header.stamp.nanosec,
            external_load_kg=sample.inertia_load.inertia.m,
            total_mass_kg=sample.inertia_total.inertia.m,
        )
    if args.json:
        print(json.dumps(report, indent=2, allow_nan=False))
    else:
        print(f'{source_name} | {args.flange} -> {tcp}')
        if sample is not None:
            print(
                f"External load excluded: {report['external_load_kg']} kg "
                f"(total {report['total_mass_kg']} kg)"
            )
        if selected and selected != tcp:
            print(f'Model selection overridden: {selected}')
        if report['joints_at_zero']:
            print('Tool joints evaluated at zero:', ', '.join(report['joints_at_zero']))
        if report['missing_inertials']:
            print('Partial URDF totals. Missing inertials:', ', '.join(report['missing_inertials']))
        for name, item in report['checks'].items():
            delta = item['error']
            print(
                f"{name} {item['status']}  error={delta:.6g}"
                if delta is not None
                else f'{name} unavailable'
            )
            for key in ('configured', 'urdf'):
                if item[key] is not None:
                    print(f"  {key}: {np.round(item[key], 8)}")
    statuses = {item['status'] for item in report['checks'].values()}
    return 1 if 'mismatch' in statuses else 3 if 'incomplete' in statuses else 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (
        OSError,
        ValueError,
        TypeError,
        AttributeError,
        ImportError,
        KeyError,
        RuntimeError,
        ET.ParseError,
    ) as exc:
        print(f'Configuration check failed: {exc}', file=sys.stderr)
        sys.exit(2)
