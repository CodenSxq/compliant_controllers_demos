"""Exercise FZI SetTool with the actual FR3 demo Xacros, without drivers or commands."""

from contextlib import ExitStack, contextmanager
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from rcl_interfaces.srv import ListParameters
from tf2_msgs.msg import TFMessage
from tool_change_interfaces.msg import State, ToolLibrary
from tool_change_interfaces.srv import SetTool
import xacro
import yaml
from fr3_demos.models import catalog

DEMOS = Path(__file__).resolve().parents[2]
FLANGE = 'fr3_link8'
HAND = 'fr3_hand_tcp'
CAM = 'd405_preview_optical_frame'
FT = 'ft_sensor'
RQ = 'robotiq_85_base_link'
HEX = ['onrobot_tool_mount_link', 'onrobot_fts_link']
CASES = {
    'kwr75b': [FT],
    'hand': [HAND],
    'kwr75b,hand': [HAND, FT],
    'hand,d405': [HAND, CAM],
    'kwr75b,hand,d405': [HAND, FT, CAM],
    'onrobot': HEX,
    'robotiq': [RQ],
    'onrobot,robotiq': [RQ, *HEX, 'franka_desk_ee_tcp'],
}
FIXED = {
    'onrobot': 'fr3_onrobot_ft',
    'robotiq': 'fr3_robotiq_2f_85',
    'onrobot,robotiq': 'fr3_onrobot_ft_robotiq_2f_85',
}


def render(stack):
    package = stack.replace(',', '_') if stack in FIXED else 'kwr75b_d405'
    filename = FIXED.get(stack, 'fr3_tool_stack') + '.urdf.xacro'
    path = DEMOS / ('fr3_' + package) / 'urdf' / filename
    xml = xacro.process_file(
        str(path),
        mappings=dict(tool_stack=stack, ros2_control='false', include_ros2_control='false'),
    ).toxml()
    return ET.fromstring(xml)


def pose(model, tip):
    tree = {j.find('child').get('link'): j for j in model.findall('joint')}
    result = np.eye(4)
    while tip != FLANGE:
        joint = tree[tip]
        assert joint.get('type') == 'fixed', tip
        origin = joint.find('origin')
        if origin is not None:
            transform = np.eye(4)
            transform[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            angles = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
            transform[:3, :3] = Rotation.from_euler('xyz', angles).as_matrix()
            result = transform @ result
        tip = joint.find('parent').get('link')
    return result


def tf_pose(edges, tip):
    result = np.eye(4)
    while tip != FLANGE:
        edge = edges[tip]
        t, q = edge.transform.translation, edge.transform.rotation
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        transform[:3, 3] = [t.x, t.y, t.z]
        result = transform @ result
        tip = edge.header.frame_id
    return result


@contextmanager
def process(package, ns, config, out):
    exe = Path(get_package_prefix(package)) / 'lib' / package / package
    with (out / (package + '.log')).open('w') as log:
        child = subprocess.Popen(
            [
                str(exe),
                '--ros-args',
                '-r',
                '__ns:=' + ns,
                '-r',
                '/tf_static:=tf_static',
                '-r',
                '/tf:=tf',
                '--params-file',
                str(config),
            ],
            cwd=out,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            yield child
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


def exercise(out):
    robot, semantic, params = catalog()
    reference = {}
    for stack, tips in CASES.items():
        name = stack.replace(',', '_')
        demo = render(stack)
        reference[name] = {name + '__' + tip: pose(demo, tip) for tip in tips}
    ns = '/fzi_fr3_' + str(os.getpid())
    config = out / 'catalog.yaml'
    config.write_text(
        yaml.safe_dump(
            {
                ns
                + '/robot_state_publisher': {
                    'ros__parameters': {'robot_description': ET.tostring(robot, encoding='unicode')}
                },
                ns + '/tool_change_manager': {'ros__parameters': params},
            }
        )
    )
    node = rclpy.create_node('srdf_publisher', namespace=ns)
    key = 'robot_description_semantic'
    node.declare_parameter(key, ET.tostring(semantic, encoding='unicode'))
    latest = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    manager = 'tool_change_manager/'
    for topic, kind in [
        ('robot_description', String),
        ('tf_static', TFMessage),
        (manager + 'state', State),
        (manager + 'tool_library', ToolLibrary),
    ]:
        node.create_subscription(kind, topic, lambda msg, t=topic: latest.update({t: msg}), qos)
    client = node.create_client(SetTool, manager + 'set_tool')
    with ExitStack() as stack:
        stack.callback(node.destroy_node)
        children = [
            stack.enter_context(process(pkg, ns, config, out))
            for pkg in ('robot_state_publisher', 'tool_change_manager')
        ]

        def wait(predicate, label):
            deadline = time.monotonic() + 15
            while not predicate():
                for child in children:
                    if child.poll() is not None:
                        raise RuntimeError(f'{child.args[0]} exited, inspect logs in {out}')
                if time.monotonic() >= deadline:
                    raise TimeoutError(f'{label}, received {list(latest)}')
                rclpy.spin_once(node, timeout_sec=0.1)

        def change(name, parent, expected=True):
            future = client.call_async(SetTool.Request(tool_name=name, parent_link=parent))
            wait(future.done, (name, parent))
            response = future.result()
            assert response.success == expected, response.message

        def verify(active):
            def matches():
                states = {s.name: s for s in latest[manager + 'state'].tool_states}
                if set(states) != set(reference):
                    return False
                model = ET.fromstring(latest['robot_description'].data)
                parents = {
                    j.find('child').get('link'): j.find('parent').get('link')
                    for j in model.findall('joint')
                }
                edges = {t.child_frame_id: t for t in latest['tf_static'].transforms}
                for name, state in states.items():
                    parent = FLANGE if name == active else name + '_dock'
                    if (
                        state.active != (name == active)
                        or state.parent != parent
                        or parents.get(params[name]['root_link']) != parent
                    ):
                        return False
                    root = params[name]['root_link']
                    if root not in edges or edges[root].header.frame_id != parent:
                        return False
                    if state.active:
                        assert state.active_parent_group == 'arm'
                return True

            wait(matches, f'attachment {active}')
            srdf = ET.fromstring(node.get_parameter(key).value)
            tips = {c.get('tip_link') for c in srdf.findall('group/chain')}
            assert tips == {FLANGE, *reference.get(active, {})}, tips
            groups = {e.get('group') for e in srdf.findall('end_effector')}
            assert groups == ({active + '_group'} if active else set()), groups
            model = ET.fromstring(latest['robot_description'].data)
            edges = {t.child_frame_id: t for t in latest['tf_static'].transforms}
            offsets = {}
            for tip, expected in reference.get(active, {}).items():
                actual = pose(model, tip)
                np.testing.assert_allclose(tf_pose(edges, tip), actual, atol=1e-8, rtol=0)
                np.testing.assert_allclose(actual[:3, 3], expected[:3, 3], atol=1e-5, rtol=0)
                np.testing.assert_allclose(actual[:3, :3], expected[:3, :3], atol=2e-5, rtol=0)
                offsets[tip.split('__', 1)[1]] = (1000 * actual[:3, 3]).round(3).tolist()
            if active:
                print('PASS', active, 'TCP positions (mm)', offsets)
            for ext, root in [('urdf', model), ('srdf', srdf)]:
                ET.ElementTree(root).write(out / f'{active or "bare"}.{ext}')

        # FZI waits for std::async futures in spin_until_future_complete.
        # A parameter read gives Humble's executor a wakeup while starting.
        reader = node.create_client(ListParameters, manager + 'list_parameters')

        def probe():
            if reader.service_is_ready():
                reader.call_async(ListParameters.Request())

        timer = node.create_timer(0.2, probe)
        wait(lambda: len(latest) == 4 and client.service_is_ready(), 'FZI startup')
        timer.cancel()
        library = latest[manager + 'tool_library'].tools
        assert {tool.name for tool in library} == set(reference)
        verify(None)
        print('PASS bare FR3 and tool library')
        for name in reference:
            change(name, FLANGE)
            verify(name)
            if name == 'kwr75b':
                change('hand', 'kwr75b__ft_sensor', False)
                verify(name)
                print('PASS rejected Hand on the active managed Kunwei link')
            change(name, name + '_dock')
            verify(None)
        for tool, link in [('unknown', FLANGE), ('hand', 'missing_link')]:
            change(tool, link, False)
            verify(None)
            print('PASS rejected', tool, '->', link)
        print('PASS all attach/detach cycles, SRDF groups, URDF and TF poses, and negative cases')


if __name__ == '__main__':
    if (
        not __debug__
        or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
        or os.environ.get('ROS_DOMAIN_ID') != '193'
    ):
        raise SystemExit('Use domain 193 on localhost with Python assertions enabled')
    rclpy.init(args=[])
    try:
        exercise(Path(sys.argv[1]))
    finally:
        rclpy.shutdown()
