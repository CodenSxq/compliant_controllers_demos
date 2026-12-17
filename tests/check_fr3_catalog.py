"""Exercise FZI SetTool with the actual FR3 demo Xacros, without drivers or commands."""

from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tool_change_interfaces.msg import State, ToolLibrary
from tool_change_interfaces.srv import SetTool
import xacro
from fr3_frames import FLANGE, pose

URDF = Path(get_package_share_directory('compliant_controllers_fr3')) / "urdf"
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
    filename = FIXED.get(stack, 'fr3_tool_stack') + '.urdf.xacro'
    path = URDF / filename
    xml = xacro.process_file(
        str(path),
        mappings=dict(tool_stack=stack, ros2_control='false', include_ros2_control='false'),
    ).toxml()
    return ET.fromstring(xml)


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
def launch_catalog(out):
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'catalog.log').open('w') as log:
        child = subprocess.Popen(
            ['ros2', 'launch', 'compliant_controllers_fr3', 'catalog.launch.xml'],
            start_new_session=True, stdout=log, stderr=subprocess.STDOUT,
        )
        try:
            yield child
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=9)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()


def exercise(out):
    reference = {}
    for stack, tips in CASES.items():
        name = stack.replace(',', '_')
        demo = render(stack)
        reference[name] = {name + '__' + tip: pose(demo, tip) for tip in tips}
    node = rclpy.create_node('check_catalog', namespace='/fr3/catalog')
    try:
        check_attachments(node, reference, out)
    finally:
        node.destroy_node()


def check_attachments(node, reference, out):
    key = 'robot_description_semantic'
    latest = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    manager = 'tool_change_manager/'
    for topic, kind in [
        ('robot_description', String),
        (key, String),
        ('tf_static', TFMessage),
        (manager + 'state', State),
        (manager + 'tool_library', ToolLibrary),
    ]:
        node.create_subscription(kind, topic, lambda msg, t=topic: latest.update({t: msg}), qos)
    client = node.create_client(SetTool, manager + 'set_tool')
    with launch_catalog(out) as child:
        def wait(predicate, label):
            deadline = time.monotonic() + 15
            while not predicate():
                if child.poll() is not None:
                    raise RuntimeError(f'Catalog exited, inspect logs in {out}')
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
                        or parents.get(roots[name]) != parent
                    ):
                        return False
                    root = roots[name]
                    if root not in edges or edges[root].header.frame_id != parent:
                        return False
                    if state.active:
                        assert state.active_parent_group == 'arm'
                srdf = ET.fromstring(latest[key].data)
                tips = {c.get('tip_link') for c in srdf.findall('group/chain')}
                groups = {e.get('group') for e in srdf.findall('end_effector')}
                return tips == {FLANGE, *reference.get(active, {})} and groups == (
                    {active + '_group'} if active else set()
                )

            wait(matches, f'attachment {active}')
            model = ET.fromstring(latest['robot_description'].data)
            edges = {t.child_frame_id: t for t in latest['tf_static'].transforms}
            for tip, expected in reference.get(active, {}).items():
                actual = pose(model, tip)
                np.testing.assert_allclose(tf_pose(edges, tip), actual, atol=1e-8, rtol=0)
                np.testing.assert_allclose(actual[:3, 3], expected[:3, 3], atol=1e-5, rtol=0)
                np.testing.assert_allclose(actual[:3, :3], expected[:3, :3], atol=2e-5, rtol=0)
            if active:
                print('PASS', active, 'attached with matching TF and TCP')

        wait(lambda: len(latest) == 5 and client.service_is_ready(), 'FZI startup')
        roots = {tool.name: tool.root_link for tool in latest[manager + 'tool_library'].tools}
        assert set(roots) == set(reference)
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
