"""Read the running mock stack from the controller container."""
import os
import time

from compliant_controllers_msgs.srv import GetControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.qos import qos_profile_sensor_data
import rclpy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

if not __debug__ or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('Requires localhost-only mock Compose services and assertions')

rclpy.init()
node = rclpy.create_node('verify_split')
arm = node.create_client(
    GetControllerState, '/fr3/cartesian_impedance_controller/get_controller_state'
)
gripper = node.create_client(ListControllers, '/fr3/robotiq/controller_manager/list_controllers')
observed = {}
frames = set()


def watch(topic):
    node.create_subscription(
        JointState, topic, lambda msg: observed.update({topic: set(msg.name)}),
        qos_profile_sensor_data,
    )


def get(client, request):
    assert client.wait_for_service(timeout_sec=25), client.srv_name
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    assert future.done(), client.srv_name
    return future.result()


for topic in ('/fr3/arm/joint_states', '/fr3/robotiq/joint_states', '/fr3/joint_states'):
    watch(topic)
node.create_subscription(
    TFMessage, '/tf', lambda msg: frames.update(t.child_frame_id for t in msg.transforms),
    qos_profile_sensor_data,
)
deadline = time.monotonic() + 30
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.25)
    if len(observed) == 3 and 'robotiq_85_left_knuckle_link' in frames and 'fr3_link7' in frames:
        break
else:
    raise AssertionError((observed, frames))
assert 'fr3_joint7' in observed['/fr3/arm/joint_states']
assert 'robotiq_85_left_knuckle_joint' in observed['/fr3/robotiq/joint_states']
assert observed['/fr3/joint_states'] >= (
    observed['/fr3/arm/joint_states'] | observed['/fr3/robotiq/joint_states']
)
while time.monotonic() < deadline:
    result = get(arm, GetControllerState.Request(include_robot_description=True))
    if result.available and result.lifecycle_state_label == 'active':
        break
    time.sleep(0.2)
else:
    raise AssertionError('No active arm controller')
assert result.control_frame == 'fr3_link8' and result.compliance_frame == 'robotiq_85_base_link'
assert 'onrobot_robotiq_tool_adapter_fr3_link8_joint' in result.robot_description
assert '<ros2_control' not in result.robot_description
active = {c.name for c in get(gripper, ListControllers.Request()).controller if c.state == 'active'}
assert active == {'robotiq_gripper_controller', 'joint_state_broadcaster'}, active
print('PASS FZI snapshot, independent arm and gripper controllers, merged joint states and TF')
node.destroy_node()
rclpy.shutdown()
