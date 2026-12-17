#!/usr/bin/env bash
# Exercise the two tool containers only, sharing an isolated loopback network.
set -euo pipefail
export USER_UID="$(id -u)" USER_GID="$(id -g)"
cd "$(dirname "$0")/.."
export COMPOSE_PROFILES=tools,robotiq ASSEMBLY=onrobot,robotiq,d405 TCP=auto
export ROS_DOMAIN_ID=185 COMPOSE_DISABLE_ENV_FILE=1
override=$(mktemp)
cat >"$override" <<'YAML'
services:
  tools:
    network_mode: none
    ipc: shareable
    environment:
      ROS_LOCALHOST_ONLY: "1"
  robotiq:
    network_mode: service:tools
    ipc: service:tools
    depends_on: [tools]
    environment:
      ROS_LOCALHOST_ONLY: "1"
YAML
cleanup() {
    if [[ $? != 0 ]]; then "${stack[@]}" logs --no-color tools robotiq; fi
    "${stack[@]}" down -t 4
    rm -f "$override"
}
stack=(docker compose -p "demo-tools-$$" -f compliant_controllers_ur/gazebo/docker-compose.yml -f "$override")
trap cleanup EXIT
# The offline matrix covers all robots. Verify isolation before starting these two services.
"${stack[@]}" config --format json | python3 -c '
import json, sys
services = json.load(sys.stdin)["services"]
model, grip = services["tools"], services["robotiq"]
assert model["network_mode"] == "none" and grip["network_mode"] == "service:tools"
assert "hardware:=mock" in grip["command"]
assert not model.get("devices") and not grip.get("devices")
'
"${stack[@]}" up -d --no-build --pull never tools robotiq
"${stack[@]}" exec -T tools /tool-entrypoint python3 - <<'PY'
import time
import rclpy
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from compliant_controllers_tools.snapshot import fetch
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('verify_demo_tools')
arm = node.create_publisher(String, '/robot_description',
                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
arm.publish(String(data="""<robot name="demo">
  <link name="base_link"/><link name="tool0"/>
  <joint name="wrist" type="fixed"><parent link="base_link"/><child link="tool0"/></joint>
</robot>"""))
tf = Buffer()
listener = TransformListener(tf, node)
deadline = time.monotonic() + 15
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
    if all(tf.can_transform('tool0', frame, Time()) for frame in (
            'onrobot_fts_link', 'robotiq_85_left_knuckle_link', 'd405_preview_optical_frame')):
        print('PASS separate model and mock gripper containers')
        break
else:
    raise RuntimeError(tf.all_frames_as_string())
service = '/ur/fzi/mounted_model/get_parameters'
assembly, tcp = 'onrobot_robotiq_d405', 'robotiq_85_base_link'
fetch(node, service, assembly, tcp, 'tool0')
for request in [('hand', tcp, 'tool0'), (assembly, 'd405_preview_optical_frame', 'tool0'),
                (assembly, tcp, 'base_link')]:
    try:
        fetch(node, service, *request)
    except ValueError:
        continue
    raise AssertionError(request)
print('PASS UR FZI snapshot and mismatched assembly, TCP and mount rejection')
node.destroy_node()
rclpy.shutdown()
PY
