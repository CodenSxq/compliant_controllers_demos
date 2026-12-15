#!/usr/bin/env bash
# Exercise the two tool containers only, sharing an isolated loopback network.
set -euo pipefail
cd "$(dirname "$0")/.."
export COMPOSE_PROFILES=tools,robotiq DEMO_TOOLS=onrobot,robotiq,d405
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
for robot in ur lbr flexiv fr3; do
    for sim in gazebo mujoco; do
        docker compose -f "compliant_controllers_$robot/$sim/docker-compose.yml" -f "$override" \
            config --format json | python3 -c '
import json, sys
robot = sys.argv[1]
services = json.load(sys.stdin)["services"]
model, grip = services["tools"], services["robotiq"]
assert model["network_mode"] == "none" and grip["network_mode"] == "service:tools"
assert model["environment"]["TOOL_ROBOT"] == robot
assert grip["environment"]["TOOL_NAMESPACE"] == robot + "/robotiq"
assert model["environment"]["ROS_DOMAIN_ID"] == grip["environment"]["ROS_DOMAIN_ID"]
assert "hardware:=mock" in grip["command"]
assert not model.get("devices") and not grip.get("devices")
' "$robot"
    done
done
"${stack[@]}" up -d --no-build --pull never tools robotiq
"${stack[@]}" exec -T tools /tool-entrypoint python3 - <<'PY'
import time
import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = rclpy.create_node('verify_demo_tools')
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
node.destroy_node()
rclpy.shutdown()
PY
