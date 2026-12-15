#!/usr/bin/env bash
set -euo pipefail

demo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sources="${CONTROLLER_SRC:-$demo_dir/../..}"
"$demo_dir/../build-image.sh" compliant-controllers:fr3-control-base

snapshot="$(mktemp -d)"
trap 'rm -rf -- "$snapshot"' EXIT
franka_arguments=()
if git -C "$sources/franka_ros2" rev-parse --verify 'refs/tags/v2.4.0^{commit}' >/dev/null 2>&1 &&
   git -C "$sources/franka_description" rev-parse --verify 'refs/tags/2.7.0^{commit}' >/dev/null 2>&1; then
  franka_snapshot="$snapshot/franka"
  mkdir -p "$franka_snapshot/src/franka_description"
  git -C "$sources/franka_ros2" archive refs/tags/v2.4.0 \
    franka_bringup franka_gripper franka_hardware franka_msgs \
    franka_robot_state_broadcaster franka_semantic_components | tar -x -C "$franka_snapshot/src"
  git -C "$sources/franka_description" archive refs/tags/2.7.0 |
    tar -x -C "$franka_snapshot/src/franka_description"
  franka_arguments=(--build-arg FRANKA_SOURCES=workspace-franka-sources
                    --build-context "franka_workspace=$franka_snapshot")
fi

docker build --network host \
  "${franka_arguments[@]}" \
  --tag compliant-controllers:fr3-real \
  --file "$demo_dir/Dockerfile.hardware" "$demo_dir/.."
