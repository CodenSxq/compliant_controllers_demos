#!/usr/bin/env bash
set -euo pipefail

demo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd -- "$demo_dir/../../.." && pwd)"
snapshot="$(mktemp -d)"
trap 'rm -rf -- "$snapshot"' EXIT

# Build from committed workspace sources, including controllers from private checkouts.
for package in compliant_controllers compliant_controllers_msgs ros2_control_robot_dynamics; do
  checkout="$workspace/src/$package"
  revision="$(git -C "$checkout" rev-parse HEAD)"
  mkdir -p "$snapshot/src/$package"
  git -C "$checkout" archive "$revision" | tar -x -C "$snapshot/src/$package"
  printf '%s %s\n' "$package" "$revision" | tee -a "$snapshot/source-revisions.txt"
done

cd "$workspace"
docker build --network host \
  --build-arg CONTROLLER_SOURCES=workspace-sources \
  --build-context "controller_workspace=$snapshot" \
  --tag compliant-controllers:fr3-control-base \
  --file "$demo_dir/../Dockerfile" "$demo_dir/.."

franka_arguments=()
if git -C "$workspace/src/franka_ros2" rev-parse --verify 'refs/tags/v2.4.0^{commit}' >/dev/null 2>&1 &&
   git -C "$workspace/src/franka_description" rev-parse --verify 'refs/tags/2.7.0^{commit}' >/dev/null 2>&1; then
  franka_snapshot="$snapshot/franka"
  mkdir -p "$franka_snapshot/src/franka_description"
  git -C "$workspace/src/franka_ros2" archive refs/tags/v2.4.0 \
    franka_bringup franka_gripper franka_hardware franka_msgs \
    franka_robot_state_broadcaster franka_semantic_components | tar -x -C "$franka_snapshot/src"
  git -C "$workspace/src/franka_description" archive refs/tags/2.7.0 |
    tar -x -C "$franka_snapshot/src/franka_description"
  franka_arguments=(--build-arg FRANKA_SOURCES=workspace-franka-sources
                    --build-context "franka_workspace=$franka_snapshot")
fi

docker build --network host \
  "${franka_arguments[@]}" \
  --tag compliant-controllers:fr3-real \
  --file "$demo_dir/Dockerfile" "$demo_dir/.."
