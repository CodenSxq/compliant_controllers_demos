#!/usr/bin/env bash
# Build the base image from the committed revisions in a ROS workspace.
set -euo pipefail

repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sources="${CONTROLLER_SRC:-$repo/..}"
image="${1:-compliant-controllers:humble-desktop-full}"
snapshot="$(mktemp -d)"
trap 'rm -rf -- "$snapshot"' EXIT

for package in compliant_controllers compliant_controllers_msgs ros2_control_robot_dynamics; do
  checkout="$sources/$package"
  revision="$(git -C "$checkout" rev-parse HEAD)"
  mkdir -p "$snapshot/src/$package"
  git -C "$checkout" archive "$revision" | tar -x -C "$snapshot/src/$package"
  printf '%s %s\n' "$package" "$revision" | tee -a "$snapshot/source-revisions.txt"
done

docker build --network host --tag "$image" \
  --build-arg UBUNTU_MIRROR --build-arg ROS_MIRROR \
  --build-arg CONTROLLER_SOURCES=workspace-sources \
  --build-context "controller_workspace=$snapshot" "$repo"
