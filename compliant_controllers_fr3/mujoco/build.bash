#!/usr/bin/env bash
# Build artifacts only. No Compose project or running container is changed.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
target=${1:-all}
case "$target" in
    all|tools|mujoco|robotiq|workcell) ;;
    *) echo "Usage: bash build.bash [all|tools|mujoco|robotiq|workcell]" >&2; exit 2 ;;
esac

base=${FRANKA_BASE_IMAGE:-compliant-controllers:humble-desktop-full}
deps=${FR3_DEPS:-${XDG_CACHE_HOME:-$HOME/.cache}/fr3-mujoco-deps}
workcell=${FR3_WORKCELL_SOURCE:-$repo/../rlcl_workcell}
install=${FR3_WORKCELL_INSTALL:-$workcell/build/humble/install}
if [[ $target == all || $target == workcell ]]; then
    test -f "$workcell/package.xml" || { echo "Set FR3_WORKCELL_SOURCE to rlcl_workcell" >&2; exit 1; }
fi
if [[ $target != workcell ]]; then
    python3 "$here/../deploy/prepare.py" "$deps" --require-records --sources "$repo/.."
    deps=$(realpath "$deps")
fi

# The base Dockerfile already accepts an exported controller workspace.
if [[ $target != workcell && $target != robotiq ]] && ! docker image inspect "$base" >/dev/null 2>&1; then
    snapshot=$(mktemp -d)
    trap 'rm -rf -- "$snapshot"' EXIT
    mkdir "$snapshot/src"
    for pkg in compliant_controllers compliant_controllers_msgs ros2_control_robot_dynamics; do
        cp -a "$deps/$pkg" "$snapshot/src/"
        printf '%s %s\n' "$pkg" "$(tail -n 1 "$deps/$pkg/.fr3-source")" >> "$snapshot/source-revisions.txt"
    done
    docker build --network host -t "$base" --build-arg CONTROLLER_SOURCES=workspace-sources \
        --build-context "controller_workspace=$snapshot" "$repo"
fi

if [[ $target == all || $target == tools ]]; then
    bash "$repo/compliant_controllers_tools/build-demo.bash" "$deps"
fi
if [[ $target == all || $target == mujoco ]]; then
    docker build --network host --build-arg "BASE_IMAGE=$base" -f "$here/Dockerfile" \
        --build-context "franka_source=$deps/franka_description" \
        -t "${FR3_MUJOCO_IMAGE:-compliant-controllers:fr3-mujoco-sim}" "$repo"
fi
if [[ $target == all || $target == robotiq ]]; then
    docker build --network host --build-context "dependencies=$deps" -f "$repo/compliant_controllers_tools/Dockerfile" \
        --target robotiq -t "${FR3_ROBOTIQ_IMAGE:-compliant-controllers:robotiq}" "$repo"
fi
if [[ $target == all || $target == workcell ]]; then
    mkdir -p "$install"
    docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -w /tmp \
        -v "$(realpath "$workcell"):/src/rlcl_workcell:ro" -v "$(realpath "$install"):/ws/install" \
        osrf/ros:humble-desktop-full colcon build --merge-install --install-base /ws/install \
        --base-paths /src/rlcl_workcell
fi
