#!/usr/bin/env bash
# Export installed description assets from a sourced workspace, following symlink installs.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
deps=$(realpath "${1:?Pass the exported FZI dependencies directory}")
for package in manipulation_pipeline_interfaces tool_change_interfaces tool_change_manager; do
    test -f "$deps/$package/package.xml" || { echo "Missing $deps/$package" >&2; exit 1; }
done
model_dir=$(mktemp -d)
trap 'rm -rf -- "$model_dir"' EXIT
index="$model_dir/share/ament_index/resource_index/packages"
mkdir -p "$index"
for package in franka_description kunwei_ft_driver net_ft_description onrobot_ft_ros2 realsense2_description robotiq_description; do
    if [[ -d "$deps/$package" ]]; then
        source_dir="$deps/$package"
    else
        source_dir=$(ros2 pkg prefix --share "$package")
    fi
    dest="$model_dir/share/$package"
    mkdir -p "$dest"
    case "$package" in
        onrobot_ft_ros2) assets=(urdf) ;;
        kunwei_ft_driver) assets=(urdf meshes/50-4-m6-adapter.stl meshes/kwr75b.stl) ;;
        franka_description) assets=(end_effectors meshes/robot_ee/franka_hand_white) ;;
        *) assets=(meshes urdf) ;;
    esac
    for item in package.xml "${assets[@]}"; do
        mkdir -p "$dest/$(dirname "$item")"
        cp -RL "$source_dir/$item" "$dest/$item"
    done
    touch "$index/$package"
done
network=()
if [[ -d "$deps/debs/fzi" ]]; then network=(--network none); fi
docker build "${network[@]}" --build-context "dependencies=$deps" --build-context "descriptions=$model_dir" \
    -f "$here/Dockerfile" --target demo --build-arg "BASE_IMAGE=${FRANKA_BASE_IMAGE:-compliant-controllers:humble-desktop-full}" \
    -t "${FR3_TOOLS_IMAGE:-compliant-controllers:demo-tools}" "$here/.."
