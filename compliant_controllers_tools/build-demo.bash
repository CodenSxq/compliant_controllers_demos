#!/usr/bin/env bash
# Export installed description assets from a sourced workspace, following symlink installs.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
model_dir=$(mktemp -d)
trap 'rm -rf -- "$model_dir"' EXIT
index="$model_dir/share/ament_index/resource_index/packages"
mkdir -p "$index"
for package in franka_description kunwei_ft_driver net_ft_description robotiq_description; do
    if [[ -n ${1:-} && -d "$1/$package" ]]; then
        source_dir="$1/$package"
    else
        source_dir=$(ros2 pkg prefix --share "$package")
    fi
    dest="$model_dir/share/$package"
    mkdir -p "$dest"
    case "$package" in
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
docker build --network none --build-context "descriptions=$model_dir" \
    -f "$here/Dockerfile" --target demo -t compliant-controllers:demo-tools "$here/.."
