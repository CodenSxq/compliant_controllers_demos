#!/usr/bin/env bash
# /deps is a read-only export of the pinned FZI packages.
set -eo pipefail
if [[ -d /deps/debs/fzi ]]; then
    dpkg -i /deps/debs/fzi/*.deb
else
    apt-get update
    apt-get install -y --no-install-recommends libfmt-dev libtinyxml-dev libtinyxml2-dev ros-humble-srdfdom
    rm -rf /var/lib/apt/lists/*
fi
source /opt/ros/humble/setup.bash
mkdir -p /extension/src
cd /extension
cp -a /deps/{manipulation_pipeline_interfaces,tool_change_interfaces,tool_change_manager} src/
MAKEFLAGS=-j3 colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
