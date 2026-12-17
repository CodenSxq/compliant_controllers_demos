#!/usr/bin/env bash
# Build the shared plugin once, before copying robot-specific sources.
set -eo pipefail
revision="${MUJOCO_ROS2_CONTROL_REF:-58f465b1b4634a6f366e71919189574f5d95c1e8}"
plugin=src/mujoco_ros2_control
mkdir -p src
git init "$plugin"
git -C "$plugin" fetch --depth 1 https://github.com/ros-controls/mujoco_ros2_control.git "$revision"
git -C "$plugin" checkout FETCH_HEAD

source /opt/ros/"$ROS_DISTRO"/setup.bash
apt-get update
apt-get install -y --no-install-recommends python3-pip python3-venv python3-scipy libegl1 libgl1-mesa-dri libglx-mesa0
rosdep update --rosdistro "$ROS_DISTRO"
rosdep install -y --ignore-src --rosdistro "$ROS_DISTRO" \
  --dependency-types build --dependency-types buildtool --dependency-types exec \
  --from-paths "$plugin"/{mujoco_ros2_control,mujoco_ros2_control_msgs,mujoco_ros2_control_plugins}
rm -rf /var/lib/apt/lists/*

# Python bindings and mesh conversion are used by model generation and optional RGB-D rendering.
python3 -m venv --system-site-packages /opt/mujoco-model
/opt/mujoco-model/bin/pip install --no-cache-dir mujoco==3.4.0 trimesh==4.11.2 pycollada==0.9.2

source /controllers_ws/install/setup.bash
colcon build --packages-select mujoco_ros2_control_msgs mujoco_ros2_control_plugins \
  mujoco_ros2_control --packages-ignore mujoco_3d_lidar --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
