# Franka FR3 in MuJoCo

[Cartesian impedance settings](config/fr3_mujoco_controllers.yaml) · `fr3_link0` → `fr3_link8` · Compose domain `4`

The arm runs without a gripper or libfranka. Set `MUJOCO_ROS_DOMAIN_ID` to
override the shell domain. For a remote view, use [RViz on a workstation](../hardware.md#view-the-headless-deployment-from-the-workstation)
with `target:=mujoco`.

RViz is off by default. Set `show_rviz:=true` for ROS launch or `SHOW_RVIZ=true`
with the [local display override](../../docs/troubleshooting.md#local-x11-override-for-mujoco-and-flexiv-gazebo).

## Docker

Build the [shared image](../../README.md#docker) once. From this directory,
start the simulator headless or follow the [viewer guide](../../docs/troubleshooting.md#open-a-viewer).

```bash
export USER_UID="$(id -u)" USER_GID="$(id -g)"
docker compose up --build -d --wait
```

To send one 5 mm step along the base frame's X axis, run `docker compose run --rm demo`.
Each run starts from the current pose. Stop the simulator with `docker compose down`.

## ROS 2 workspace

From a sourced [Humble workspace](../../README.md#ros-2-workspace) with the
robot and simulator dependencies installed, run

```bash
export ROS_DOMAIN_ID=4
ros2 run compliant_controllers_fr3 generate_model.py --output /tmp/fr3-mujoco
ros2 launch compliant_controllers_fr3 mujoco.launch.xml model_dir:=/tmp/fr3-mujoco headless:=false
```
