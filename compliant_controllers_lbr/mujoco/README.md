# KUKA LBR iiwa14 in MuJoCo

[Cartesian impedance settings](config/iiwa14_controllers.yaml) · `lbr_link_0` → `lbr_link_ee` · Compose domain `5`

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
export ROS_DOMAIN_ID=5
ros2 run compliant_controllers_lbr generate_model.py --output /tmp/iiwa14-mujoco
ros2 launch compliant_controllers_lbr mujoco.launch.xml model_dir:=/tmp/iiwa14-mujoco headless:=false
```
