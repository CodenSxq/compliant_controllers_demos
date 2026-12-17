# KUKA LBR in Gazebo

[Cartesian impedance settings](config/lbr_gz_controllers.yaml) · `lbr_link_0` → `lbr_link_ee` · Compose domain `2`

The default is `iiwa14`. For the iiwa 7, run `export ROBOT_MODEL=iiwa7` before
Compose or pass `model:=iiwa7` to ROS launch. The [launch file](launch/gazebo.launch.xml)
also lists `med7` and `med14`.

The Humble LBR stack builds with FRI 1.15 by default. Set `FRI_CLIENT_VERSION`
to change the build version. Gazebo runs without a physical KUKA controller.

## Docker

Build the [shared image](../../README.md#docker) once. From this directory,
start the simulator headless or follow the [viewer guide](../../docs/troubleshooting.md#open-a-viewer).

```bash
export USER_UID="$(id -u)" USER_GID="$(id -g)"
export HEADLESS=true
docker compose up --build -d --wait
```

To send one 5 mm step along the base frame's X axis, run `docker compose run --rm demo`.
Each run starts from the current pose. Stop the simulator with `docker compose down`.

## ROS 2 workspace

From a sourced [Humble workspace](../../README.md#ros-2-workspace) with the
robot and simulator dependencies installed, run

```bash
export ROS_DOMAIN_ID=2
ros2 launch compliant_controllers_lbr gazebo.launch.xml headless:=false
```
