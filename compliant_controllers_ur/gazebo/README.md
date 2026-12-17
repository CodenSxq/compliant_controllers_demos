# Universal Robots in Gazebo

[Cartesian impedance settings](config/ur_gz_controllers.yaml) · `base_link` → `tool0` · Compose domain `3`

The default is `ur5e`. For the UR10e, run `export ROBOT_MODEL=ur10e` before
Compose or pass `model:=ur10e` to ROS launch. Choose a [model](launch/gazebo.launch.xml)
available in your installed `ur_description`. Local runs require `ros-humble-ur-simulation-gz`.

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
export ROS_DOMAIN_ID=3
ros2 launch compliant_controllers_ur gazebo.launch.xml model:=ur5e headless:=false
```
