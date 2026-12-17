# Flexiv Rizon 4s in Gazebo

[Cartesian impedance settings](config/rizon4s_gz_controllers.yaml) · `base_link` → `flange` · Compose domain `7`

Docker generates the Rizon 4s model during the build. In a ROS workspace,
generate it once before launching Gazebo.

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
export ROS_DOMAIN_ID=7
ros2 run compliant_controllers_flexiv generate_gazebo_model.py --output /tmp/rizon4s-gazebo
ros2 launch compliant_controllers_flexiv gazebo.launch.xml model_dir:=/tmp/rizon4s-gazebo headless:=false
```
