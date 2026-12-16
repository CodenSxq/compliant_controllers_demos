# Universal Robots UR5e in Gazebo

[Cartesian impedance settings](config/ur_gz_controllers.yaml) · `base_link` → `tool0` · Compose domain `3`

The default model is `ur5e`. Set `ROBOT_MODEL=ur10e` before starting Compose
to use a UR10e. For a local installation, install `ros-humble-ur-simulation-gz`.

## Docker

Build the [shared image](../../README.md#docker) once. From this directory,
start the simulator headless or follow the [viewer guide](../../docs/troubleshooting.md#open-a-viewer).

```bash
../../compose.sh up --build -d --wait
```

To send one 5 mm step along the base frame's X axis, run `../../compose.sh run --rm demo`.
Each run starts from the current pose. Stop the simulator with `../../compose.sh down`.

## ROS 2 workspace

From a sourced [Humble workspace](../../README.md#ros-2-workspace) with the
robot and simulator dependencies installed, run

```bash
export ROS_DOMAIN_ID=3
ros2 launch compliant_controllers_ur gazebo.launch.xml model:=ur5e headless:=false
```
