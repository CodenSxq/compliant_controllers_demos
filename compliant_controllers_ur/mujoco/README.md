# Universal Robots UR5e in MuJoCo

[Cartesian impedance settings](config/ur5e_controllers.yaml) · `base_link` → `tool0` · Compose domain `6`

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
export ROS_DOMAIN_ID=6
ros2 run compliant_controllers_ur generate_model.py --output /tmp/ur5e-mujoco
ros2 launch compliant_controllers_ur mujoco.launch.xml model_dir:=/tmp/ur5e-mujoco headless:=false
```
