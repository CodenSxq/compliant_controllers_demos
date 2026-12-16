# Flexiv Rizon 4s in MuJoCo

[Cartesian impedance settings](config/rizon4s_controllers.yaml) · `base_link` → `flange` · Compose domain `8`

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
export ROS_DOMAIN_ID=8
ros2 run compliant_controllers_flexiv generate_model.py --output /tmp/rizon4s-mujoco
ros2 launch compliant_controllers_flexiv mujoco.launch.xml model_dir:=/tmp/rizon4s-mujoco headless:=false
```
