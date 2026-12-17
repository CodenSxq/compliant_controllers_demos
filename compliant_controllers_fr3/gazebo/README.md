# Franka FR3 in Gazebo

[Cartesian impedance settings](config/fr3_gz_controllers.yaml) · `fr3_link0` → `fr3_link8` · Compose domain `1`

The default arm has no gripper. Set `LOAD_GRIPPER=true` for the Franka Hand.
Use the `extra_urdf_file` launch argument for a fixture or end effector.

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
export ROS_DOMAIN_ID=1
ros2 launch compliant_controllers_fr3 gazebo.launch.xml headless:=false
```

## Compare compliance frames

Start the arm with one of the following settings. The empty value selects
base axes, which align with the world in this demo.

```bash
COMPLIANCE_FRAME='' docker compose up -d --wait
COMPLIANCE_FRAME=fr3_link8 docker compose up -d --wait
LOAD_GRIPPER=true COMPLIANCE_FRAME=fr3_hand_tcp docker compose up -d --wait
```

After each start, keep the current reference and set the translational
stiffness to `(1000, 0, 1000)` N/m in the selected frame.

```bash
docker compose exec franka-gazebo bash -lc \
  'source /controllers_ws/install/setup.bash && ros2 run compliant_controllers send_cartesian_position_stiffness.py'
```
