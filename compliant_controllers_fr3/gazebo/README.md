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

## Wrist sensors and tool visuals

See [the shared sensor guide](../../docs/fr3-sim-sensors.md) for lab meshes,
frame conventions, domain isolation and the hardware-compatible topic names.

Build both simulator and Tools images from this checkout. With the same Docker
display setup as above, run from this directory

```bash
ASSEMBLY=kwr75b,hand,d405 HEADLESS=false docker compose --profile tools \
  -f docker-compose.yml -f compose.sensors.yaml up -d --wait
```

For a sourced workspace with the tool description packages installed, use

```bash
FR3_SIM_SENSORS=true ros2 launch compliant_controllers_fr3 gazebo.launch.xml \
  assembly:=kwr75b,hand,d405 headless:=false
```

This spawns a separate Gazebo description with the KWR75B, adapter, closed
Hand and camera envelope attached to the wrist. The optional lab assembly
`plate,kwr75b,hand,d405` also needs the description package selected by
`FR3_ASSEMBLY_PACKAGE` on both sides for the plate and holder meshes.
Tool visuals do not add simulated contacts, joints or payload mass. Tools
publishes the free-space Hand reaction on `/fr3/tools/wrench` and the wrench
about the selected TCP on `/fr3/tools/wrench_tcp`.

The default sensor world enables Fortress rendering. A custom world must
also load the Sensors system and have a world name matching the file stem.
The RGB-D sensor uses the approximate `d405_preview_optical_frame` pose,
640×480 pixels, 58° vertical field of view and an 8 Hz target rate.
Read `/camera/d405/color/image_raw` and `/camera/d405/depth/image_rect_raw`
(float metres), each with `camera_info` in its namespace.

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
