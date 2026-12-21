# Franka FR3 in MuJoCo

[Cartesian impedance settings](config/fr3_mujoco_controllers.yaml) · `fr3_link0` → `fr3_link8` · Compose domain `4`

The default arm runs without a gripper or libfranka. Set `MUJOCO_ROS_DOMAIN_ID` to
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

## Wrist sensors and tool visuals

See [the shared sensor guide](../../docs/fr3-sim-sensors.md) for lab meshes,
frame conventions, domain isolation and the hardware-compatible topic names.

The base Compose file starts the arm without sensor mounts. For Docker,
use the [local sensor setup](../../docs/fr3-sim-sensors.md#mujoco-with-docker).
The native launch below works without a Compose override.

For a native workspace, install the [FR3 tool dependencies](../README.md#prepare-dependencies)
and generate the arm model as above. Set `MUJOCO_PYTHON` if the Python interpreter
with MuJoCo, trimesh, pycollada and ROS 2 differs from the launch interpreter.

```bash
FR3_SIM_SENSORS=true ros2 launch compliant_controllers_fr3 mujoco.launch.xml \
  model_dir:=/tmp/fr3-mujoco assembly:=kwr75b,hand,d405 headless:=false
```

At startup MuJoCo adds the tool visuals from `/fr3/tools/robot_description`
to a private copy of the arm scene. The fingers stay at zero displacement.
The visuals add no contact geometry or controlled joints. Optional plate and
holder meshes require a separate description package available to both
services. Tools estimates the free-space Hand reaction at `/fr3/tools/wrench`
and `/fr3/tools/wrench_tcp`.

An EGL renderer follows `/joint_states` in the same scene. It uses the
approximate `d405_preview_optical_frame` pose, a 58° vertical field of view
and 640×480 pixels at up to 8 Hz. Read `/camera/d405/color/image_raw` (RGB8)
and `/camera/d405/depth/image_rect_raw` (32-bit float metres), each with
`camera_info` in its namespace.

## Franka Desk payload

Use `FR3_SIM_PAYLOAD=desk` with `plate,kwr75b,hand,d405` at `fr3_link8`.
Rebuild both `rlcl_workcell` and `compliant_controllers_mujoco` after upgrading.
The simulator resolves each assembly's UUID through the installed
`share/rlcl_workcell/desk/profiles/profile-index.json` and checks the profile ID.
Renaming a profile only requires updating the index and reinstalling the workcell.

For Docker, rebuild the simulator image and mount the updated workcell
install as described above. Set `FR3_SIM_PAYLOAD=desk` and `ASSEMBLY=plate,kwr75b,hand,d405`
in the same environment used to start the simulator.

For native ROS launch, source the workcell install and set
`FR3_ASSEMBLY_PACKAGE=rlcl_workcell` along with `FR3_SIM_PAYLOAD=desk`.
The default Hand load for this assembly is 1.263 kg.

For the [Robotiq and Xense assembly](../../docs/fr3-sim-sensors.md#robotiq-2f-85-with-xense-g1-ws),
the same option reads the synced Robotiq profile. It assumes 1.4173 kg
at q=0 with the camera fork at 0°. This estimate has no hardware validation.
Both assemblies use local files and work without a Desk connection.

MuJoCo and the Cartesian impedance controller use the same mass, centre
of mass and inertia tensor at the flange. The controller keeps the FZI tool
frames and TCP and uses only the combined Desk load for tool gravity
compensation. The KWR75B simulation still uses the downstream gripper inertia.
Set `FR3_SIM_PAYLOAD=bare` (the default) for the original simulator dynamics
and tool behaviour. This setting is independent of `ASSEMBLY=bare`, which
runs the simulator without a tool stack.
