# Franka FR3

| Launch guide | Default Compose `ROS_DOMAIN_ID` |
|---|---|
| [Gazebo](gazebo/) | `1` |
| [MuJoCo](mujoco/) | `4` |
| [Mock arm](#docker-and-compose) | `191` (isolated) |
| [Hardware and RViz](hardware.md) | `11` |

## Tool presets

Use `assembly` and `tcp` with `local.launch.xml`, `gazebo.launch.xml` or `mujoco.launch.xml`.
Local launch previews the model with synthetic joint states. Compose starts a mock arm on an isolated
network. Both leave physical drivers off.

Other supported combinations include `kwr75b,hand` and `hand,d405`.

| `assembly` | Mounted assembly | Default TCP | Driver images for hardware |
|---|---|---|---|
| `bare` | Flange | `fr3_link8` | — |
| `hand` | Franka Hand | `fr3_hand_tcp` | — |
| `kwr75b` | Kunwei | `ft_sensor` | kunwei |
| `onrobot` | OnRobot HEX | `onrobot_tool_mount_link` | onrobot |
| `kwr75b,hand,d405` | Kunwei + Hand + D405 | `fr3_hand_tcp` | kunwei, camera |
| `onrobot,robotiq` | HEX + 2F-85 | `robotiq_85_base_link` | onrobot, robotiq |

The Robotiq base is the application default. For the HEX + 2F-85 Desk frame use
`tcp:=franka_desk_ee_tcp`. The flange and the assembly's other fixed tips
are selectable.

[Add a tool](../docs/add-a-tool.md) in a separate description package.
For a complete FR3 workcell, `FR3_ASSEMBLY_PACKAGE` selects a package with
`config/fr3_assemblies.yaml` and full arm Xacros. Simulators use the branches below the flange.

The platform and D405 holder frames accept optional `platform_mesh` and
`holder_mesh` Xacro arguments with mesh URIs in millimetres.

## Prepare dependencies

From the workspace root, set `DEMOS` to this repository. The export reads
[controller and FZI pins](../repositories.yaml) and [Franka description and accessory pins](deploy/repositories.yaml).
It accepts local Git checkouts and fetches missing revisions unless
`--offline` is given. Rerun the same command to add missing packages. Each new package records
its repository URL and revision in `.fr3-source`. Matching exports are reused
without checking local changes or downloading them again. Older packages
without a record are kept with a warning. A changed pin or missing
`package.xml` stops the export. To refresh, choose a fresh destination or
move the affected package aside first. The record tracks the upstream
revision only. Re-export `tool_change_manager` after changing `humble.patch`.

```bash
export DEMOS="$PWD/src/compliant_controllers_demos"
export DEPS="$PWD/reports/fr3-deps"
mkdir -p reports
touch reports/COLCON_IGNORE
python3 "$DEMOS/compliant_controllers_fr3/deploy/prepare.py" "$DEPS" --sources "$PWD/src"
```

## Local launch

Source a Humble underlay with Franka ROS 2, the pinned
compliant controllers and their messages. The FZI build needs srdfdom, fmt,
urdfdom, TinyXML and TinyXML2. Build from the workspace root. Skip packages
already available at the pinned versions.

```bash
colcon build --base-paths "$DEPS"/{franka_description,manipulation_pipeline_interfaces,tool_change_interfaces,tool_change_manager,kunwei_ft_driver,net_ft_description,onrobot_ft_ros2,realsense2_description,robotiq_description} \
  "$DEMOS"/compliant_controllers_{fr3,tools,gz,mujoco} --cmake-args -DBUILD_TESTING=OFF
source install/local_setup.bash
export ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1
ros2 launch compliant_controllers_fr3 local.launch.xml assembly:=kwr75b,hand,d405 rviz:=true
```

For a mock controller, add `hardware:=mock start_controller:=true`.
Use `--show-args` for all options. The `component` argument selects
`model`, `robot`, `accessories` or the default `all`. Start the model
before the robot if running components separately.

For real hardware, keep the full mounted assembly when another host runs a
driver. Add `exclude_drivers:=d405` to skip the camera and its mount TF here.
Use comma-separated driver names for multiple exclusions. The default is
empty. An explicitly selected `driver` cannot also be excluded.

KWR75B defaults to continuous streaming (`0x48`). For polling (`0x49`), set
`sensor_acquisition_mode:=polling` and optionally `sensor_polling_rate_hz:=200`
(1–1000 Hz, default 200). The rate alone does not switch modes.

With the KWR75B stationary and unloaded, add `zero:=true` to request one
software tare after the first wrench sample. Check for `success=True` before
using force readings. The request times out after 15 s and does not gate
controller startup. The default is `zero:=false`.

## Controller and TCP

The arm publishes the URDF and TF. Franka supplies gravity compensation.
At startup the controller checks the assembly and TCP against the FZI model
at `/fr3/fzi/mounted_model`. The control frame is `fr3_link8` and the compliance
frame is the selected TCP. Restart with the matching preset after changing tools.

To [compare the model with a Desk profile](hardware.md#mounted-assemblies),
run the following in another terminal on the same ROS domain.

```bash
ros2 run compliant_controllers_fr3 check_end_effector_config.py \
  --model-node /fr3/fzi/mounted_model --profile PROFILE.json
```

## Planning catalog

Run `ros2 launch compliant_controllers_fr3 catalog.launch.xml` to open a virtual
rack without hardware or controllers. In another terminal, attach the Hand
to the virtual flange and return it to the rack.

```bash
service=/fr3/catalog/tool_change_manager/set_tool
ros2 service call "$service" tool_change_interfaces/srv/SetTool \
  "{tool_name: hand, parent_link: fr3_link8}"
ros2 service call "$service" tool_change_interfaces/srv/SetTool \
  "{tool_name: hand, parent_link: hand_dock}"
```

## Docker and Compose

Build the [FR3 underlay](hardware.md) first or set `FRANKA_IMAGE`
to a compatible Humble image with `/controllers_ws/install/setup.bash`.
From the workspace root with `DEMOS` and `DEPS` set, run

```bash
cd "$DEMOS/compliant_controllers_fr3/deploy"
bash build.bash "$DEPS"
export USER_UID="$(id -u)" USER_GID="$(id -g)"
export ASSEMBLY=kwr75b_hand_d405
docker compose up -d
```

Once the mock controller is active, preview its Hand TCP reference with
`docker compose exec robot /fr3-entrypoint ros2 run compliant_controllers_tools tcp_pivot.py --namespace /fr3 --frame fr3_hand_tcp`.
Stop the mock stack with `docker compose down` before changing presets.

For a mock Robotiq, build its image with `bash build.bash "$DEPS" robotiq`,
then run `ASSEMBLY=onrobot_robotiq docker compose --profile robotiq up`.

## Hardware

Read the [arm setup](hardware.md) before connecting. The local preset option
`hardware:=real` starts physical drivers. Install the drivers listed for the
assembly, including `realsense2_camera` for the D405.

For Compose, run `export USER_UID="$(id -u)" USER_GID="$(id -g)"` in your shell.
Append the driver targets from the table to the build command,
for example `bash build.bash "$DEPS" kunwei camera`. The Hand uses the Franka
gripper package. [hardware.bash](deploy/hardware.bash) selects the services
for the assembly in [compose.hardware.yaml](deploy/compose.hardware.yaml).
Preview the selection without starting services.

```bash
ROBOT_IP=example.invalid bash hardware.bash kwr75b,hand,d405 config --services
```

For deployment, export the actual `ROBOT_IP` and, for HEX, `ONROBOT_IP`.
Set `FRANKA_CPUSET`, `ROS_DOMAIN_ID` and `TCP` as
needed. Sensor options include `KUNWEI_HOST`, `KUNWEI_PORT`,
`KUNWEI_ACQUISITION_MODE`, `KUNWEI_POLLING_RATE_HZ`, `ONROBOT_PORT`,
`CAMERA_SERIAL`, `USB_GID`, `ROBOTIQ_PORT` and `SERIAL_GID`. The camera
service alone receives USB bus access and only Robotiq maps a serial port.
Use `bash hardware.bash ASSEMBLY up -d` for a real deployment and
`bash hardware.bash ASSEMBLY down` before changing assemblies.
The default `START_CONTROLLER=false` leaves the impedance controller inactive.
It does not disable hardware communication.
