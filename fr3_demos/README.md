# Franka FR3

[Gazebo](gazebo/) · [MuJoCo](mujoco/) · [Hardware and RViz](hardware.md)

## Tool presets

Use one preset for the mounted assembly. The default local launch publishes
the model with synthetic joint states. The default Compose file uses
`mock_components/GenericSystem` in an isolated network namespace. Neither
starts an accessory driver.

| `assembly` | Mounted assembly | Default TCP | Extra images to build |
|---|---|---|---|
| `bare` | Flange | `fr3_link8` | — |
| `hand` | Franka Hand | `fr3_hand_tcp` | — |
| `kwr75b` | Kunwei | `ft_sensor` | kunwei |
| `kwr75b_hand` | Kunwei + Hand | `fr3_hand_tcp` | kunwei |
| `hand_d405` | Hand + D405 | `fr3_hand_tcp` | camera |
| `kwr75b_hand_d405` | Kunwei + Hand + D405 | `fr3_hand_tcp` | kunwei, camera |
| `onrobot` | OnRobot HEX | `onrobot_tool_mount_link` | onrobot |
| `robotiq` | Robotiq 2F-85 | `robotiq_85_base_link` | robotiq |
| `onrobot_robotiq` | HEX + 2F-85 | `robotiq_85_base_link` | onrobot, robotiq |

The Robotiq base is the application default. For the HEX + 2F-85 Desk frame use
`tcp:=franka_desk_ee_tcp`. The flange and the assembly's other fixed tips
are selectable. No synthetic TCP translation is added.

## Prepare dependencies

From the workspace root, set `DEMOS` to this repository. The export reads
[controller and FZI pins](../repositories.yaml) and [accessory pins](deploy/repositories.yaml).
It applies the Humble compatibility patch to a disposable copy of FZI.
It accepts local Git checkouts and fetches missing revisions unless
`--offline` is given. Use a new destination for each export.

```bash
export DEMOS="$PWD/src/compliant_controllers_demos"
export DEPS="$PWD/reports/fr3-deps"
mkdir -p reports
touch reports/COLCON_IGNORE
python3 "$DEMOS/fr3_demos/deploy/prepare.py" "$DEPS" --sources "$PWD/src"
```

## Local launch

Source a Humble underlay with Franka ROS 2, franka_description, the pinned
compliant controllers and their messages. The FZI build needs srdfdom, fmt,
urdfdom, TinyXML and TinyXML2. Build from the workspace root. Skip packages
already available at the pinned versions. The four deprecated demo packages
do not need to be built. Keep the repository together because CMake installs
the original Xacros, meshes, D405 config and wrench helper from sibling folders.

```bash
colcon build --base-paths "$DEPS"/{manipulation_pipeline_interfaces,tool_change_interfaces,tool_change_manager,kunwei_ft_driver,net_ft_description,robotiq_description} \
  "$DEMOS/fr3_demos" --cmake-args -DBUILD_TESTING=OFF
source install/local_setup.bash
export ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1
ros2 launch fr3_demos local.launch.py assembly:=kwr75b_hand_d405
```

For a mock controller, add `hardware:=mock start_controller:=true`.
Use `--show-args` for all options. The `component` argument selects
`model`, `robot`, `accessories` or the default `all`. Start the model
before the robot if running components separately.

Only `hardware:=real` starts real drivers. It requires the correct robot
address and installed drivers for the selected assembly. Install the
appropriate packages from the export for OnRobot and Robotiq, and
`realsense2_camera` for D405. See the [arm setup](hardware.md)
for the workstation viewer and real-time settings. The physical deployment
uses its own ROS domain and network settings. It replaces the standalone arm
bringup. Start with the impedance controller inactive (the default).

## Model ownership

The arm publishes the public URDF and TF. Only the arm's hardware description
has the Franka ros2_control block. Robotiq runs in a separate controller
manager. Franka supplies gravity compensation.

For mounted presets, FZI rebuilds the kinematic model on private topics under
`/fr3/fzi`. An identity adapter preserves the original flange offsets and
parallel camera branches. The validator checks the tool state, SRDF tips,
joint tree and transforms before exposing the read-only startup snapshot
at `/fr3/fzi/mounted_model`. Bare mode has no attached tool and uses the
bare model directly. The Cartesian controller uses `fr3_link8` as its
control frame and the selected TCP as its compliance frame.
The configuration client rejects a different assembly or TCP and will
not replace an active controller. Restart with a new preset after a
physical tool change. FZI requests do not reconfigure the controller.

To inspect a profile use
`ros2 run fr3_demos check_end_effector_config.py --model-node /fr3/fzi/mounted_model --profile PROFILE.json`.
With an active Hand TCP controller, `ros2 run fr3_demos tcp_pivot.py` previews
the current reference without publishing. The offline test uses the explicit
send and reset modes with mock hardware only.

## Planning catalog

Run `ros2 launch fr3_demos catalog.launch.py` for a separate virtual rack.
Its URDF, SRDF, TF and services are scoped to `/fr3/catalog`. Each complete
assembly has prefixed links and an illustrative dock. No motion executor,
hardware interface or controller is loaded. For example, attach and return
the Hand in the catalog.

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
cd "$DEMOS/fr3_demos/deploy"
bash build.bash "$DEPS" kunwei camera onrobot robotiq
export ASSEMBLY=kwr75b_hand_d405
docker compose up -d
docker compose exec -T robot /fr3-entrypoint ros2 run fr3_demos tcp_pivot.py
docker compose down
```

[Dockerfile.robot](deploy/Dockerfile.robot) overlays the pinned controllers
and models. [Dockerfile.fzi](deploy/Dockerfile.fzi) adds the manager and
interfaces. [Dockerfile.accessories](deploy/Dockerfile.accessories) has
independent driver targets. Omit unused targets from the build command.
The Hand uses the existing Franka gripper package. Docker builds use apt
for missing runtime dependencies. For offline builds supply complete
matching Debian package sets under `$DEPS/debs/{fzi,robotiq,camera}`.

[compose.yaml](deploy/compose.yaml) is the isolated mock stack.
[compose.hardware.yaml](deploy/compose.hardware.yaml) is a separate deployment
with host networking. Use `hardware.bash` to select only the Compose profiles
for the mounted assembly. This command renders the configuration without
starting services.

```bash
ROBOT_IP=example.invalid bash hardware.bash kwr75b_hand_d405 config --services
```

For deployment export the actual `ROBOT_IP` and, for HEX, `ONROBOT_IP`.
Set `FRANKA_CPUSET`, `USER_UID`, `USER_GID`, `ROS_DOMAIN_ID` and `TCP` as
needed. Sensor options include `KUNWEI_HOST`, `KUNWEI_PORT`, `ONROBOT_PORT`,
`CAMERA_SERIAL`, `USB_GID`, `ROBOTIQ_PORT` and `SERIAL_GID`. The camera
service alone receives USB bus access and only Robotiq maps a serial port.
Use `bash hardware.bash ASSEMBLY up -d` for a real deployment and
`bash hardware.bash ASSEMBLY down` before changing assemblies.
The default `START_CONTROLLER=false` leaves the impedance controller inactive.
It does not disable hardware communication.

## Offline regression

From the sourced workspace root, run `bash "$DEMOS/fr3_demos/tests/offline.bash"`.
This checks Compose and plugin separation, FZI attach/detach, URDF, TF and
SRDF frames, invalid attachments, every mock controller preset, and the
Hand pivot round trip. It uses localhost domains 191 and 193 and writes to
`reports/fr3_migration`. Run it with those domains free. GenericSystem
does not simulate contact, load calibration, or device communication.
