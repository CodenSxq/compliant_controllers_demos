# Franka FR3

[Gazebo](gazebo/) · [MuJoCo](mujoco/) · [Hardware and RViz](hardware.md)

## Tool presets

Choose the preset that matches your assembly. Local launch previews the
model with synthetic joint states. Compose starts a mock arm on an isolated
network. Both leave physical drivers off.

| `assembly` | Mounted assembly | Default TCP | Driver images for hardware |
|---|---|---|---|
| `bare` | Flange | `fr3_link8` | — |
| `hand` | Franka Hand | `fr3_hand_tcp` | — |
| `kwr75b` | Kunwei | `ft_sensor` | kunwei |
| `kwr75b,hand` | Kunwei + Hand | `fr3_hand_tcp` | kunwei |
| `hand,d405` | Hand + D405 | `fr3_hand_tcp` | camera |
| `kwr75b,hand,d405` | Kunwei + Hand + D405 | `fr3_hand_tcp` | kunwei, camera |
| `onrobot` | OnRobot HEX | `onrobot_tool_mount_link` | onrobot |
| `robotiq` | Robotiq 2F-85 | `robotiq_85_base_link` | robotiq |
| `onrobot,robotiq` | HEX + 2F-85 | `robotiq_85_base_link` | onrobot, robotiq |

The Robotiq base is the application default. For the HEX + 2F-85 Desk frame use
`tcp:=franka_desk_ee_tcp`. The flange and the assembly's other fixed tips
are selectable.

To add or override assemblies, set `FR3_ASSEMBLY_PACKAGE` to an installed
description package on both the model and robot hosts. Its
`config/fr3_assemblies.yaml` maps names to Xacros under `urdf/` and lists
the default TCP first. For example,

```yaml
kwr75b_fixture:
  urdf: fixture.urdf.xacro
  tips: [fixture_tcp, ft_sensor]
```

The platform and D405 holder frames accept optional `platform_mesh` and
`holder_mesh` Xacro arguments with mesh URIs in millimetres.

## Prepare dependencies

From the workspace root, set `DEMOS` to this repository. The export reads
[controller and FZI pins](../repositories.yaml) and [Franka description and accessory pins](deploy/repositories.yaml).
It accepts local Git checkouts and fetches missing revisions unless
`--offline` is given. Use a new destination for each export.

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
colcon build --base-paths "$DEPS"/{franka_description,manipulation_pipeline_interfaces,tool_change_interfaces,tool_change_manager,kunwei_ft_driver,net_ft_description,onrobot_ft_ros2,robotiq_description} \
  "$DEMOS"/compliant_controllers_{fr3,tools,gz,mujoco} --cmake-args -DBUILD_TESTING=OFF
source install/local_setup.bash
export ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1
ros2 launch compliant_controllers_fr3 local.launch.xml assembly:=kwr75b,hand,d405
```

For a mock controller, add `hardware:=mock start_controller:=true`.
Use `--show-args` for all options. The `component` argument selects
`model`, `robot`, `accessories` or the default `all`. Start the model
before the robot if running components separately.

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

For Compose, append the driver targets from the table to the build command,
for example `bash build.bash "$DEPS" kunwei camera`. The Hand uses the Franka
gripper package. [hardware.bash](deploy/hardware.bash) selects the services
for the assembly in [compose.hardware.yaml](deploy/compose.hardware.yaml).
Preview the selection without starting services.

```bash
ROBOT_IP=example.invalid bash hardware.bash kwr75b_hand_d405 config --services
```

For deployment, export the actual `ROBOT_IP` and, for HEX, `ONROBOT_IP`.
Set `FRANKA_CPUSET`, `USER_UID`, `USER_GID`, `ROS_DOMAIN_ID` and `TCP` as
needed. Sensor options include `KUNWEI_HOST`, `KUNWEI_PORT`, `ONROBOT_PORT`,
`CAMERA_SERIAL`, `USB_GID`, `ROBOTIQ_PORT` and `SERIAL_GID`. The camera
service alone receives USB bus access and only Robotiq maps a serial port.
Use `bash hardware.bash ASSEMBLY up -d` for a real deployment and
`bash hardware.bash ASSEMBLY down` before changing assemblies.
The default `START_CONTROLLER=false` leaves the impedance controller inactive.
It does not disable hardware communication.
