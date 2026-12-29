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

### Workcell build

For the lab setup, put `rlcl_workcell` next to this repository. Use Linux,
Python 3 with PyYAML, Git, BuildKit and Docker Compose with support for
read-only image mounts and subpaths. Run from this directory. These commands
build and inspect the configuration without starting the simulator.

```bash
export USER_UID="$(id -u)" USER_GID="$(id -g)"
bash build.bash all
docker compose --env-file .env.example config --images
```

| Build argument | Output under `compliant-controllers` | Shell override |
|---|---|---|
| `tools` | `demo-tools` with model assets | `FR3_TOOLS_IMAGE` |
| `mujoco` | `fr3-mujoco-sim` with the pinned Franka description | `FR3_MUJOCO_IMAGE` |
| `robotiq` | `robotiq` with gripper controllers | `FR3_ROBOTIQ_IMAGE` |
| `workcell` | Host install at `$FR3_WORKCELL_SOURCE/build/humble/install` | `FR3_WORKCELL_INSTALL` |

The script uses exported shell variables. Compose reads the same variables
and the selected environment file. Export absolute paths for a custom
`FR3_WORKCELL_SOURCE` or `FR3_WORKCELL_INSTALL`. For a trial on a working
machine, export distinct image tags and a separate install directory before
building, then select a separate Compose project with `-p`. Building with
default tags updates them and can affect subsequent launches.

The [dependency exporter](../README.md#prepare-dependencies) uses both
revision lists and a separate cache at `$XDG_CACHE_HOME/fr3-mujoco-deps`
(default `~/.cache/fr3-mujoco-deps`). Set `FR3_DEPS` to reuse a recorded
export. Legacy packages without records are rejected. Use a fresh directory
after pin or patch changes. The build trusts the existing
`compliant-controllers:humble-desktop-full` base. Compare its
`/controllers_ws/source-revisions.txt` or `/controllers_ws/sources.repos`
with [the controller pins](../../repositories.yaml) before reuse. Set
`FRANKA_BASE_IMAGE` to an unused tag to rebuild the base from those pins.

When ready, start the workcell with
`docker compose --env-file .env.example up --no-build --pull never -d --wait`.
The example enables private loopback, Desk payloads and simulated sensors.
For Hand, export `ASSEMBLY=plate,kwr75b,hand,d405`. The mock gripper service
stays idle in this configuration.

The workcell, tools and simulator mount `config/` and `output/` read-only
from `FR3_WORKCELL_SOURCE`. After a D435 calibration update, restart the stack
to refresh the preview without rebuilding. Keep `output/` present even when
empty so the workcell can use the nominal camera pose.

With `FR3_ASSEMBLY_PACKAGE=rlcl_workcell`, the simulator reads the first
pose's seven joint angles (radians) from the installed workcell at startup.
It does not execute a Desk task. Commas and underscores are interchangeable.

| ASSEMBLY | Initial joint positions |
| --- | --- |
| `plate,kwr75b,robotiq,xense,d405` | `desk/task/q_home_robotiq.task` |
| `plate,kwr75b,hand,d405` | `desk/task/q_home.task` |
| `bare` and other assemblies | `home` in `config/mujoco.yaml` |

Missing tasks or malformed joint arrays stop startup for the two workcell
assemblies. Without the workcell package selection the YAML default applies.
Home selection is independent of `FR3_SIM_PAYLOAD`. Use `FR3_SIM_PAYLOAD=bare`
for a bare arm because Desk payloads require a supported tool. When switching
from the lab configuration, stop the tool services too. The tools profile
expects a mounted tool.

```bash
docker compose down
COMPOSE_PROFILES="" ASSEMBLY=bare FR3_SIM_PAYLOAD=bare docker compose up -d --wait fr3-mujoco
```

For NVIDIA/X11, set `DISPLAY` and `XAUTHORITY`. On a new workstation, copy
`.env.example` to `.env` and [the GUI template](config/compose.local.example.yaml)
to `compose.local.yaml` in this directory. Keep any existing local files.
Set this line in `.env` and run `docker compose up`:

```dotenv
COMPOSE_FILE=docker-compose.yml:compose.workcell.yaml:compose.local.yaml
```

Keep machine-specific mounts such as a custom RViz configuration or a local
Kunwei checkout in the ignored `compose.local.yaml`. The workcell URDF,
meshes, config and Desk profiles plus the FR3 and
tool Xacros are mounted read-only. Reload affected services after edits.
Recreate services that use rebuilt images or their model mounts.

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
