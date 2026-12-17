# Compliant controller demos

ROS 2 Humble examples for [compliant_controllers](https://github.com/smihael/compliant_controllers).

| Robot family | ROS package | Gazebo | MuJoCo | Hardware |
|---|---|:---:|:---:| :---: |
| Franka FR3 / FER (Panda) | [`compliant_controllers_fr3`](compliant_controllers_fr3/) | [<img src="docs/previews/bare-gazebo.png" alt="Franka FR3 in Gazebo" width="112">](compliant_controllers_fr3/gazebo/) | [<img src="docs/previews/bare-mujoco.png" alt="Franka FR3 in MuJoCo" width="112">](compliant_controllers_fr3/mujoco/) | [<img src="docs/previews/fr3-real.png" alt="Real Franka FR3" width="112">](compliant_controllers_fr3/hardware.md) |
| KUKA LBR iiwa / Med | [`compliant_controllers_lbr`](compliant_controllers_lbr/) | [<img src="docs/previews/lbr-gazebo.png" alt="KUKA LBR iiwa14 in Gazebo" width="112">](compliant_controllers_lbr/gazebo/) | [<img src="docs/previews/lbr-mujoco.png" alt="KUKA LBR iiwa14 in MuJoCo" width="112">](compliant_controllers_lbr/mujoco/) | — |
| Universal Robots | [`compliant_controllers_ur`](compliant_controllers_ur/) | [<img src="docs/previews/ur-gazebo.png" alt="UR5e in Gazebo" width="112">](compliant_controllers_ur/gazebo/) | [<img src="docs/previews/ur-mujoco.png" alt="UR5e in MuJoCo" width="112">](compliant_controllers_ur/mujoco/) | — |
| Flexiv Rizon 4s | [`compliant_controllers_flexiv`](compliant_controllers_flexiv/) | [<img src="docs/previews/flexiv-gazebo.png" alt="Flexiv Rizon 4s in Gazebo" width="112">](compliant_controllers_flexiv/gazebo/) | [<img src="docs/previews/flexiv-mujoco.png" alt="Flexiv Rizon 4s in MuJoCo" width="112">](compliant_controllers_flexiv/mujoco/) | — |

[Add a robot platform](docs/add-a-robot.md) · [Viewer setup and troubleshooting](docs/troubleshooting.md)

## Examples

| Preview | Example |
|:---:|---|
| <img src="docs/previews/surface-gazebo.png" alt="FR3 over a sloped fixture" width="96"> | [Surface following in Gazebo](examples/surface_following/) |
| <img src="docs/previews/bare-gazebo.png" alt="FR3 in Gazebo" width="96"> | [SpaceMouse teleoperation](examples/spacemouse_teleop/) |
| <img src="docs/previews/fr3-rviz.png" alt="FR3 with the workspace guard in RViz" width="96"> | [Workspace guard in RViz](examples/workspace_guard/) |
| <img src="docs/previews/tcp-pivot.png" alt="Three FR3 wrist poses around a fixed TCP" width="96"> | [TCP pivot](compliant_controllers_tools/README.md) |
| <img src="docs/previews/kwr75b_hand_d405-wrist.png" alt="Kunwei, Hand and D405" width="96"> | [FR3 tool assemblies](compliant_controllers_fr3/#tool-presets) |

<details>
<summary>FR3 assembly examples</summary>

These are six examples. Other combinations depend on the robot and the installed tool descriptions.

Use `assembly:=kwr75b,hand,d405` with `local.launch.xml`, `gazebo.launch.xml` or
`mujoco.launch.xml`. Select a frame with `tcp:=fr3_hand_tcp` or leave `tcp:=auto`.

| Flange and Hand | Kunwei | OnRobot |
|:---:|:---:|:---:|
| <img src="docs/previews/bare-wrist.png" alt="bare" width="112"><br>`bare` | <img src="docs/previews/kwr75b-wrist.png" alt="kwr75b" width="112"><br>`kwr75b` | <img src="docs/previews/onrobot-wrist.png" alt="onrobot" width="112"><br>`onrobot` |
| <img src="docs/previews/hand-wrist.png" alt="hand" width="112"><br>`hand` | <img src="docs/previews/kwr75b_hand_d405-wrist.png" alt="kwr75b,hand,d405" width="112"><br>`kwr75b,hand,d405` | <img src="docs/previews/onrobot_robotiq-wrist.png" alt="onrobot,robotiq" width="112"><br>`onrobot,robotiq` |

</details>

[Add a tool in your own ROS package](docs/add-a-tool.md)

## ROS 2 workspace

Choose a robot from the table and install its robot description and simulator dependencies.
For FR3, see [dependency setup](compliant_controllers_fr3/#prepare-dependencies).

From the workspace root, install the shared dependencies and build the selected package.
Skip `vcs import` if the controller sources are already in `src/`.

```bash
source /opt/ros/humble/setup.bash
robot=fr3  # fr3, flexiv, lbr or ur
demos=src/compliant_controllers_demos
vcs import src < "$demos/controllers.repos"
rosdep install --from-paths src/{compliant_controllers,compliant_controllers_msgs,ros2_control_robot_dynamics} \
  "$demos"/compliant_controllers_{gz,mujoco} --ignore-src \
  --skip-keys "compliant_controllers_tools mujoco_ros2_control mujoco_ros2_control_msgs" -y
colcon build --packages-up-to "compliant_controllers_$robot" --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

Use the Gazebo or MuJoCo link in the table for model generation and launch commands.

## Docker

With Docker Engine and Compose v2, build the shared image once from the
repository root.

```bash
docker build -t compliant-controllers:humble-desktop-full .
```

Set your UID and GID in each terminal that runs Compose.
From the repository root, start the UR5e in Gazebo with

```bash
export USER_UID="$(id -u)" USER_GID="$(id -g)"
cd compliant_controllers_ur/gazebo
docker compose up --build -d --wait
```

Stop the simulation with `docker compose down` in the same directory.
For a window, follow the [viewer guide](docs/troubleshooting.md#open-a-viewer).

For tools, [prepare the dependencies](compliant_controllers_fr3/#prepare-dependencies)
and run `compliant_controllers_tools/build-demo.bash "$DEPS"` from the repository root.
Set `ASSEMBLY` and `TCP` and add `--profile tools` before `up`.
For Robotiq, also [build its image](compliant_controllers_fr3/#docker-and-compose)
and add `--profile robotiq`.

The shared image uses the `dev` branches in [controllers.repos](controllers.repos).
To build from local commits, run [`./build-image.sh`](build-image.sh) from the repository root.
It reads the three sibling repositories from `CONTROLLER_SRC` (default `..`).
