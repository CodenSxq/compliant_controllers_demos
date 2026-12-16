# Compliant controller demos

ROS 2 Humble examples for [compliant_controllers](https://github.com/smihael/compliant_controllers).

| Robot | ROS package | Gazebo | MuJoCo |
|---|---|:---:|:---:|
| Franka FR3 | [`compliant_controllers_fr3`](compliant_controllers_fr3/) | [<img src="docs/previews/bare-gazebo.png" alt="Franka FR3 in Gazebo" width="112">](compliant_controllers_fr3/gazebo/)<br>`ROS_DOMAIN_ID=1` | [<img src="docs/previews/bare-mujoco.png" alt="Franka FR3 in MuJoCo" width="112">](compliant_controllers_fr3/mujoco/)<br>`ROS_DOMAIN_ID=4` |
| KUKA LBR iiwa14 | [`compliant_controllers_lbr`](compliant_controllers_lbr/) | [<img src="docs/previews/lbr-gazebo.png" alt="KUKA LBR iiwa14 in Gazebo" width="112">](compliant_controllers_lbr/gazebo/)<br>`ROS_DOMAIN_ID=2` | [<img src="docs/previews/lbr-mujoco.png" alt="KUKA LBR iiwa14 in MuJoCo" width="112">](compliant_controllers_lbr/mujoco/)<br>`ROS_DOMAIN_ID=5` |
| UR5e | [`compliant_controllers_ur`](compliant_controllers_ur/) | [<img src="docs/previews/ur-gazebo.png" alt="UR5e in Gazebo" width="112">](compliant_controllers_ur/gazebo/)<br>`ROS_DOMAIN_ID=3` | [<img src="docs/previews/ur-mujoco.png" alt="UR5e in MuJoCo" width="112">](compliant_controllers_ur/mujoco/)<br>`ROS_DOMAIN_ID=6` |
| Flexiv Rizon 4s | [`compliant_controllers_flexiv`](compliant_controllers_flexiv/) | [<img src="docs/previews/flexiv-gazebo.png" alt="Flexiv Rizon 4s in Gazebo" width="112">](compliant_controllers_flexiv/gazebo/)<br>`ROS_DOMAIN_ID=7` | [<img src="docs/previews/flexiv-mujoco.png" alt="Flexiv Rizon 4s in MuJoCo" width="112">](compliant_controllers_flexiv/mujoco/)<br>`ROS_DOMAIN_ID=8` |

Select a screenshot for launch instructions. Set `ROS_DOMAIN_ID` to override
the Compose defaults. See [viewer setup and troubleshooting](docs/troubleshooting.md)
for X11, Wayland and ROS discovery.

## Examples

| Model | Example | ROS_DOMAIN_ID |
|:---:|---|---|
| <img src="docs/previews/surface-gazebo.png" alt="FR3 simulation" width="72"> | [Surface following in Gazebo](examples/surface_following/) | 1 |
| <img src="docs/previews/bare-gazebo.png" alt="FR3 simulation" width="72"> | [SpaceMouse teleoperation](examples/spacemouse_teleop/) | 31 |
| | [Workspace guard and FR3 Cartesian example](examples/workspace_guard/) | |
| <img src="docs/previews/bare-mujoco.png" alt="FR3 simulation" width="72"> | [FR3 hardware and RViz](compliant_controllers_fr3/hardware.md) | 11 |
| <img src="docs/previews/kwr75b_hand_d405-wrist.png" alt="FR3 simulation" width="72"> | [FR3 tool presets](compliant_controllers_fr3/) | 191 (mock), 11 (hardware) |

<details>
<summary>FR3 tool presets in MuJoCo</summary>

Use `local.launch.xml assembly:=kwr75b,hand,d405`. The D405 body is a simplified box.

| Bare and Hand | Kunwei | Other tools |
|:---:|:---:|:---:|
| <img src="docs/previews/bare-wrist.png" alt="bare in MuJoCo" width="112"><br>`bare` | <img src="docs/previews/kwr75b-wrist.png" alt="kwr75b in MuJoCo" width="112"><br>`kwr75b` | <img src="docs/previews/onrobot-wrist.png" alt="onrobot in MuJoCo" width="112"><br>`onrobot` |
| <img src="docs/previews/hand-wrist.png" alt="hand in MuJoCo" width="112"><br>`hand` | <img src="docs/previews/kwr75b_hand-wrist.png" alt="kwr75b hand in MuJoCo" width="112"><br>`kwr75b,hand` | <img src="docs/previews/robotiq-wrist.png" alt="robotiq in MuJoCo" width="112"><br>`robotiq` |
| <img src="docs/previews/hand_d405-wrist.png" alt="hand d405 in MuJoCo" width="112"><br>`hand,d405` | <img src="docs/previews/kwr75b_hand_d405-wrist.png" alt="kwr75b hand d405 in MuJoCo" width="112"><br>`kwr75b,hand,d405` | <img src="docs/previews/onrobot_robotiq-wrist.png" alt="onrobot robotiq in MuJoCo" width="112"><br>`onrobot,robotiq` |

</details>

## ROS 2 workspace

Run the UR5e in Gazebo from a workspace with this repository at
`src/compliant_controllers_demos`. Skip `vcs import` if the controller sources are present.

```bash
source /opt/ros/humble/setup.bash
vcs import src < src/compliant_controllers_demos/controllers.repos
rosdep install --from-paths src/{compliant_controllers,compliant_controllers_msgs,ros2_control_robot_dynamics,compliant_controllers_demos/compliant_controllers_{ur,gz,mujoco}} \
  --ignore-src --skip-keys "compliant_controllers_tools mujoco_ros2_control mujoco_ros2_control_msgs" -y
colcon build --packages-up-to compliant_controllers_ur --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
export ROS_DOMAIN_ID=3
ros2 launch compliant_controllers_ur gazebo.launch.xml model:=ur5e
```

For a local FR3 preview, see [FR3 workspace setup](compliant_controllers_fr3/#prepare-dependencies).

## Docker

With Docker Engine and Compose v2, build the shared image once from the
repository root.

```bash
docker build -t compliant-controllers:humble-desktop-full .
```

[compose.sh](compose.sh) runs Compose with your terminal’s UID and GID.
For plain `docker compose`, first run `export USER_UID="$(id -u)" USER_GID="$(id -g)"`.
From the repository root, start the UR5e in Gazebo with

```bash
cd compliant_controllers_ur/gazebo
../../compose.sh up --build -d --wait
```

Stop the simulation with `../../compose.sh down` in the same directory.
For a window, follow the [viewer guide](docs/troubleshooting.md#open-a-viewer).

The shared image uses the `dev` branches in [controllers.repos](controllers.repos).
To build from local commits, run [`./build-image.sh`](build-image.sh) from the repository root.
It reads the three sibling repositories from `CONTROLLER_SRC` (default `..`).

## Simulator tools

All four arms accept `tools:=` in Gazebo and MuJoCo. Choose one sensor
(`kwr75b` or `onrobot`), one gripper (`hand` or `robotiq`), or both.
Add `d405` for a camera model. Leave the built-in gripper off.

For Docker, [prepare the dependencies](compliant_controllers_fr3/#prepare-dependencies)
and build the tool images from the repository root. The Robotiq build is
independent of the arm and simulator images.

```bash
compliant_controllers_tools/build-demo.bash "$DEPS"
docker build --build-context dependencies="$DEPS" --target robotiq \
  -f compliant_controllers_tools/Dockerfile -t compliant-controllers:robotiq .
```

With FZI and the [tool descriptions](compliant_controllers_fr3/#prepare-dependencies)
installed, try a UR5e with a sensor and gripper in a sourced workspace.

```bash
ros2 launch compliant_controllers_ur gazebo.launch.xml tools:=onrobot,robotiq headless:=false
```

The controller uses the gripper TCP by default, then the sensor or camera
frame if no gripper is present. Use `tool_tcp:=` to select another mounted tip.
These models supply frames for control and visualization. They do not simulate
contact forces, payload dynamics or camera images.

## TCP pivot

Preview the pivot and gains of a running Cartesian impedance controller.
For the FR3 Hand, specify the controller namespace and TCP.

```bash
ros2 run compliant_controllers_tools tcp_pivot.py --namespace /fr3 --frame fr3_hand_tcp
```

The namespace defaults to `/`. Omit `--frame` to use the active pivot.
A mismatched frame stops the command. Select the TCP at bringup.
`--send` holds the measured position with zero rotational stiffness and damping.
The gains persist. Use `--reset --send` to restore the configured initial gains
at the current pose.
