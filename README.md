# compliant_controllers_demos

ROS 2 Humble demos for `compliant_controllers`. Select a package to open its setup guide.

## Robot demos

| Robot | Gazebo | MuJoCo |
|---|:---:|:---:|
| Franka FR3 | [<img src="docs/previews/bare-gazebo.png" alt="Franka FR3 in Gazebo" width="112"><br>fr3_gz_sim](fr3_gz_sim/) · 1 | [<img src="docs/previews/bare-mujoco.png" alt="Franka FR3 in MuJoCo" width="112"><br>fr3_mujoco_sim](fr3_mujoco_sim/) · 4 |
| KUKA LBR iiwa14 | [<img src="docs/previews/lbr-gazebo.png" alt="KUKA LBR iiwa14 in Gazebo" width="112"><br>lbr_gz_sim](lbr_gz_sim/) · 2 | [<img src="docs/previews/lbr-mujoco.png" alt="KUKA LBR iiwa14 in MuJoCo" width="112"><br>lbr_mujoco_sim](lbr_mujoco_sim/) · 5 |
| UR5e | [<img src="docs/previews/ur-gazebo.png" alt="UR5e in Gazebo" width="112"><br>ur_gz_sim](ur_gz_sim/) · 3 | [<img src="docs/previews/ur-mujoco.png" alt="UR5e in MuJoCo" width="112"><br>ur_mujoco_sim](ur_mujoco_sim/) · 6 |
| Flexiv Rizon 4s | [<img src="docs/previews/flexiv-gazebo.png" alt="Flexiv Rizon 4s in Gazebo" width="112"><br>flexiv_gz_sim](flexiv_gz_sim/) · 7 | [<img src="docs/previews/flexiv-mujoco.png" alt="Flexiv Rizon 4s in MuJoCo" width="112"><br>flexiv_mujoco_sim](flexiv_mujoco_sim/) · 8 |

Previews show static simulator models. Numbers are default ROS domain IDs. Set `ROS_DOMAIN_ID` to override them.

## Use cases

| Preview | Task | Package | Domain |
|:---:|---|---|---|
| <img src="docs/previews/surface-gazebo.png" alt="Probe and sloped fixture in Gazebo" width="78"> | Follow a curved surface in Gazebo | [Surface following notebook](examples/surface_following/) | 1 |
| <img src="docs/previews/bare-gazebo.png" alt="FR3 teleoperation model in Gazebo" width="78"> | Teleoperate the Cartesian controller | [SpaceMouse](examples/spacemouse_teleop/) | 31 |
| <img src="docs/previews/bare-mujoco.png" alt="FR3 arm model in MuJoCo" width="78"> | Run the FR3 arm | [Hardware bringup](fr3_real/) | 11 |
| <img src="docs/previews/kwr75b_hand_d405-wrist.png" alt="Kunwei, Hand and D405 in MuJoCo" width="78"> | Choose an FR3 tool assembly | [FZI presets](fr3_tools/) | 191 mock, 11 hardware |

<details>
<summary>FR3 tool presets in MuJoCo</summary>

Use `local.launch.py assembly:=kwr75b_hand_d405`. The D405 body is a simplified box.

| Bare and Hand | Kunwei | Other tools |
|:---:|:---:|:---:|
| <img src="docs/previews/bare-wrist.png" alt="bare in MuJoCo" width="112"><br>`bare` | <img src="docs/previews/kwr75b-wrist.png" alt="kwr75b in MuJoCo" width="112"><br>`kwr75b` | <img src="docs/previews/onrobot-wrist.png" alt="onrobot in MuJoCo" width="112"><br>`onrobot` |
| <img src="docs/previews/hand-wrist.png" alt="hand in MuJoCo" width="112"><br>`hand` | <img src="docs/previews/kwr75b_hand-wrist.png" alt="kwr75b hand in MuJoCo" width="112"><br>`kwr75b_hand` | <img src="docs/previews/robotiq-wrist.png" alt="robotiq in MuJoCo" width="112"><br>`robotiq` |
| <img src="docs/previews/hand_d405-wrist.png" alt="hand d405 in MuJoCo" width="112"><br>`hand_d405` | <img src="docs/previews/kwr75b_hand_d405-wrist.png" alt="kwr75b hand d405 in MuJoCo" width="112"><br>`kwr75b_hand_d405` | <img src="docs/previews/onrobot_robotiq-wrist.png" alt="onrobot robotiq in MuJoCo" width="112"><br>`onrobot_robotiq` |

</details>

## Build notes

The simulation packages install helpers from [`common/`](common/). During CMake configuration, demo packages
need to find a sibling `common/` directory.

Native build example:

```bash
colcon build --packages-select fr3_gz_sim
```

## Docker quickstart

Build the shared controller image once from the `compliant_controllers_demos` directory:

```bash
docker build -t compliant-controllers:humble-desktop-full .
```

The build imports the `dev` branches from [`controllers.repos`](controllers.repos).
For the FR3 demo revisions, run `vcs import src --input src/compliant_controllers_demos/repositories.yaml` from a fresh workspace containing this repository.
The demo commands use the `send_*.py` executables from
`compliant_controllers` 0.0.3. Rebuild the shared image when upgrading from
0.0.2. The image runs on ROS 2 Humble.
Build dependent images again after rebuilding it.

To build the shared image from the committed versions in your local workspace,
run this from the same directory:

```bash
(
  set -euo pipefail
  snapshot="$(mktemp -d)"
  trap 'rm -rf -- "$snapshot"' EXIT
  for package in compliant_controllers compliant_controllers_msgs ros2_control_robot_dynamics; do
    revision="$(git -C "../$package" rev-parse HEAD)"
    mkdir -p "$snapshot/src/$package"
    git -C "../$package" archive "$revision" | tar -x -C "$snapshot/src/$package"
    printf '%s %s\n' "$package" "$revision" >> "$snapshot/source-revisions.txt"
  done
  docker build --build-arg CONTROLLER_SOURCES=workspace-sources \
    --build-context "controller_workspace=$snapshot" \
    -t compliant-controllers:humble-desktop-full .
)
```

From any simulation demo directory:

```bash
docker compose up --build
```

For a one-shot Cartesian command smoke test:

```bash
docker compose --profile demo up
```

Once the simulation is healthy, the `demo` service sends a single command to
move the end effector 5 mm along the robot base frame's positive X axis
from its current position, keeping the target Y, Z, and orientation unchanged.
The arm should make a small movement and then hold the new target pose.
