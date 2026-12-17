# Real Franka FR3

Standalone ROS 2 Humble image for a real FR3, using the stock Franka description
and the Cartesian impedance controller (or optional joint impedance controller).
The robot and controller manager use namespace `/fr3`.

The image extends `compliant-controllers:fr3-control-base` from the repository root Dockerfile.
The FR3 build snapshots the committed controller, message and dynamics sources
from the local workspace.
It pins `franka_ros2` v2.4.0, libfranka 0.20.5, and
`franka_description` 2.7.0. The libfranka binary targets Ubuntu Jammy amd64.
Check that this stack matches the robot's installed system version before use.
The launch uses the upstream
[v2.4.0 bringup interface](https://github.com/frankarobotics/franka_ros2/blob/v2.4.0/franka_bringup/launch/franka.launch.py).

<img src="../docs/previews/fr3-rviz.png" alt="FR3 with a simulated Hand TCP inside the guard box in RViz" width="540">

## Mounted assemblies

Use [the tool presets](README.md) for FZI and the preset launches.
Its arm service includes this bringup with the mounted Xacro, then configures
the controller from the validated model. It replaces the standalone arm
service for that deployment.

To compare a saved Desk profile against that model, run
`ros2 run compliant_controllers_fr3 check_end_effector_config.py --model-node /fr3/fzi/mounted_model --profile PROFILE.json`.
Use `--urdf FILE --tcp LINK` instead of the node for a rendered URDF, or
`--state-topic /fr3/franka_robot_state_broadcaster/robot_state` instead of the file
profile to read one effective Franka state. The latter excludes external
payload. The checker uses zero finger displacement and flags missing inertials.
For the combined HEX and 2F-85 profile, specify `--tcp franka_desk_ee_tcp`.

## Configure locally

From this directory:

```bash
cp .env.example .env
```

Fill in `ROBOT_IP` locally with the FCI address.

Set your UID and GID in each Compose terminal.

```bash
export USER_UID="$(id -u)" USER_GID="$(id -g)"
```

The Compose `controllers` service defaults to logical CPU 27. Set `FRANKA_CPUSET`
in `.env` or the shell to use a different CPU or CPU range.

Real bringup prints a startup audit of CPU isolation, real-time limits, and the network link.
The 1 kHz loop selects the highest-numbered eligible online isolated CPU, or the highest
eligible online CPU if none are isolated. Use `control_cpu:=27` to select a specific CPU
or `control_cpu:=''` to use inherited affinity. For a standalone audit, run
`ros2 run compliant_controllers_fr3 rt_audit.py`.

The default ROS domain is 11. Set `ROS_DOMAIN_ID` to match your other ROS processes.

The host must provide real-time scheduling. Set `FRANKA_MEMLOCK` for the
control host; the image does not configure the host kernel.

## Validate or build without starting

After filling in `.env`, this only validates the configuration:

```bash
docker compose config --quiet
```

Build both images from the local workspace source checkouts and pinned Franka
releases. The script reuses local copies of the Franka release tags when present.

```bash
./build-image.sh
```

If the base is already built and you only changed this demo package, rebuild the
hardware image with:

```bash
docker compose build
```

## Controller startup

Compose starts the selected controller inactive by default. Set
`START_CONTROLLER=true` for activation at startup. Direct ROS launch retains
its default of `start_controller:=true`. Use `controller_name:=none` to skip
impedance controller setup. Set `LOAD_GRIPPER=true` for the stock Hand.

`CONTROL_FRAME` defaults to `fr3_link8`. Set `COMPLIANCE_FRAME` to a fixed
link in the loaded model, such as `fr3_hand_tcp` with the Hand mounted.
An empty value uses base axes.

## View the headless deployment from the workstation

Source the workstation workspace and run from this directory with the
deployment's ROS domain. The viewer reads the URDF from the robot state
publisher. Set `description_node` to override its real robot node name.

```bash
ros2 launch ./visualization/fr3_view.launch.xml ros_domain_id:=11 start_camera:=false
ros2 launch ./visualization/fr3_view.launch.xml target:=mujoco
```

Both targets use the same robot and TF layout. To load a custom layout, pass
`rviz_config:=/path/to/view.rviz`. Set its RobotModel topic to
`/fr3_view/robot_description` and its fixed frame to `fr3_link0`.

The MuJoCo view defaults to domain 4. The real view defaults to domain 42.
