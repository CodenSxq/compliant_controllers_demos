> **Deprecated.** Use [fr3_demos](../fr3_demos/README.md) and its `local.launch.py assembly:=kwr75b_hand_d405` preset. The legacy launch below retains its original hardware defaults.

# FR3 with KWR75B

FR3 demo with a Kunwei KWR75B force/torque sensor, a 6 mm ISO 9409-1-50-4 adapter, a Franka Hand and a D405 holder.
The sensor geometry and acquisition launch come from `kunwei_ft_driver`.
The FR3, KWR75B, Hand and D405 holder have separate Xacro definitions. Bringup
assembles the selected stack into one URDF for TF, RViz and the controller.

## Install

Build from the workspace root after installing the ROS dependencies:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/compliant_controllers_demos/fr3_kwr75b_d405 --ignore-src -r -y
colcon build --packages-up-to fr3_kwr75b_d405 --symlink-install
source install/setup.bash
```

## Run

Preview the assembly without hardware connections:

```bash
ros2 launch fr3_kwr75b_d405 bringup.launch.py mode:=view start_sensor:=false start_camera:=false
```

Select the tools with `tool_stack`. The default is `kwr75b,hand,d405`.
Other supported stacks are `none`, `kwr75b`, `hand`, `kwr75b,hand`, and
`hand,d405`. With the KWR75B, the fork-shaped D405 holder bolts to the robot
side of the platform plate. The `hand,d405` stack uses the Hand-mounted holder.
The Hand uses the stock flange mount when the KWR75B is absent. The legacy `tool:=none` option still
selects `kwr75b,hand`. Bringup starts drivers only for tools in the selected
stack, subject to the individual driver flags.

```bash
ros2 launch fr3_kwr75b_d405 bringup.launch.py mode:=view tool_stack:=hand,d405 start_camera:=false
```

## Frames and drivers

The full assembly places the Hand TCP 136.4 mm along flange Z with −45° yaw.
Without the 3 mm platform (`kwr75b,hand`), the offset is 133.4 mm.
Use `publish_world:=false` when another publisher provides the world transform.
The camera fork rotates about TCP Z with `camera_fork_angle_deg`. The default
is 0° on the +X side. The optical frame is a CAD estimate. Supply calibrated
`camera_mount_xyz` and `camera_mount_rpy` for measurements.

The sensor and camera drivers default to enabled when mounted, including in
view mode. The Hand driver defaults to real mode only. With the sensor and
Hand mounted, `/ft_sensor/wrench_tcp` includes the moment-arm correction.
Optional `zero_sensor:=true` uses the current load as the software baseline.

The default control frame is `fr3_link8`. The shared [FR3 bringup](../fr3_demos/hardware.md)
accepts `control_frame`, `compliance_frame` and `start_controller`.
Run `python3 tests/check_mounting.py` from this package to check the mesh
alignment and TCP offline. The illustrative Hand screws exceed the modeled
thread depth by 2 mm.
