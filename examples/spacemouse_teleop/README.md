# SpaceMouse teleoperation

Move or twist the SpaceMouse cap to move the simulated end effector.
Releasing it holds the current target.

## Franka simulation with Docker

Run `export USER_UID="$(id -u)" USER_GID="$(id -g)"` in each Compose terminal.
Build the [shared image](../../README.md#docker), then run
`docker compose build franka-gazebo` in the [FR3 Gazebo directory](../../compliant_controllers_fr3/gazebo/).
Follow the [display setup](../../docs/troubleshooting.md#x11-and-wayland)
for a local window. The simulation and teleoperation use ROS domain 31.

Identify the device in a host terminal.

```bash
grep -H SpaceMouse /sys/class/hidraw/hidraw*/device/uevent
```

From this directory, replace `/dev/hidraw3` with the device you found.

```bash
export SPACEMOUSE_DEVICE=/dev/hidraw3
docker compose up --build -d
```

Stop both containers with `docker compose down`.

## Native ROS workspace

Requires `compliant_controllers_msgs` and `spacemouse_publisher` from
[franka_spacemouse](https://github.com/frankarobotics/franka_spacemouse),
with its device setup completed.

Build from your sourced ROS workspace:

```bash
colcon build --symlink-install --packages-select spacemouse_teleop
source install/setup.bash
```

Launch the robot or simulation independently, then start teleop with the same
ROS domain and robot namespace:

```bash
ros2 launch spacemouse_teleop bringup.launch.xml
```

List available options with `--show-args`.
