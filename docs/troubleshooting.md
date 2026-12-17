# Simulator display and troubleshooting

## Open a viewer

Run the commands in the directory containing the demo's `docker-compose.yml`.
Build the [shared Docker image](../README.md#docker) first. In each Compose terminal, run

```bash
export USER_UID="$(id -u)" USER_GID="$(id -g)"
```

### X11 and Wayland

On Wayland the containers use XWayland. Open a terminal in the graphical
session and check `echo "$DISPLAY"`. If it is empty, enable XWayland or run
headless. Keep the display chosen by the desktop, even if it differs from `:0`.

The simulator runs as your terminal user. If X11 denies access, allow that user for this session.

```bash
xhost +si:localuser:"$(id -un)"
```

**FR3, LBR and UR Gazebo** already mount the X11 socket. The SpaceMouse and
surface-following examples use the same setup.

```bash
export HEADLESS=false
docker compose up --build -d
```

For RViz alongside Gazebo on FR3, LBR or UR, also set `SHOW_RVIZ=true`.

### Local X11 override for MuJoCo and Flexiv Gazebo

Save this example as `compose.x11.local.yml` next to the demo's
`docker-compose.yml`. Git ignores this local file. Replace `ur-mujoco` with
the simulator service from `docker compose config --services` if needed
(`fr3-mujoco`, `lbr-mujoco`, `flexiv-mujoco` or `flexiv-gazebo`).

```yaml
services:
  ur-mujoco:
    environment:
      HEADLESS: "false"
      DISPLAY: "${DISPLAY:?Open a terminal in your graphical session}"
      QT_X11_NO_MITSHM: "1"
      LIBGL_ALWAYS_SOFTWARE: "0"
    volumes:
      - /tmp/.X11-unix:/tmp/.X11-unix:rw
    devices:
      - /dev/dri/renderD128:/dev/dri/renderD128
```

Check `ls /dev/dri/renderD*` and adjust the device path for your GPU.
For software rendering, remove the `devices` section and set
`LIBGL_ALWAYS_SOFTWARE` to `"1"`.

```bash
export COMPOSE_FILE=docker-compose.yml:compose.x11.local.yml
docker compose up --build -d --wait
```

MuJoCo can also display RViz with the robot model, grid and base and tip axes.
With the override above, run `SHOW_RVIZ=true docker compose up -d --wait`.
Set `HEADLESS: "true"` in the override to open only RViz. Both windows are
independent and RViz defaults to off.

### Stop the viewer

When finished, stop the containers and revoke the display access you granted.

```bash
docker compose down
unset HEADLESS COMPOSE_FILE
xhost -si:localuser:"$(id -un)"
```

### No window or a blank window

- **Cannot open display** — Run Compose as your desktop user. Check that
  `DISPLAY` is set and `/tmp/.X11-unix` contains the corresponding socket.
- **Qt picks Wayland for a local ROS launch** — Prefix the native Gazebo or
  RViz command with `QT_QPA_PLATFORM=xcb` to use XWayland. For example, try
  `QT_QPA_PLATFORM=xcb rviz2` from a sourced ROS terminal.
- **The window opens but rendering fails** — For a native viewer, try
  `LIBGL_ALWAYS_SOFTWARE=1 rviz2` to check whether the GPU driver is involved.
- **No desktop on the simulator host** — Run
  `HEADLESS=true docker compose -f docker-compose.yml up -d`. For FR3, open [RViz on a workstation](../compliant_controllers_fr3/hardware.md#view-the-headless-deployment-from-the-workstation).

## ROS nodes cannot see the simulator

Set `ROS_DOMAIN_ID` in each ROS terminal to match the running simulator.
Check the Compose defaults for [Franka](../compliant_controllers_fr3/README.md),
[KUKA](../compliant_controllers_lbr/README.md), [Universal Robots](../compliant_controllers_ur/README.md)
or [Flexiv](../compliant_controllers_flexiv/README.md).

Shell variables and the local `.env` file can override those defaults.
For FR3 MuJoCo, `MUJOCO_ROS_DOMAIN_ID` takes precedence over `ROS_DOMAIN_ID`.
Run `docker compose config | grep ROS_DOMAIN_ID` in the simulator directory
to check the resolved settings.

Run `docker compose ps` and `docker compose logs --tail 50` in the demo
directory. In a sourced ROS terminal, use `ros2 topic list` to find the arm's
joint state topic. LBR Gazebo publishes under `/lbr`.

A healthy container confirms that the controllers are running. If a UR arm
oscillates at rest, inspect its joint states before sending a command.
