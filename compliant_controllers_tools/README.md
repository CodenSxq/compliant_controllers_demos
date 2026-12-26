# TCP pivot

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

## Local RealSense cameras

Build the shared `camera` target from the repository root with the existing
dependencies directory (`DEPS`).

```bash
docker build --build-context "dependencies=$DEPS" --target camera \
  -f compliant_controllers_tools/Dockerfile -t compliant-controllers:camera .
cd compliant_controllers_tools
```

Set `USER_UID`, `USER_GID` and the viewer's `ROS_DOMAIN_ID` in the local
`.env`. Use `rs-enumerate-devices -s` for `D405_SERIAL` and `D435_SERIAL`.
The USB path identifier may differ from the SDK serial. D405 still accepts
`CAMERA_SERIAL` when `D405_SERIAL` is unset.

- Set `D405_DEVICE` to its `/dev/v4l/by-id/` path without `-video-indexN`.
- For D435/D435i, inspect `ls -l /dev/v4l/by-path/`. Set `D435_DEVICE` to
  the common prefix, e.g. `/dev/v4l/by-path/pci-0000:00:14.0-usb-0:5:1`.
  Verify suffixes `.0-video-index0` through `.0-video-index3` for depth
  and `.3-video-index0` and `.3-video-index1` for color. Update the prefix
  if you move the camera to a different USB port.

Run `docker compose --profile cameras up -d` to start both cameras and
`docker compose --profile cameras stop` to stop them together.
For one camera, use `docker compose up -d d405` and `docker compose stop d405`,
or substitute `d435`. The D405 service was previously named `camera`.
Stop the old service before upgrading if it is still running.
View `/camera/d405/color/image_raw` and `/camera/d435/color/image_raw` in
rqt_image_view. D435 publishes internal camera frames only by default.

## Dual Xense fingertips

Use a sibling [xense_tac_driver checkout](https://github.com/RLCL-EIT/xense_tac_driver/tree/e113408785f08f27a5b1dcc973be347c3267bfa3)
at the linked revision. Extract the [Linux x86-64 SDK 0.2.0](https://github.com/XenseRobotics/xensesdk-cpp/releases/tag/v_0.2.0)
outside Git. The build verifies the SDK manifest and uses the local Humble
base image. Keep the resulting image local because it contains the vendor runtime.

From compliant_controllers_tools, set XENSE_LEFT_SERIAL and XENSE_RIGHT_SERIAL
in the ignored .env alongside USER_UID, USER_GID and ROS_DOMAIN_ID. Use the
host video group for VIDEO_GID (default 44). Set XENSE_USB_GID to the numeric
group owning the Xense USB devices (for example, `getent group xense | cut -d: -f3`).
Both USB devices must share that group. The GPU service needs NVIDIA Container Toolkit, Vulkan,
Docker Compose with GPU support and host udev records.

```bash
./build-xense.bash /absolute/path/to/extracted/sdk
# Keep both fingertips unloaded through startup.
docker compose up -d xense
docker compose logs -f xense
docker compose stop xense
```

Each process warms up for 30 SDK reads and automatically calibrates once
on startup. Keep the fingers unloaded until both session calibration messages
appear. Starting an already running service leaves the reference unchanged.
Use `docker compose restart xense` to warm up and calibrate again.

Compose maps the two OG capture interfaces by their serial-based V4L2 by-id
paths. A restricted entrypoint creates matching video aliases inside the
container, then switches to USER_UID and USER_GID before launching ROS.
USB bus access uses the host device permissions. After replugging, use
`docker compose up -d --force-recreate xense` to refresh the mappings.
The two processes publish rectify, force, force_norm and force_resultant
under /xense/left and /xense/right.

### Joint hardware check

Start the cameras as above. Check for an existing /ft_sensor/wrench publisher
first. Only run `docker compose up -d kunwei` if the sensor has no active driver.
Use the same ROS domain, host network and host IPC for the subscriber.
Run from compliant_controllers_tools with ROS_DOMAIN_ID exported as in .env.

```bash
docker run --rm -i --network host --ipc host -u "$(id -u):$(id -g)" \
  -e HOME=/tmp -e ROS_DOMAIN_ID compliant-controllers:xense \
  python3 -u - < ../tests/check_tools_live.py
```

The check expects a single publisher for each of eleven topics, two 30 Hz
color cameras and a common 20-second interval. The camera and Xense publishers
use a 64 MiB Fast DDS shared memory segment for large images and keep UDPv4
available. This check covers same-host delivery. It does not qualify remote
throughput, hardware synchronization or physical force accuracy.
