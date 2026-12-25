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
