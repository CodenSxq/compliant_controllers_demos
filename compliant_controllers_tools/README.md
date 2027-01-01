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

## Build local sensor images

[repositories.yaml](repositories.yaml) pins the shared D405/D435 Debian packages
(Jammy amd64), Xense driver commit, SDK 0.4.1 and TensorRT 10.13.3.9.
Install Python 3 with
PyYAML, Git, curl and dpkg. With the Humble base image available locally,
run from the repository root.

```bash
TOOLS=compliant_controllers_tools
python3 "$TOOLS/scripts/prepare.py"
for target in camera xense; do
  docker build --network none --build-context "dependencies=$PWD/$TOOLS/.deps" \
    --target "$target" -f "$TOOLS/Dockerfile" -t "compliant-controllers:$target" .
done
cd "$TOOLS"
```

Use `--target camera` or `--target xense` on the preparation command for one
image and build only that target. Use `--sdk-archive /path/to/sdk.tar.gz`
for an existing vendor archive. The script exports the pinned Git object
from a sibling xense_tac_driver checkout if available, otherwise it fetches
that commit without modifying the checkout.

Xense preparation downloads the NVIDIA TensorRT CU12 Linux x86-64 wheel
(about 3 GiB). For offline preparation place the pinned wheel with its
original filename under `.deps/xense/`. The image extracts only the
Linux runtime and builder libraries and needs no host TensorRT installation.

Keep .deps and the vendor image local. Preparation and image builds both
verify SHA-256. Move a damaged file aside before preparing again. Images
retain the pins in /tools-repositories.yaml and installed versions in
/package-versions.tsv. For driver updates, hash the output of
`git -c tar.umask=0002 archive --format=tar REV CMakeLists.txt package.xml cmake include launch meshes rviz src urdf xense_msgs`
in the driver checkout. Update the digest and revision together.

FR3 deployments with a source-only dependencies directory can still build
the camera target online. It retrieves the same pinned packages when
debs/camera is absent. Prepopulate that directory with
`python3 scripts/prepare.py "$DEPS" --target camera` for offline use.

### Offline Xense verification

The Xense target builds the nested xense_msgs package before the publisher.
The publisher reports the pinned commit in its calibration message. To
exercise both modes without device access, run from the repository root
with the matching sibling driver checkout and the image just built.

```bash
revision=$(python3 -c 'import yaml; print(yaml.safe_load(open("compliant_controllers_tools/repositories.yaml"))["repositories"]["xense_tac_driver"]["version"])')
docker run --rm --network none --ipc private --shm-size 512m --pull never \
  --user "$(id -u):$(id -g)" --tmpfs /work:mode=1777,exec \
  -e HOME=/work -e TMPDIR=/work -e DRIVER_COMMIT="$revision" \
  -v "$PWD/../xense_tac_driver/test:/driver/test:ro" \
  compliant-controllers:xense python3 -B /driver/test/check_offline.py
```

## Wired DDS for RealSense and Xense

Set `DDS_IP` in this directory's `.env` to the **local** IPv4 address
of the connected Ethernet adapter, for example `DDS_IP=192.168.1.25`.
Check it with `ip -br -4 addr`. Run `docker compose up -d d405 d435 xense`
to apply the setting to all three sensors, or name only the services you use.
The startup script runs inside the existing Humble images with Python and
`psutil`. An invalid address, a disconnected link or a wireless adapter
stops startup. Leaving the value empty preserves unrestricted UDP discovery.

Fast DDS uses the selected address for UDPv4 and retains the 64 MiB shared
memory transport. Traffic addressed to the same host can traverse loopback.
Recreate affected services after changing the adapter or IP. Other tools
and separately launched subscribers have their own DDS settings.

## Local RealSense cameras

Set `USER_UID`, `USER_GID` and the viewer's `ROS_DOMAIN_ID` in the local
`.env`. Use `rs-enumerate-devices -s` for `D405_SERIAL` and `D435_SERIAL`.
The USB path identifier may differ from the SDK serial. D405 still accepts
`CAMERA_SERIAL` when `D405_SERIAL` is unset.

- Set `D405_DEVICE` to its `/dev/v4l/by-id/` path without `-video-indexN`.
- For D435i (USB `8086:0b3a`), install the rule below to keep the same
  device prefix across USB ports. Run once per host from this directory
  with the D435i connected and its camera service stopped.

  ```bash
  sudo install -m 0644 udev/99-realsense-d435i.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules
  sudo udevadm trigger --settle --subsystem-match=video4linux --property-match=ID_MODEL_ID=0b3a
  ls -l /dev/realsense/d435i-*
  ```

  Set `D435_DEVICE=/dev/realsense/d435i-<USB_SERIAL>` in `.env`, using
  the prefix before `.0-video-index0` in the listing. Keep the SDK serial
  in `D435_SERIAL`. The rule distinguishes the two interfaces that reuse
  indices 0 and 1. Expect six distinct video nodes per camera. After
  reconnecting, use `docker compose up -d --force-recreate d435` to refresh
  the container's device mappings.
- For D435 or D435i without the rule, inspect `ls -l /dev/v4l/by-path/`. Set `D435_DEVICE` to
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

## Robotiq 2F-85

Both mock and serial launches use the official Robotiq controller with
`control_msgs/action/ParallelGripperCommand`. The FR3 Action endpoint is
`/fr3/robotiq/robotiq_gripper_controller/gripper_cmd`. Pass only the hardware,
namespace and serial port settings. Remove previous mode flags and rebuild
the Robotiq image before upgrading. See the [offline checks](../tests/README.md#robotiq-2f-85-on-humble).

## Dual Xense fingertips

Before setting Robotiq grip force, review the [G1-WS force ranges and contact examples](https://github.com/RLCL-EIT/xense_tac_driver/blob/main/README.md#g1-ws-force-ranges).

From compliant_controllers_tools, set XENSE_LEFT_SERIAL and XENSE_RIGHT_SERIAL
in the ignored .env alongside USER_UID, USER_GID and ROS_DOMAIN_ID. Use the
host video group for VIDEO_GID (default 44). Set XENSE_USB_GID to the numeric
group owning the Xense USB devices (for example, `getent group xense | cut -d: -f3`).
Both USB devices must share that group. The GPU service needs NVIDIA Container Toolkit, Vulkan,
Docker Compose with GPU support and host udev records.

```bash
# Keep both fingertips unloaded through startup.
docker compose up -d xense
docker compose logs -f xense
docker compose stop xense
```

The default rollout mode publishes [`force` and `force_resultant`](https://github.com/RLCL-EIT/xense_tac_driver/blob/main/README.md#g1-ws-force-outputs).
Check each publisher's `accel_info` for `"backend":"tensorrt"`. If TensorRT
is unavailable the SDK logs a fallback reason and uses NCNN with Vulkan.
Allow time for the first engine build before recording. Compose persists
the SDK cache in the local `xense-engine-cache` volume across recreations.
Keep it private to this deployment and use the same USER_UID for restarts.
For capture without force inference, use
`XENSE_CAPTURE_ONLY=true docker compose up -d xense`. To return to rollout,
set the variable to `false` and repeat the command. Change modes between
recordings only. Compose recreates the service and recalibrates both fingers.

Each process warms up for 30 SDK reads and automatically calibrates once
on startup. Keep the fingers unloaded until both session calibration messages
appear. Starting an already running service leaves the reference unchanged.
Use `docker compose restart xense` to warm up and calibrate again.

Compose maps the two OG capture interfaces by their serial-based V4L2 by-id
paths. A restricted entrypoint creates matching video aliases inside the
container, then switches to USER_UID and USER_GID before launching ROS.
USB bus access uses the host device permissions. After replugging, use
`docker compose up -d --force-recreate xense` to refresh the mappings.
Both modes publish rectify and metadata under /xense/left and /xense/right
with body frames `left_xense` and `right_xense`. Each publisher exports its
runtime to a private temporary directory on tmpfs, publishes it once on
its calibration topic (reliable, transient local, depth 1), and removes
the temporary export. Use a trusted ROS domain because late subscribers
can also receive the calibration data and device serial.

In a graphical ROS shell with the same domain and the
driver installed, run `ros2 launch xense_tac_driver visualize.launch.py`
to view both images and a fixed pair of G1-WS models. The preview uses
isolated TF topics and does not start another capture session.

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

The check expects a single publisher for each of nine topics, two 30 Hz
color cameras and a common 20-second interval. The camera and Xense publishers
use a 64 MiB Fast DDS shared memory segment for large images and keep UDPv4
available. This check covers same-host delivery. It does not qualify remote
throughput, hardware synchronization or physical force accuracy.
