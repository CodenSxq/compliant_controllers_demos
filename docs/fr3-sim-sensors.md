# FR3 wrist sensors in simulation

The [Gazebo](../compliant_controllers_fr3/gazebo/) and
[MuJoCo](../compliant_controllers_fr3/mujoco/) demos can display the tool
meshes in the simulator viewer, publish aligned RGB and depth, and estimate the
free-space reaction of the tool on the wrist. These simulated topics share
hardware names. Use a separate ROS domain with no hardware nodes or other
sensor publishers. The feature is off by default.

## Docker

### MuJoCo with Docker

The [MuJoCo demo](../compliant_controllers_fr3/mujoco/) uses a site-specific
override for sensors. A fresh checkout supports the native ROS 2 procedure
below. For Docker, supply a local override with these settings:

- Set `FR3_SIM_SENSORS=true` on both `tools` and `fr3-mujoco`. Mount the
  Tools image's `models` subdirectory read-only at `/models` in `fr3-mujoco`
  and include it in `AMENT_PREFIX_PATH`.
- For the lab assembly, mount the merged workcell install read-only at
  `/workcell` in both services. Add it to both prefix paths and set
  `FR3_ASSEMBLY_PACKAGE=rlcl_workcell`. Make the simulator's Franka and FR3
  description packages available to Tools for Xacro expansion.

If your local `.env` selects `docker-compose.yml:compose.lab.local.yml` via
`COMPOSE_FILE` and both images are available locally, run from the MuJoCo
directory:

```bash
docker compose --profile tools config --quiet
docker compose --profile tools up --no-build --pull never -d --wait
```

### Gazebo with Docker

Build [demo-tools](../README.md#docker) and the Gazebo simulator image
from this checkout. The overlays use Docker read-only image
mounts with subpaths. They require a Compose client and engine that support
that feature. In `compliant_controllers_fr3/gazebo` run

```bash
export USER_UID="$(id -u)" USER_GID="$(id -g)"
export ASSEMBLY=kwr75b,hand,d405 TCP=fr3_hand_tcp
docker compose --profile tools -f docker-compose.yml -f compose.sensors.yaml up -d --wait
```

The built-in preset includes the KWR75B, adapter, fixed Hand and D405 envelope.
To display the additional laboratory plate and camera holder meshes, build a
merged, non-symlink [FR3 workcell](https://github.com/RLCL-EIT/fr3-workcell)
install and use the following variant. Set the path to the directory containing
`share/rlcl_workcell`. Build the simulator image before starting Tools so its
Franka and FR3 packages are available for Xacro expansion.

```bash
export FR3_WORKCELL_INSTALL=/absolute/path/to/install
export ASSEMBLY=plate,kwr75b,hand,d405
docker compose --profile tools -f docker-compose.yml -f compose.sensors.yaml \
  -f compose.workcell.yaml up -d --wait
```

For a local viewer set `HEADLESS=false` and follow the
[display instructions](troubleshooting.md#x11-and-wayland). Use the same file list for `down`. Do not start a second
sensor preview on this domain.

## Native ROS 2

Source the installed arm and Tools packages, the sensor descriptions and the
selected simulator workspace. Set `FR3_SIM_SENSORS=true` before launching with
`assembly:=kwr75b,hand,d405 tcp:=fr3_hand_tcp`. For the lab variant also source
the workcell install, export `FR3_ASSEMBLY_PACKAGE=rlcl_workcell` and select
`assembly:=plate,kwr75b,hand,d405`. Keep `load_gripper` disabled.
The independent Tools publisher supplies the expanded URDF to the simulator.
The arm description and the seven control joints stay unchanged.

## Robotiq 2F-85 with Xense G1-WS

Build the workcell with `config/tcp_references.yaml` and `robotiq_xense_tcp`
as the first tip of the Robotiq assembly, then rebuild Tools and the chosen simulator.
Replace any old `TCP=robotiq_tcp` environment override. Use the workcell
mounts described above. Select the following values in place of the Hand preset.

```bash
export FR3_ASSEMBLY_PACKAGE=rlcl_workcell FR3_SIM_SENSORS=true
export ASSEMBLY=plate,kwr75b,robotiq,xense,d405 TCP=robotiq_xense_tcp
```

Enable **both** Compose profiles with `--profile tools --profile robotiq`.
The second starts the mock gripper. For native ROS use
`assembly:=plate,kwr75b,robotiq,xense,d405 tcp:=robotiq_xense_tcp` with the
mock controller dependencies installed. Keep the arm's built-in gripper off.

Display `/fr3/tools/robot_description` in RViz. The mock joint states drive
the two contact frames `left_xense_contact` and `right_xense_contact`.
Their nominal X separation is 85.714, 46.029 and 0.877 mm at 0, 0.4 and
0.8 rad. The TCP is the midpoint of the two distal fingertip ends at the
nominal closed limit (0.8 rad), with no pad compression. It stays fixed at
(0, -0.375, 181.126) mm in `robotiq_85_base_link`, or (0, -0.375, 232.626) mm
in `fr3_link8`, even when open. These are uncalibrated model values.
The controller keeps `fr3_link8` as its control frame and uses
`robotiq_xense_tcp` for compliance. Tools transforms the wrench to this same TCP.
The D405 fork defaults to 0°. Rotate the holder in the workcell Xacro
when the physical bracket changes and revisit the camera and load estimates.

Both simulator previews freeze the jaws at q=0 on the moving wrist. They
provide RGB-D and a free-space load estimate (986.2 g downstream, about
9.675 N at rest). Grasp contact and Xense tactile data are outside this model.
Run the wrist, camera and payload tests with the workcell environment enabled
to include this assembly in pytest.

### Check the closed TCP with FR3 Mock

In separate terminals with the same sourced workspace and isolated ROS domain,
export `ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=191 FR3_ASSEMBLY_PACKAGE=rlcl_workcell`.
Run the following commands separately, outside the simulator stack.

```bash
ros2 launch compliant_controllers_tools robotiq.launch.xml hardware:=mock namespace:=/fr3/robotiq
ros2 launch compliant_controllers_fr3 local.launch.xml hardware:=mock start_controller:=true \
  assembly:=plate,kwr75b,robotiq,xense,d405
ros2 run compliant_controllers_tools tcp_pivot.py --namespace /fr3 --frame robotiq_xense_tcp
```

The last command previews the active pivot without changing gains. In RViz,
display `/fr3/robot_description` and TF. Check that the TCP stays fixed
relative to the gripper base as the fingers move. The fingertip ends reach
the TCP's Z coordinate at 0.8 rad.

## Wrench conventions

The [KWR75 drawing](https://www.kunweitech.com/upload/20251011/202510111607579090.jpg)
shows +Z out of the raised tool face. Looking at that face the connector is
30 degrees from +X toward +Y. For the [KWR75B](https://www.kunweitech.com/products/866.html)
the body is 31.5 mm high. The model places `ft_sensor` at the center of that
face. The lab stack adds a 3 mm plate and 6 mm adapter, placing it 40.5 mm
along flange +Z, yawed 180 degrees relative to `fr3_link8`. The Hand TCP lies
another 95.9 mm along +Z. The drawing establishes the geometric convention.
Actual driver polarity and mounting require separate verification.

- `/fr3/tools/wrench` and `/ft_sensor/wrench` report force (N) and torque (N m)
  in `ft_sensor`.
- `/fr3/tools/wrench_tcp` and `/ft_sensor/wrench_tcp` report the same wrench
  about the selected TCP. The existing transformer rotates both vectors and
  adds the moment arm crossed with the rotated force.

The model uses downstream URDF inertias at zero finger displacement. It
differentiates timestamped sensor poses in the stationary base frame and
filters the derivatives. A 0.7126 kg Hand at rest produces about 6.99 N.
The camera mounts upstream of the sensor. Unknown masses, external contacts,
sensor noise, saturation and bias are omitted. Tool visuals do not change
the arm dynamics or add grasping contacts.

## Camera

The simulated pinhole camera uses `d405_preview_optical_frame` with +Z forward
and +Y down, approximate 58-degree vertical field of view and 640 by 480
pixels at a target of 8 Hz. It uses ideal rendered depth, without RealSense
stereo artifacts or hardware calibration.

| Topic | Message |
| --- | --- |
| `/camera/d405/color/image_raw` | RGB image |
| `/camera/d405/depth/image_rect_raw` | Float depth in metres |
| `/camera/d405/color/camera_info` | Color intrinsics |
| `/camera/d405/depth/camera_info` | Depth intrinsics |
