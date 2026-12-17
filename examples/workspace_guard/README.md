# Workspace Guard

`workspace_guard` is a Python library for ROS 2 Humble. It checks measured and requested tool positions against an axis-aligned workspace. Robot-specific frames come from configuration, and command adapters supply the pose to check.

<img src="../../docs/previews/fr3-rviz.png" alt="FR3 in RViz" width="50%"> <img src="../../docs/previews/workspace-guard.png" alt="Franka Hand with its TCP inside the green 10 cm workspace cube in RViz" width="44%">

The green cube measures **10 × 10 × 10 cm**. The pink dot marks a simulated
Hand TCP. The orange ring marks the center of the bottom face. The guard
checks TCP positions only. Other parts of the hand can extend outside the box.

## Integration

- `workspace_guard.geometry.check_box` checks positions and clearance without ROS.
- `workspace_guard.admission.WorkspaceAdmission` adds TF, timestamp, and optional Range checks. Call `evaluate_pose(header, target_frame, pose)` with the original timestamp and source frame, the controlled tool frame, and the requested pose. The method returns an admission decision and a reason.

Adapters own the ROS command type, service, subscriptions, and forwarding policy. The FR3 adapter in this package shows how to integrate a CartesianCommand service and relay.

## Configuration

Set the `box_file` startup parameter to a JSON file with these fields:

| Field | Meaning |
| --- | --- |
| `reference_frame` | TF frame in which the box is defined |
| `tcp_frame` | TF frame of the controlled tool |
| `min_xyz_m` | Lower X, Y, and Z bounds in meters |
| `max_xyz_m` | Upper X, Y, and Z bounds in meters |

Use `clearance_m` to inset the box and `max_age_s` to limit sample age. For optional proximity checks, enable `use_range_sensor` and configure `range_topic`, `range_frame`, and `min_range_clearance_m`. Guard parameters are set at startup.

## FR3 Cartesian example

The [example box](config/fixed_box.json) spans −10 to +90 mm along world Z.
To view it with a running FR3 Hand model, run the following commands in
separate terminals from this directory on the same ROS domain.

```sh
python3 scripts/show_workspace config/fixed_box.json
rviz2 -d config/workspace_cube.rviz
```

From the root of a sourced Humble workspace with `compliant_controllers_msgs` available, build the package.

```sh
colcon build --packages-select workspace_guard
source install/local_setup.bash
```

Run the guard on the same ROS domain as the robot model.
```sh
ros2 run workspace_guard guard_node
```

The default is check-only. A full JSON CartesianCommand can be checked with
`ros2 run workspace_guard check_command command.json`. The file must contain the original fresh stamp. For per-cycle checks use the persistent ROS service
`/fr3_workspace_guard/check_command` of type `workspace_guard/srv/CheckCommand`. The stdio MCP tool is `check_fr3_command`. Use a Python environment with `mcp` installed and the ROS workspace sourced.

```sh
python3 "$(ros2 pkg prefix workspace_guard)/lib/workspace_guard/guard_mcp"
```

By default the allowed range is the fixed world-frame cube. TF provides the measured TCP. To enable an additional physical proximity sensor, set use_range_sensor:=true and set the node parameters range_topic and range_frame to the real calibrated Range source. Missing or stale data vetoes forwarding. The fresh range acts as a proximity veto in every direction, and its sensor frame must resolve into world at acquisition. A single range reading describes only its sensor beam. The default 50 mm threshold, 2 mm box-edge margin and 0.1 s freshness limit are development settings. Verify these against the actual sensor mounting and stopping response.

To route a command producer, remap its outgoing /fr3/cartesian_command to /fr3_workspace_guard/proposed_command. Only the relay should publish to /fr3/cartesian_command. After verifying routing and any enabled proximity sensor, forwarding_enabled:=true enables forwarding while ~/OK_10cm3 exists. Direct producers bypass the relay. A rejected command is dropped; the controller may continue applying an earlier target, twist or force. This layer screens the measured TCP and requested TCP position. It cannot enforce a physical stop or contain all moving links.

## Local tests

From a sourced workspace, set `EXAMPLE` to this package directory. Run the admission tests directly or with `colcon test --packages-select workspace_guard`. The DDS test uses synthetic TF, synthetic Range, and a mock controller topic. Run both modes from a writable directory.

```sh
python3 "$EXAMPLE/tests/test_admission.py"
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=196 python3 "$EXAMPLE/tests/test_isolated_ros.py"
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=196 python3 "$EXAMPLE/tests/test_isolated_ros.py" --sensor
```

Guard parameters are startup-only. The CLI accepts `--service` or reads `FR3_WORKSPACE_GUARD_SERVICE`. The MCP adapter inherits the same environment variable.
