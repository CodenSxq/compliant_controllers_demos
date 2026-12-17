# Add a robot platform

For each controlled arm joint, the hardware or simulator must expose the
`ros2_control` [`effort` command interface](https://control.ros.org/humble/doc/ros2_controllers/effort_controllers/doc/userdoc.html)
for joint torque and the `position`, `velocity` and `effort` state interfaces.

Create an `ament_cmake` package named `compliant_controllers_<robot>` alongside
the other robot packages. The [LBR package](../compliant_controllers_lbr/) is a
compact example.

1. Declare the robot description, controller and simulator dependencies in
   [package.xml](../compliant_controllers_lbr/package.xml). Set the model name,
   ordered arm joints, base and flange in
   [CMakeLists.txt](../compliant_controllers_lbr/CMakeLists.txt).
2. Add controller YAML under each simulator’s `config/`. Match the joint order
   and frame names in the URDF. Set `tool_parent` to the flange and include
   [assembly.xml](../compliant_controllers_tools/launch/include/assembly.xml)
   for the shared `assembly` and `tcp` arguments.

| Simulator | Files to adapt | CMake helper |
|---|---|---|
| Gazebo | [gazebo.launch.xml](../compliant_controllers_lbr/gazebo/launch/gazebo.launch.xml) with the robot’s simulator bringup | `install_gazebo_demo` |
| MuJoCo | [mujoco.yaml](../compliant_controllers_lbr/mujoco/config/mujoco.yaml), [generate_model.py](../compliant_controllers_lbr/mujoco/scripts/generate_model.py) and [mujoco.launch.xml](../compliant_controllers_lbr/mujoco/launch/mujoco.launch.xml) | `install_mujoco_demo` |

Build with the [workspace instructions](../README.md#ros-2-workspace) using
your robot suffix. In simulation, check the joint states and flange transform
with `assembly:=bare`, then verify the TCP with a tool attached.
