# Add a tool

From your workspace root, create a description package for the geometry and
TCPs. Launch any hardware driver separately.

```bash
ros2 pkg create --destination-directory src --build-type ament_cmake my_tools
mkdir -p src/my_tools/{config,urdf}
```

In `src/my_tools/config/assemblies.yaml`, list the default TCP first.

```yaml
probe:
  urdf: probe.urdf.xacro
  tips: [probe_tcp]
```

`src/my_tools/urdf/probe.urdf.xacro` attaches the tool to the supplied flange.
This example places the TCP 100 mm along its Z axis.

```xml
<robot name="probe" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <link name="$(arg parent)"/>
  <link name="probe_tcp"/>
  <joint name="probe_mount" type="fixed">
    <parent link="$(arg parent)"/>
    <child link="probe_tcp"/>
    <origin xyz="0 0 0.1"/>
  </joint>
</robot>
```

In **`CMakeLists.txt`**, add `install(DIRECTORY config urdf DESTINATION share/${PROJECT_NAME})`
before `ament_package()`. Include `meshes` if used. Declare any Xacro dependencies in
`package.xml`.

From the workspace root, build and preview the tool.

```bash
colcon build --packages-select my_tools
source install/setup.bash
export TOOL_ASSEMBLY_PACKAGE=my_tools
ros2 launch compliant_controllers_fr3 local.launch.xml assembly:=probe tcp:=probe_tcp
```

Use the same arguments with `gazebo.launch.xml` or `mujoco.launch.xml`.
Source the package and set the environment variable wherever the model and
controller run. Use a unique assembly name and keep `ros2_control` out of the tool Xacro.
