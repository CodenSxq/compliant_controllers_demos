ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE}

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ur-simulation-gz \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ur_ws
COPY docker/simulator_checks/ src/docker/simulator_checks/
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY compliant_controllers_gz/ src/compliant_controllers_gz/
COPY compliant_controllers_ur/CMakeLists.txt compliant_controllers_ur/package.xml src/compliant_controllers_ur/
COPY compliant_controllers_ur/gazebo/ src/compliant_controllers_ur/gazebo/
SHELL ["/bin/bash", "-c"]
RUN source /controllers_ws/install/setup.bash && \
    colcon build --packages-select compliant_controllers_tools compliant_controllers_gz compliant_controllers_ur \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "source /ur_ws/install/setup.bash && exec ros2 launch compliant_controllers_ur gazebo.launch.xml controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller} model:=${ROBOT_MODEL:-ur5e} headless:=${HEADLESS:-false} show_rviz:=${SHOW_RVIZ:-false}"]
