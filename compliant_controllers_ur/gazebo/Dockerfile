ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE}

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ur-simulation-gz \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ur_ws
COPY common/ src/common/
COPY compliant_controllers_gz/ src/compliant_controllers_gz/
COPY compliant_controllers_ur/CMakeLists.txt compliant_controllers_ur/package.xml src/compliant_controllers_ur/
COPY compliant_controllers_ur/gazebo/ src/compliant_controllers_ur/gazebo/
SHELL ["/bin/bash", "-c"]
RUN source /controllers_ws/install/setup.bash && \
    colcon build --packages-select compliant_controllers_gz compliant_controllers_ur \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
RUN --mount=type=bind,source=common/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "source /ur_ws/install/setup.bash && exec ros2 launch compliant_controllers_ur ur_gz.launch.xml ur_type:=${UR_TYPE:-ur5e} gazebo_gui:=${SHOW_GAZEBO_GUI:-true} launch_rviz:=${SHOW_RVIZ:-false}"]
