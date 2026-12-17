ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-gz-ros2-control ros-${ROS_DISTRO}-ros-gz \
      libgl1-mesa-dri libglx-mesa0 && rm -rf /var/lib/apt/lists/*
WORKDIR /flexiv_ws
ARG FLEXIV_DESCRIPTION_REF=f33331a7f75b9a25ec903674595ddfebbe1fb998
RUN mkdir -p src && git init src/flexiv_description && \
    git -C src/flexiv_description remote add origin https://github.com/flexivrobotics/flexiv_description.git && \
    git -C src/flexiv_description fetch --depth 1 origin ${FLEXIV_DESCRIPTION_REF} && \
    git -C src/flexiv_description checkout FETCH_HEAD
RUN source /controllers_ws/install/setup.bash && \
    colcon build --packages-select flexiv_description --cmake-args -DBUILD_TESTING=OFF
COPY docker/simulator_checks/ src/docker/simulator_checks/
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY compliant_controllers_gz/ src/compliant_controllers_gz/
COPY compliant_controllers_flexiv/CMakeLists.txt compliant_controllers_flexiv/package.xml src/compliant_controllers_flexiv/
COPY compliant_controllers_flexiv/gazebo/ src/compliant_controllers_flexiv/gazebo/
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select compliant_controllers_tools compliant_controllers_gz compliant_controllers_flexiv --cmake-args -DBUILD_TESTING=OFF && \
    source install/setup.bash && \
    python3 src/compliant_controllers_flexiv/gazebo/scripts/generate_gazebo_model.py --output install/compliant_controllers_flexiv/share/compliant_controllers_flexiv/gazebo_model
COPY compliant_controllers_flexiv/gazebo/docker-entrypoint.sh /flexiv-gazebo-entrypoint.sh
ENTRYPOINT ["/flexiv-gazebo-entrypoint.sh"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "exec ros2 launch compliant_controllers_flexiv gazebo.launch.xml controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller} headless:=${HEADLESS:-true}"]
