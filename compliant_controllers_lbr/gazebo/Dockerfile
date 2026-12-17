ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE}

ARG FRI_CLIENT_VERSION=1.15
ENV FRI_CLIENT_VERSION=${FRI_CLIENT_VERSION}

RUN apt-get -o Acquire::Retries=5 update && \
    apt-get -o Acquire::Retries=5 install -y --no-install-recommends libasio-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /lbr_ws
RUN git config --global http.version HTTP/1.1 && \
    mkdir -p src && \
    vcs import src --shallow --input \
      https://raw.githubusercontent.com/lbr-stack/lbr_fri_ros2_stack/humble/\
lbr_fri_ros2_stack/repos-fri-${FRI_CLIENT_VERSION}.yaml

COPY docker/simulator_checks/ src/docker/simulator_checks/
COPY compliant_controllers_gz/ src/compliant_controllers_gz/
COPY compliant_controllers_lbr/CMakeLists.txt compliant_controllers_lbr/package.xml src/compliant_controllers_lbr/
COPY compliant_controllers_lbr/gazebo/ src/compliant_controllers_lbr/gazebo/

SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/${ROS_DISTRO}/setup.bash && \
    source /controllers_ws/install/setup.bash && \
    rosdep update --rosdistro ${ROS_DISTRO} && \
    apt-get -o Acquire::Retries=5 update && \
    rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -y \
      --skip-keys "compliant_controllers_tools mujoco_ros2_control mujoco_ros2_control_msgs compliant_controllers_mujoco"

# Accessory drivers run in their own containers.
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
RUN source /controllers_ws/install/setup.bash && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "source /lbr_ws/install/setup.bash && exec ros2 launch compliant_controllers_lbr gazebo.launch.xml controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller} model:=${ROBOT_MODEL:-iiwa14} headless:=${HEADLESS:-false} show_rviz:=${SHOW_RVIZ:-false}"]
