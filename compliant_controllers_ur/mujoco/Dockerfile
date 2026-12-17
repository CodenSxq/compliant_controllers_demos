ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG MUJOCO_ROS2_CONTROL_REF
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /mujoco_ws
COPY compliant_controllers_mujoco/docker/install.sh /install-mujoco.sh
RUN bash /install-mujoco.sh

ARG UR_DESCRIPTION_REF=2.13.0
RUN git clone --depth 1 --branch ${UR_DESCRIPTION_REF} \
    https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git src/ur_description
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select ur_description --packages-ignore mujoco_3d_lidar \
      --cmake-args -DBUILD_TESTING=OFF
COPY docker/simulator_checks/ src/docker/simulator_checks/
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY compliant_controllers_mujoco/ src/compliant_controllers_mujoco/
COPY compliant_controllers_ur/CMakeLists.txt compliant_controllers_ur/package.xml src/compliant_controllers_ur/
COPY compliant_controllers_ur/mujoco/ src/compliant_controllers_ur/mujoco/
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select compliant_controllers_tools compliant_controllers_mujoco compliant_controllers_ur --packages-ignore mujoco_3d_lidar --cmake-args -DBUILD_TESTING=OFF && \
    source install/setup.bash && \
    /opt/mujoco-model/bin/python src/compliant_controllers_ur/mujoco/scripts/generate_model.py \
      --output install/compliant_controllers_ur/share/compliant_controllers_ur/model

COPY compliant_controllers_mujoco/docker/mujoco-entrypoint.sh /ur-mujoco-entrypoint.sh
ENTRYPOINT ["/ur-mujoco-entrypoint.sh"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "exec ros2 launch compliant_controllers_ur mujoco.launch.xml headless:=${HEADLESS:-true} controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller}"]
