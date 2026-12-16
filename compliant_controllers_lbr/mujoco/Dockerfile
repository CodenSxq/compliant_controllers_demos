ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG MUJOCO_ROS2_CONTROL_REF
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /mujoco_ws
COPY compliant_controllers_mujoco/docker/install.sh /install-mujoco.sh
RUN bash /install-mujoco.sh

ARG LBR_DESCRIPTION_REF=52f816bd59cbd2390efc890cca0ad61389e4ccb3
RUN git init /tmp/lbr-stack && \
    git -C /tmp/lbr-stack remote add origin https://github.com/lbr-stack/lbr_fri_ros2_stack.git && \
    git -C /tmp/lbr-stack fetch --depth 1 origin ${LBR_DESCRIPTION_REF} && \
    git -C /tmp/lbr-stack checkout FETCH_HEAD && \
    mv /tmp/lbr-stack/lbr_description src/lbr_description && rm -rf /tmp/lbr-stack
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select lbr_description --packages-ignore mujoco_3d_lidar \
      --cmake-args -DBUILD_TESTING=OFF
COPY docker/simulator_checks/ src/docker/simulator_checks/
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY compliant_controllers_mujoco/ src/compliant_controllers_mujoco/
COPY compliant_controllers_lbr/CMakeLists.txt compliant_controllers_lbr/package.xml src/compliant_controllers_lbr/
COPY compliant_controllers_lbr/mujoco/ src/compliant_controllers_lbr/mujoco/
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select compliant_controllers_tools compliant_controllers_mujoco compliant_controllers_lbr --packages-ignore mujoco_3d_lidar --cmake-args -DBUILD_TESTING=OFF && \
    source install/setup.bash && \
    /opt/mujoco-model/bin/python src/compliant_controllers_lbr/mujoco/scripts/generate_model.py \
      --output install/compliant_controllers_lbr/share/compliant_controllers_lbr/model

COPY compliant_controllers_mujoco/docker/mujoco-entrypoint.sh /lbr-mujoco-entrypoint.sh
ENTRYPOINT ["/lbr-mujoco-entrypoint.sh"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "exec ros2 launch compliant_controllers_lbr mujoco.launch.xml headless:=${HEADLESS:-true} controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller}"]
