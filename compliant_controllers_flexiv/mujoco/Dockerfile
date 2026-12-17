ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG MUJOCO_ROS2_CONTROL_REF
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /mujoco_ws
COPY compliant_controllers_mujoco/docker/install.sh /install-mujoco.sh
RUN bash /install-mujoco.sh

ARG FLEXIV_DESCRIPTION_REF=f33331a7f75b9a25ec903674595ddfebbe1fb998
RUN git init src/flexiv_description && \
    git -C src/flexiv_description remote add origin https://github.com/flexivrobotics/flexiv_description.git && \
    git -C src/flexiv_description fetch --depth 1 origin ${FLEXIV_DESCRIPTION_REF} && \
    git -C src/flexiv_description checkout FETCH_HEAD
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select flexiv_description --packages-ignore mujoco_3d_lidar \
      --cmake-args -DBUILD_TESTING=OFF
COPY docker/simulator_checks/ src/docker/simulator_checks/
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY compliant_controllers_mujoco/ src/compliant_controllers_mujoco/
COPY compliant_controllers_flexiv/CMakeLists.txt compliant_controllers_flexiv/package.xml src/compliant_controllers_flexiv/
COPY compliant_controllers_flexiv/mujoco/ src/compliant_controllers_flexiv/mujoco/
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select compliant_controllers_tools compliant_controllers_mujoco compliant_controllers_flexiv --packages-ignore mujoco_3d_lidar --cmake-args -DBUILD_TESTING=OFF && \
    source install/setup.bash && \
    /opt/mujoco-model/bin/python src/compliant_controllers_flexiv/mujoco/scripts/generate_model.py \
      --output install/compliant_controllers_flexiv/share/compliant_controllers_flexiv/model

COPY compliant_controllers_mujoco/docker/mujoco-entrypoint.sh /flexiv-mujoco-entrypoint.sh
ENTRYPOINT ["/flexiv-mujoco-entrypoint.sh"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "exec ros2 launch compliant_controllers_flexiv mujoco.launch.xml headless:=${HEADLESS:-true} controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller}"]
