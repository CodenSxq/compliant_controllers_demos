ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM scratch AS franka_source
FROM ${BASE_IMAGE}
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG MUJOCO_ROS2_CONTROL_REF
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /mujoco_ws
COPY compliant_controllers_mujoco/docker/install.sh /install-mujoco.sh
RUN bash /install-mujoco.sh

ENV MUJOCO_PYTHON=/opt/mujoco-model/bin/python MUJOCO_GL=egl
ARG FRANKA_DESCRIPTION_REF=2.7.0
RUN --mount=type=bind,from=franka_source,target=/franka-source \
    if [[ -f /franka-source/package.xml ]]; then \
      cp -a /franka-source/. src/franka_description; \
    else \
      git clone --depth 1 --branch ${FRANKA_DESCRIPTION_REF} \
        https://github.com/frankarobotics/franka_description.git src/franka_description; \
    fi
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    apt-get update && rosdep install -y --ignore-src --from-paths src/franka_description \
      --dependency-types build --dependency-types buildtool --dependency-types exec && \
    rm -rf /var/lib/apt/lists/* && \
    colcon build --packages-select franka_description --packages-ignore mujoco_3d_lidar \
      --cmake-args -DBUILD_TESTING=OFF
COPY tests/simulator_checks/ src/tests/simulator_checks/
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY compliant_controllers_mujoco/ src/compliant_controllers_mujoco/
COPY compliant_controllers_fr3/CMakeLists.txt compliant_controllers_fr3/package.xml src/compliant_controllers_fr3/
COPY compliant_controllers_fr3/urdf/ src/compliant_controllers_fr3/urdf/
COPY compliant_controllers_fr3/mujoco/ src/compliant_controllers_fr3/mujoco/
RUN source /controllers_ws/install/setup.bash && source install/setup.bash && \
    colcon build --packages-select compliant_controllers_tools compliant_controllers_mujoco compliant_controllers_fr3 --packages-ignore mujoco_3d_lidar --cmake-args -DBUILD_TESTING=OFF && \
    source install/setup.bash && \
    /opt/mujoco-model/bin/python src/compliant_controllers_fr3/mujoco/scripts/generate_model.py \
      --output install/compliant_controllers_fr3/share/compliant_controllers_fr3/model

COPY compliant_controllers_mujoco/docker/mujoco-entrypoint.sh /fr3-mujoco-entrypoint.sh
ENTRYPOINT ["/fr3-mujoco-entrypoint.sh"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["bash", "-c", "exec ros2 launch compliant_controllers_fr3 mujoco.launch.xml headless:=${HEADLESS:-true} controller_name:=${CONTROLLER_NAME:-cartesian_impedance_controller}"]
