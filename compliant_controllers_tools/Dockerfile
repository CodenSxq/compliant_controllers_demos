ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
FROM ${BASE_IMAGE} AS base
USER root
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
WORKDIR /tools_ws
COPY compliant_controllers_tools/package.xml compliant_controllers_tools/CMakeLists.txt src/compliant_controllers_tools/
COPY compliant_controllers_tools/compliant_controllers_tools src/compliant_controllers_tools/compliant_controllers_tools
COPY compliant_controllers_tools/launch src/compliant_controllers_tools/launch
COPY compliant_controllers_tools/config src/compliant_controllers_tools/config
COPY compliant_controllers_tools/meshes src/compliant_controllers_tools/meshes
COPY compliant_controllers_tools/urdf src/compliant_controllers_tools/urdf
COPY compliant_controllers_tools/scripts src/compliant_controllers_tools/scripts
RUN source /opt/ros/humble/setup.bash && colcon build --cmake-args -DBUILD_TESTING=OFF
COPY compliant_controllers_tools/entrypoint.sh /tool-entrypoint
ENTRYPOINT ["/tool-entrypoint"]
CMD ["ros2", "pkg", "list"]

FROM base AS kunwei
COPY --from=dependencies kunwei_ft_driver src/kunwei_ft_driver
RUN source /opt/ros/humble/setup.bash && colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

FROM base AS onrobot
COPY --from=dependencies onrobot_ft_ros2 src/onrobot_ft_ros2
RUN source /opt/ros/humble/setup.bash && colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

FROM base AS robotiq
RUN --mount=from=dependencies,target=/deps \
    if [ -d /deps/debs/robotiq ]; then dpkg -i /deps/debs/robotiq/*.deb; else \
    apt-get update && apt-get install -y --no-install-recommends ros-humble-gripper-controllers \
    && rm -rf /var/lib/apt/lists/*; fi
COPY --from=dependencies robotiq_description src/robotiq_description
COPY --from=dependencies serial src/serial
COPY --from=dependencies robotiq_driver src/robotiq_driver
COPY --from=dependencies robotiq_controllers src/robotiq_controllers
RUN source /opt/ros/humble/setup.bash && colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

FROM base AS camera
RUN --mount=from=dependencies,target=/deps \
    if [ -d /deps/debs/camera ]; then dpkg -i /deps/debs/camera/*.deb; else \
    apt-get update && apt-get install -y --no-install-recommends ros-humble-realsense2-camera \
    && rm -rf /var/lib/apt/lists/*; fi
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

# Model assets only. Driver containers are built separately.
FROM base AS demo
RUN --mount=from=dependencies,target=/deps \
    --mount=type=bind,source=compliant_controllers_tools/docker/install-fzi.bash,target=/install-fzi.bash \
    bash /install-fzi.bash
COPY --from=descriptions /share /models/share
ENV AMENT_PREFIX_PATH=/models
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
