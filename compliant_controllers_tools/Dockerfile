ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
ARG ROBOTIQ_BASE_IMAGE=ros:humble-ros-core
FROM ${BASE_IMAGE} AS base
USER root
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
WORKDIR /tools_ws
COPY compliant_controllers_tools/package.xml compliant_controllers_tools/CMakeLists.txt src/compliant_controllers_tools/
COPY compliant_controllers_tools/compliant_controllers_tools src/compliant_controllers_tools/compliant_controllers_tools
COPY compliant_controllers_tools/launch src/compliant_controllers_tools/launch
COPY compliant_controllers_tools/config src/compliant_controllers_tools/config
COPY compliant_controllers_tools/urdf src/compliant_controllers_tools/urdf
COPY compliant_controllers_tools/scripts src/compliant_controllers_tools/scripts
RUN source /opt/ros/humble/setup.bash && colcon build --cmake-args -DBUILD_TESTING=OFF
COPY compliant_controllers_tools/entrypoint.sh /tool-entrypoint
ENTRYPOINT ["/tool-entrypoint"]
CMD ["ros2", "pkg", "list"]

FROM base AS xense
# Only copy verified SDK files, excluding any local calibration or recordings.
RUN --mount=from=xense_sdk,target=/sdk cd /sdk \
    && echo 'c71f22c8a9986d09a5cb21556cc9a486563ee4eadfe3567d8e2fc398b06fd8b5  SHA256SUMS' | sha256sum -c - \
    && sha256sum -c SHA256SUMS && test "$(cat VERSION)" = 0.2.0 \
    && mkdir /opt/xensesdk \
    && awk '$2 ~ /^(assets|env|include|lib)\// || $2 == "VERSION" {print $2}' SHA256SUMS \
       | xargs cp --parents -t /opt/xensesdk
COPY --from=xense_driver CMakeLists.txt package.xml src/xense_tac_driver/
COPY --from=xense_driver src src/xense_tac_driver/src
COPY --from=xense_driver launch src/xense_tac_driver/launch
RUN source /opt/ros/humble/setup.bash && colcon build --packages-select xense_tac_driver \
    --cmake-args -DXenseSDK_DIR=/opt/xensesdk/lib/cmake/XenseSDK -DCMAKE_BUILD_TYPE=Release
COPY compliant_controllers_tools/docker/xense-entrypoint.bash /xense-entrypoint
ENTRYPOINT ["/xense-entrypoint"]
CMD ["ros2", "pkg", "list"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

FROM base AS kunwei
COPY --from=dependencies kunwei_ft_driver src/kunwei_ft_driver
RUN source /opt/ros/humble/setup.bash && colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

FROM base AS onrobot
COPY --from=dependencies onrobot_ft_ros2 src/onrobot_ft_ros2
RUN source /opt/ros/humble/setup.bash && colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

FROM ${ROBOTIQ_BASE_IMAGE} AS robotiq-runtime
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
WORKDIR /tools_ws
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-controller-manager ros-humble-gripper-controllers \
    ros-humble-joint-state-broadcaster ros-humble-xacro \
    ros-humble-launch-ros ros-humble-launch-xml && rm -rf /var/lib/apt/lists/*

FROM robotiq-runtime AS robotiq-build
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake python3-colcon-common-extensions ros-humble-ament-cmake
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY --from=dependencies robotiq_description src/robotiq_description
COPY --from=dependencies serial src/serial
COPY --from=dependencies robotiq_driver src/robotiq_driver
COPY --from=dependencies robotiq_controllers src/robotiq_controllers
RUN source /opt/ros/humble/setup.bash && colcon build --merge-install \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

FROM robotiq-runtime AS robotiq
COPY --from=robotiq-build /tools_ws/install/ install/
COPY compliant_controllers_tools/entrypoint.sh /tool-entrypoint
ENTRYPOINT ["/tool-entrypoint"]
CMD ["ros2", "pkg", "list"]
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
