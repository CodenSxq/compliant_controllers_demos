ARG BASE_IMAGE=compliant-controllers:humble-desktop-full
ARG ROBOTIQ_BASE_IMAGE=ros:humble-ros-core
ARG ROBOTIQ_BUILD_IMAGE=robotiq-sdk
ARG ROBOTIQ_RUNTIME_IMAGE=robotiq-runtime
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
RUN --mount=from=dependencies,target=/deps \
    --mount=type=bind,source=compliant_controllers_tools/repositories.yaml,target=/tools/repositories.yaml \
    --mount=type=bind,source=compliant_controllers_tools/scripts/prepare.py,target=/tools/scripts/prepare.py \
    python3 /tools/scripts/prepare.py /deps --install xense \
    && install -d -m 1777 /tmp/.xensesdk /tmp/.xensesdk/cache \
    && cp /tools/repositories.yaml /tools-repositories.yaml
# Explicitly include the nested interface package so colcon builds it first.
RUN source /opt/ros/humble/setup.bash \
    && revision=$(python3 -c 'import yaml; print(yaml.safe_load(open("/tools-repositories.yaml"))["repositories"]["xense_tac_driver"]["version"])') \
    && [[ $revision =~ ^[0-9a-f]{40}$ ]] \
    && MAKEFLAGS=-j3 colcon build --paths src/xense_tac_driver src/xense_tac_driver/xense_msgs \
        --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
        -DXenseSDK_DIR=/opt/xensesdk/lib/cmake/XenseSDK -DDRIVER_COMMIT="$revision"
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

FROM robotiq-runtime AS robotiq-sdk
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake python3-colcon-common-extensions ros-humble-ament-cmake

# Override the two image args for offline builds with local Humble images.
FROM ${ROBOTIQ_BUILD_IMAGE} AS robotiq-build
USER root
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
WORKDIR /tools_ws
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY --from=dependencies parallel_gripper_controller src/parallel_gripper_controller
COPY --from=dependencies robotiq_description src/robotiq_description
COPY --from=dependencies serial src/serial
COPY --from=dependencies robotiq_driver src/robotiq_driver
COPY --from=dependencies robotiq_controllers src/robotiq_controllers
RUN source /opt/ros/humble/setup.bash && colcon build --merge-install \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

FROM ${ROBOTIQ_RUNTIME_IMAGE} AS robotiq
WORKDIR /tools_ws
COPY --from=robotiq-build /tools_ws/install/ install/
COPY compliant_controllers_tools/entrypoint.sh /tool-entrypoint
ENTRYPOINT ["/tool-entrypoint"]
CMD ["ros2", "pkg", "list"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

FROM base AS camera
RUN --mount=from=dependencies,target=/deps \
    --mount=type=bind,source=compliant_controllers_tools/repositories.yaml,target=/tools/repositories.yaml \
    --mount=type=bind,source=compliant_controllers_tools/scripts/prepare.py,target=/tools/scripts/prepare.py \
    python3 /tools/scripts/prepare.py /deps --install camera \
    && cp /tools/repositories.yaml /tools-repositories.yaml
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py

# Model assets only. Driver containers are built separately.
FROM base AS demo
RUN --mount=from=dependencies,target=/deps \
    --mount=type=bind,source=compliant_controllers_tools/docker/install-fzi.bash,target=/install-fzi.bash \
    bash /install-fzi.bash
COPY --from=descriptions /share /models/share
ENV AMENT_PREFIX_PATH=/models
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
