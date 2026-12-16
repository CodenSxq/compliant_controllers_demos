# Inspect a built image with docker run --rm --network none --entrypoint cat IMAGE /package-versions.tsv
ARG CONTROLLER_SOURCES=remote-sources
FROM osrf/ros:humble-desktop-full AS controller-deps

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=humble

ARG USERNAME=user
ARG USER_UID=1000
ARG USER_GID=1000

ARG UBUNTU_MIRROR
ARG ROS_MIRROR
RUN if [ -n "$UBUNTU_MIRROR" ]; then \
      sed -i -E "s#https?://(archive|security)[.]ubuntu[.]com/ubuntu#${UBUNTU_MIRROR%/}#g" /etc/apt/sources.list; \
    fi && \
    if [ -n "$ROS_MIRROR" ]; then \
      sed -i -E "s|https?://packages[.]ros[.]org/ros2/ubuntu|${ROS_MIRROR%/}|g" /etc/apt/sources.list.d/ros2.*; \
    fi

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-vcstool \
        python3-argcomplete \
        git \
        curl \
        sudo \
        build-essential \
        cmake \
        ros-dev-tools \
        mesa-utils

RUN apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-sdformat-urdf \
        ros-${ROS_DISTRO}-joint-state-publisher-gui \
        ros-${ROS_DISTRO}-ros2controlcli \
        ros-${ROS_DISTRO}-controller-interface \
        ros-${ROS_DISTRO}-hardware-interface-testing \
        ros-${ROS_DISTRO}-ament-cmake-clang-format \
        ros-${ROS_DISTRO}-ament-cmake-clang-tidy \
        ros-${ROS_DISTRO}-controller-manager \
        ros-${ROS_DISTRO}-ros2-control-test-assets \
        ros-${ROS_DISTRO}-hardware-interface \
        ros-${ROS_DISTRO}-control-msgs \
        ros-${ROS_DISTRO}-backward-ros \
        ros-${ROS_DISTRO}-generate-parameter-library \
        ros-${ROS_DISTRO}-realtime-tools \
        ros-${ROS_DISTRO}-joint-state-publisher \
        ros-${ROS_DISTRO}-joint-state-broadcaster \
        ros-${ROS_DISTRO}-joint-trajectory-controller \
        ros-${ROS_DISTRO}-xacro \
        ros-${ROS_DISTRO}-ur-description \
        ros-${ROS_DISTRO}-pinocchio \
        ros-${ROS_DISTRO}-eigenpy \
        libboost-python-dev

WORKDIR /controllers_ws

FROM controller-deps AS remote-sources
COPY controllers.repos /controllers_ws/controllers.repos
RUN mkdir -p src && vcs import src --input controllers.repos && \
    vcs export src --exact > sources.repos

FROM scratch AS controller_workspace
FROM controller-deps AS workspace-sources
COPY --from=controller_workspace /src/ /controllers_ws/src/
COPY --from=controller_workspace /source-revisions.txt /controllers_ws/source-revisions.txt

FROM ${CONTROLLER_SOURCES} AS controller-base
RUN rosdep install \
    --from-paths src \
    --ignore-src \
    --rosdistro ${ROS_DISTRO} \
    --dependency-types build \
    --dependency-types buildtool \
    -y

RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build \
    --cmake-args \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_TESTING=OFF"

RUN if ! getent group ${USER_GID} >/dev/null; then groupadd --gid ${USER_GID} ${USERNAME}; fi && \
    useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} && \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} && \
    chmod 0440 /etc/sudoers.d/${USERNAME} && \
    echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/${USERNAME}/.bashrc && \
    echo "source /controllers_ws/install/setup.bash" >> /home/${USERNAME}/.bashrc && \
    echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /home/${USERNAME}/.bashrc && \
    chown -R ${USER_UID}:${USER_GID} /home/${USERNAME} /controllers_ws

WORKDIR /controllers_ws

SHELL ["/bin/bash", "-c"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
