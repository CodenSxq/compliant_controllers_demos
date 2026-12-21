ARG FRANKA_IMAGE=compliant-controllers:fr3-real
FROM ${FRANKA_IMAGE}
USER root
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
WORKDIR /fr3_ws
# Overlay the pinned controllers even when the existing base predates GetControllerState.
COPY --from=dependencies compliant_controllers_msgs src/compliant_controllers_msgs
COPY --from=dependencies ros2_control_robot_dynamics src/ros2_control_robot_dynamics
COPY --from=dependencies compliant_controllers src/compliant_controllers
RUN source /controllers_ws/install/setup.bash && MAKEFLAGS=-j3 colcon build \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
# Mount sensor descriptions without installing the drivers.
COPY --from=dependencies onrobot_ft_ros2/urdf /models/share/onrobot_ft_ros2/urdf
COPY --from=dependencies kunwei_ft_driver/urdf /models/share/kunwei_ft_driver/urdf
COPY --from=dependencies kunwei_ft_driver/meshes /models/share/kunwei_ft_driver/meshes
RUN mkdir -p /models/share/ament_index/resource_index/packages && \
    touch /models/share/ament_index/resource_index/packages/{kunwei_ft_driver,onrobot_ft_ros2}
COPY --from=dependencies net_ft_description src/net_ft_description
COPY --from=dependencies realsense2_description src/realsense2_description
COPY --from=dependencies robotiq_description src/robotiq_description
COPY compliant_controllers_tools/ src/compliant_controllers_tools/
COPY compliant_controllers_fr3/CMakeLists.txt compliant_controllers_fr3/package.xml src/compliant_controllers_fr3/
COPY compliant_controllers_fr3/launch src/compliant_controllers_fr3/launch
COPY compliant_controllers_fr3/config src/compliant_controllers_fr3/config
COPY compliant_controllers_fr3/scripts src/compliant_controllers_fr3/scripts
COPY compliant_controllers_fr3/compliant_controllers_fr3 src/compliant_controllers_fr3/compliant_controllers_fr3
COPY compliant_controllers_fr3/urdf src/compliant_controllers_fr3/urdf
COPY compliant_controllers_fr3/visualization src/compliant_controllers_fr3/visualization
RUN source install/setup.bash && colcon build --packages-select compliant_controllers_tools net_ft_description \
    realsense2_description robotiq_description compliant_controllers_fr3 --cmake-args -DBUILD_TESTING=OFF
COPY compliant_controllers_fr3/deploy/entrypoint.sh /fr3-entrypoint
ENTRYPOINT ["/fr3-entrypoint"]
RUN --mount=type=bind,source=compliant_controllers_tools/docker/record_versions.py,target=/record_versions.py python3 /record_versions.py
CMD ["ros2", "launch", "compliant_controllers_fr3", "local.launch.xml", "component:=robot", "hardware:=preview"]
