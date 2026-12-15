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
# Share only the Kunwei model assets with the arm. The driver has its own image.
COPY --from=dependencies kunwei_ft_driver/urdf /models/share/kunwei_ft_driver/urdf
COPY --from=dependencies kunwei_ft_driver/meshes /models/share/kunwei_ft_driver/meshes
RUN mkdir -p /models/share/ament_index/resource_index/packages && \
    touch /models/share/ament_index/resource_index/packages/kunwei_ft_driver
COPY --from=dependencies net_ft_description src/net_ft_description
COPY --from=dependencies robotiq_description src/robotiq_description
COPY fr3_demos/CMakeLists.txt fr3_demos/package.xml src/fr3_demos/
COPY fr3_demos/launch src/fr3_demos/launch
COPY fr3_demos/config src/fr3_demos/config
COPY fr3_demos/scripts src/fr3_demos/scripts
COPY fr3_demos/fr3_demos src/fr3_demos/fr3_demos
COPY fr3_kwr75b_d405/config src/fr3_kwr75b_d405/config
COPY fr3_kwr75b_d405/meshes src/fr3_kwr75b_d405/meshes
COPY fr3_kwr75b_d405/scripts/republish_tcp_wrench.py src/fr3_kwr75b_d405/scripts/
COPY fr3_kwr75b_d405/urdf src/fr3_kwr75b_d405/urdf
COPY fr3_onrobot/urdf src/fr3_onrobot/urdf
COPY fr3_onrobot_robotiq/urdf src/fr3_onrobot_robotiq/urdf
COPY fr3_robotiq/urdf src/fr3_robotiq/urdf
RUN source install/setup.bash && colcon build --packages-select net_ft_description \
    robotiq_description fr3_demos --cmake-args -DBUILD_TESTING=OFF
COPY fr3_demos/deploy/entrypoint.sh /fr3-entrypoint
ENTRYPOINT ["/fr3-entrypoint"]
CMD ["ros2", "launch", "fr3_demos", "local.launch.py", "component:=robot", "hardware:=preview"]
