cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_flexiv)
find_package(ament_cmake REQUIRED)

set(model_args rizon4s "Rizon 4s" base_link flange
  "['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7']")
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/gazebo")
  find_package(compliant_controllers_gz REQUIRED)
  install_gazebo_demo(${model_args})
endif()
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/mujoco")
  find_package(compliant_controllers_mujoco REQUIRED)
  install_mujoco_demo(${model_args})
endif()

ament_package()
