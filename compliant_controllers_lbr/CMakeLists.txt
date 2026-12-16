cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_lbr)
find_package(ament_cmake REQUIRED)

set(model_args iiwa14 "IIWA14" lbr_link_0 lbr_link_ee
  "['lbr_A1', 'lbr_A2', 'lbr_A3', 'lbr_A4', 'lbr_A5', 'lbr_A6', 'lbr_A7']")
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/gazebo")
  find_package(compliant_controllers_gz REQUIRED)
  install_gazebo_demo(${model_args})
endif()
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/mujoco")
  find_package(compliant_controllers_mujoco REQUIRED)
  install_mujoco_demo(${model_args})
endif()

ament_package()
