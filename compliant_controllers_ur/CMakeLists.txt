cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_ur)
find_package(ament_cmake REQUIRED)

set(model_args ur5e "UR5E" base_link tool0
  "['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']")
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/gazebo")
  find_package(compliant_controllers_gz REQUIRED)
  install_gazebo_demo(${model_args})
endif()
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/mujoco")
  find_package(compliant_controllers_mujoco REQUIRED)
  install_mujoco_demo(${model_args})
endif()

ament_package()
