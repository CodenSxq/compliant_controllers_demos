cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_ur)
find_package(ament_cmake REQUIRED)

find_package(compliant_controllers_tools REQUIRED)
install_simulators(ur5e "UR5E" base_link tool0
  "['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']")

ament_package()
