cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_lbr)
find_package(ament_cmake REQUIRED)

find_package(compliant_controllers_tools REQUIRED)
install_simulators(iiwa14 "IIWA14" lbr_link_0 lbr_link_ee
  "['lbr_A1', 'lbr_A2', 'lbr_A3', 'lbr_A4', 'lbr_A5', 'lbr_A6', 'lbr_A7']")

ament_package()
