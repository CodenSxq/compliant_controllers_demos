cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_flexiv)
find_package(ament_cmake REQUIRED)

find_package(compliant_controllers_tools REQUIRED)
install_simulators(rizon4s "Rizon 4s" base_link flange
  "['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7']")

ament_package()
