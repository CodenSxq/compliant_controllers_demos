cmake_minimum_required(VERSION 3.22)
project(robotiq_grippers_sdk_vendor NONE)
find_package(ament_cmake REQUIRED)
set(BUILD_SHARED_LIBS OFF)
add_subdirectory(/sdk/grippers/sdk_cpp sdk)
install(FILES /sdk/grippers/sdk_cpp/third_party/nanomodbus/LICENSE
  DESTINATION share/${PROJECT_NAME} RENAME LICENSE.nanomodbus)
install(FILES /sdk/grippers/LICENSE /sdk/VERSION DESTINATION share/${PROJECT_NAME})
ament_package()
