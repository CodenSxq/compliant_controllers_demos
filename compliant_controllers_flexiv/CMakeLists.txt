cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_flexiv)
find_package(ament_cmake REQUIRED)

# Simulator images copy only their backend. A workspace installs both.
foreach(backend gazebo mujoco)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${backend}/CMakeLists.txt")
    add_subdirectory(${backend})
  endif()
endforeach()

ament_package()
