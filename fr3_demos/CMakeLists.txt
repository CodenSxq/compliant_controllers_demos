cmake_minimum_required(VERSION 3.12)
project(fr3_demos)
find_package(ament_cmake REQUIRED)

# Simulator images copy only their backend. A workspace installs both.
foreach(backend gazebo mujoco)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${backend}/CMakeLists.txt")
    add_subdirectory(${backend})
  endif()
endforeach()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch/fr3_hardware.launch.py")
  find_package(ament_cmake_python REQUIRED)
  ament_python_install_package(${PROJECT_NAME})
  set(share share/${PROJECT_NAME})
  install(DIRECTORY launch config DESTINATION ${share} PATTERN "__pycache__" EXCLUDE PATTERN "*.in" EXCLUDE)
  install(PROGRAMS scripts/srdf_publisher.py scripts/mounted_model.py
    ../fr3_kwr75b_d405/scripts/republish_tcp_wrench.py DESTINATION lib/${PROJECT_NAME})

  # Keep the legacy demos usable with one copy of each model in this repository.
  # No legacy package has to be built or installed.
  install(DIRECTORY ../fr3_kwr75b_d405/meshes ../fr3_kwr75b_d405/config DESTINATION ${share})
  foreach(demo fr3_kwr75b_d405 fr3_onrobot fr3_robotiq fr3_onrobot_robotiq)
    file(GLOB files CONFIGURE_DEPENDS "../${demo}/urdf/*.xacro")
    foreach(file IN LISTS files)
      get_filename_component(name "${file}" NAME)
      file(READ "${file}" xml)
      set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${file}")
      string(REPLACE "package://fr3_kwr75b_d405/" "package://fr3_demos/" xml "${xml}")
      file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${name}" "${xml}")
      install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${name}" DESTINATION ${share}/urdf)
    endforeach()
  endforeach()

  install(PROGRAMS scripts/rt_audit.py scripts/configure_tool_controller.py
    scripts/tcp_pivot.py scripts/check_end_effector_config.py DESTINATION lib/${PROJECT_NAME})
  if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(check_end_effector_config tests/test_check_end_effector_config.py)
  endif()
endif()

ament_package()
