cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_fr3)
find_package(ament_cmake REQUIRED)

if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/gazebo" OR IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/mujoco")
  include("../common/cmake/simulators.cmake")
  install_simulators(fr3 "FR3" fr3_link0 fr3_link8
    "['fr3_joint1', 'fr3_joint2', 'fr3_joint3', 'fr3_joint4', 'fr3_joint5', 'fr3_joint6', 'fr3_joint7']" NO_TF_AGE)
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch/fr3_hardware.launch.xml")
  find_package(ament_cmake_python REQUIRED)
  ament_python_install_package(${PROJECT_NAME})
  set(share share/${PROJECT_NAME})
  install(DIRECTORY launch config meshes urdf visualization DESTINATION ${share}
    PATTERN "__pycache__" EXCLUDE PATTERN "*.in" EXCLUDE)
  install(PROGRAMS scripts/srdf_publisher.py scripts/mounted_model.py
    scripts/spacemouse_to_cartesian_command.py scripts/resolve_tool.py
    DESTINATION lib/${PROJECT_NAME})

  install(PROGRAMS scripts/rt_audit.py scripts/configure_tool_controller.py
    scripts/tcp_pivot.py scripts/check_end_effector_config.py DESTINATION lib/${PROJECT_NAME})
  if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(check_end_effector_config tests/test_check_end_effector_config.py)
  endif()
endif()

ament_package()
