cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_fr3)
find_package(ament_cmake REQUIRED)

set(model_args fr3 "FR3" fr3_link0 fr3_link8
  "['fr3_joint1', 'fr3_joint2', 'fr3_joint3', 'fr3_joint4', 'fr3_joint5', 'fr3_joint6', 'fr3_joint7']" NO_TF_AGE)
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/gazebo")
  find_package(compliant_controllers_gz REQUIRED)
  install_gazebo_demo(${model_args})
endif()
if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/mujoco")
  find_package(compliant_controllers_mujoco REQUIRED)
  install_mujoco_demo(${model_args})
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch/fr3_hardware.launch.xml")
  find_package(ament_cmake_python REQUIRED)
  ament_python_install_package(${PROJECT_NAME})
  set(share share/${PROJECT_NAME})
  install(DIRECTORY launch config meshes urdf visualization DESTINATION ${share}
    PATTERN "__pycache__" EXCLUDE)
  install(PROGRAMS scripts/spacemouse_to_cartesian_command.py
    DESTINATION lib/${PROJECT_NAME})

  install(PROGRAMS scripts/rt_audit.py
    scripts/tcp_pivot.py scripts/check_end_effector_config.py DESTINATION lib/${PROJECT_NAME})
  if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(check_end_effector_config tests/test_check_end_effector_config.py)
  endif()
endif()

ament_package()
