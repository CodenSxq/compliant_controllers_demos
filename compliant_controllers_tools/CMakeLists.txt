cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_tools)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch urdf DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/srdf_publisher.py scripts/mounted_model.py scripts/resolve_tool.py
  scripts/configure_tool_controller.py scripts/read_arm.py
  scripts/republish_tcp_wrench.py scripts/zero_ft_sensor.py
  DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(tool_launch tests/test_tool_launch.py)
  ament_add_pytest_test(mock_gripper tests/test_mock_gripper.py TIMEOUT 45)
endif()
install(DIRECTORY sim DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.in")
ament_package(CONFIG_EXTRAS "sim/simulators.cmake")
