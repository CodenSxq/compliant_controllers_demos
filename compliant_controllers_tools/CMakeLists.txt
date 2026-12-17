cmake_minimum_required(VERSION 3.12)
project(compliant_controllers_tools)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/srdf_publisher.py scripts/mounted_model.py scripts/resolve_tool.py
  scripts/configure_tool_controller.py scripts/read_arm.py scripts/sim_wrist.py scripts/tcp_pivot.py
  scripts/republish_tcp_wrench.py scripts/zero_ft_sensor.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
