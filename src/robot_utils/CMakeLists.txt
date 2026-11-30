cmake_minimum_required(VERSION 3.20)
project(robot_utils)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(robot_utils INTERFACE)
target_include_directories(robot_utils INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

install(DIRECTORY include/
  DESTINATION include)
install(TARGETS robot_utils
  EXPORT export_robot_utils)

add_executable(system_monitor_node src/nodes/system_monitor_node.cpp)
ament_target_dependencies(system_monitor_node robot_interfaces_core rclcpp diagnostic_msgs diagnostic_updater nav_msgs  sensor_msgs std_msgs)
target_link_libraries(system_monitor_node robot_utils)

add_executable(fault_supervisor_node src/nodes/fault_supervisor_node.cpp)
ament_target_dependencies(fault_supervisor_node robot_interfaces_core rclcpp  std_srvs)
target_link_libraries(fault_supervisor_node robot_utils)

install(TARGETS system_monitor_node fault_supervisor_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

# Python 常量包：names.py 由 tools/gen_names.py 从 config/names.yaml 生成
ament_python_install_package(robot_utils_py PACKAGE_DIR python/robot_utils_py)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_fault_supervisor.launch.py TIMEOUT 30)
endif()

ament_export_targets(export_robot_utils HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp geometry_msgs diagnostic_msgs diagnostic_updater nav_msgs  sensor_msgs std_msgs std_srvs)
ament_package()
