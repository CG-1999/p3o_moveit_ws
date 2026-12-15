cmake_minimum_required(VERSION 3.8)
project(commander_interface_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(robot_interfaces REQUIRED)

add_executable(commander src/commander_interface.cpp)
ament_target_dependencies(commander rclcpp moveit_ros_planning_interface robot_interfaces example_interfaces)

install(TARGETS
  commander
  DESTINATION lib/${PROJECT_NAME}/
)

ament_package()
