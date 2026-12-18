cmake_minimum_required(VERSION 3.16)
project(legged_wbc_controller LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(legged_wbc_interfaces REQUIRED)
find_package(legged_wbc_core REQUIRED)
find_package(legged_teleop REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(wbc_node src/wbc_node.cpp)
ament_target_dependencies(wbc_node rclcpp legged_wbc_interfaces)
target_link_libraries(wbc_node legged_wbc_core::rl_core)

add_executable(command_coordinator src/command_coordinator.cpp)
ament_target_dependencies(command_coordinator rclcpp std_msgs geometry_msgs legged_wbc_interfaces)
target_link_libraries(command_coordinator legged_teleop::teleop yaml-cpp)
install(TARGETS wbc_node command_coordinator DESTINATION lib/${PROJECT_NAME})

ament_package()
