cmake_minimum_required(VERSION 3.16)
project(legged_isaac_bridge LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(legged_wbc_interfaces REQUIRED)
find_package(legged_wbc_core REQUIRED)

add_executable(isaac_adapter src/isaac_adapter.cpp)
ament_target_dependencies(isaac_adapter rclcpp sensor_msgs std_msgs legged_wbc_interfaces)
target_link_libraries(isaac_adapter legged_wbc_core::rl_core)
install(TARGETS isaac_adapter DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/navigation_publisher.py scripts/camera_publisher.py
  DESTINATION lib/${PROJECT_NAME})
# Keep the binary sample format identical on both sides of the FIFO.
install(FILES scripts/qinav_sensors.py ../../../simulator/isaac/navigation_stream.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
