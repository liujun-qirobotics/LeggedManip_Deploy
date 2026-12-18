cmake_minimum_required(VERSION 3.16)
project(legged_teleop LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(legged_wbc_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(teleop SHARED src/xbox_input.cpp src/command_mapper.cpp)
target_include_directories(teleop PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(teleop PRIVATE yaml-cpp)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS teleop EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  enable_testing()
  add_subdirectory(test)
endif()

add_executable(gamepad_node src/gamepad_node.cpp)
ament_target_dependencies(gamepad_node rclcpp std_msgs legged_wbc_interfaces)
target_link_libraries(gamepad_node teleop yaml-cpp)
install(TARGETS gamepad_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
