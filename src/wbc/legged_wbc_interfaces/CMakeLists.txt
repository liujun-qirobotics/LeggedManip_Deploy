cmake_minimum_required(VERSION 3.8)
project(legged_wbc_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotState.msg" "msg/TaskTarget.msg" "msg/JointCommand.msg" "msg/WbcStatus.msg" "msg/ManualCommand.msg"
  "msg/SkillTarget.msg" "msg/SkillGripper.msg" "msg/SkillInterruption.msg"
  "srv/SetMode.srv" "srv/SkillSession.srv" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
