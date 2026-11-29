cmake_minimum_required(VERSION 3.8)
project(washbot_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotionCommand.msg"
  "msg/AbsoluteHeadingCommand.msg"
  "msg/AbsoluteHeadingStopReceipt.msg"
  "msg/BaseState.msg"
  "msg/HeadingState.msg"
  "msg/UltrasonicState.msg"
  "msg/SprayCommand.msg"
  "msg/SprayState.msg"
  "msg/DeviceInfo.msg"
  "msg/SystemState.msg"
  "msg/BaseMaintenanceStatus.msg"
  "msg/BaseLinkState.msg"
  "msg/MotionInhibit.msg"
  "msg/Waypoint.msg"
  "msg/TaskState.msg"
  "msg/RobotState.msg"
  "msg/P6SessionState.msg"
  "msg/P6MotionIntent.msg"
  "msg/P6MotionState.msg"
  "msg/P6DeviceResult.msg"
  "msg/P6DeviceState.msg"
  "srv/P6Session.srv"
  "srv/P6DeviceSubmit.srv"
  "srv/SetBaseParameter.srv"
  "srv/GetBaseParameter.srv"
  "srv/ClearBaseFault.srv"
  "srv/SetBaseControlMode.srv"
  "srv/ManageWaypoint.srv"
  "srv/GotoWaypoint.srv"
  "srv/SetString.srv"
  DEPENDENCIES
    std_msgs
    geometry_msgs
    nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
