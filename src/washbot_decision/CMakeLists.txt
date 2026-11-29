cmake_minimum_required(VERSION 3.8)
project(washbot_decision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(washbot_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_util REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(washbot_mode48_interfaces REQUIRED)

add_executable(mode48_1_bt_runner src/mode48_1_bt_runner.cpp)
ament_target_dependencies(mode48_1_bt_runner behaviortree_cpp_v3 nav2_behavior_tree
  nav2_util nav2_msgs rclcpp rclcpp_action rclcpp_lifecycle lifecycle_msgs action_msgs
  geometry_msgs nav_msgs std_msgs std_srvs washbot_msgs washbot_mode48_interfaces)
add_executable(mode48_safety_gate src/mode48_safety_gate.cpp)
ament_target_dependencies(mode48_safety_gate rclcpp geometry_msgs nav_msgs std_msgs washbot_msgs washbot_mode48_interfaces)
install(TARGETS mode48_1_bt_runner mode48_safety_gate DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS
    scripts/nodes/mode48_1_perception
    scripts/nodes/rect_patrol_node
    scripts/nodes/center_scan_odom_node
    scripts/nodes/workbay_mapping_manager
    scripts/nodes/vehicle_lidar_follow_node
    scripts/nodes/vehicle_geometry_follow_node
    scripts/nodes/rectangle_wheel_stop_node
    scripts/nodes/debug_wheel_stop_modes
    scripts/nodes/follow_debug_motion_bridge
    scripts/debug_wheel_stop_modes.sh
    scripts/nodes/nfc_tag_sim
    scripts/nodes/protocol5_task_coordinator
    scripts/nodes/camera_servo_cli
    scripts/nodes/waypoint_manager
    scripts/nodes/wash_patrol_executor
    scripts/nodes/task_manager
    scripts/nodes/robot_state_aggregator
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/check_vehicle_lidar_follow.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES resource/washbot_decision
  DESTINATION share/ament_index/resource_index/packages
)
install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config launch docs
  DESTINATION share/${PROJECT_NAME}
)

# Polygon planner / FollowPath moved to washbot_mapping (do not rebuild here).

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_vehicle_side_policy test/test_vehicle_side_policy.py TIMEOUT 60)
  ament_add_pytest_test(test_vehicle_side_clearance test/test_vehicle_side_clearance.py TIMEOUT 60)
  ament_add_pytest_test(test_robust_adjust test/test_robust_adjust.py TIMEOUT 60)
  ament_add_pytest_test(
    test_mode48_perception_extraction test/test_mode48_perception_extraction.py TIMEOUT 60)
  ament_add_pytest_test(
    test_mode48_monitor_nav2 test/test_mode48_monitor_nav2.py TIMEOUT 60)
  ament_add_pytest_test(
    test_vehicle_geometry_follow test/test_vehicle_geometry_follow.py TIMEOUT 60)
  ament_add_pytest_test(
    test_vehicle_geometry_adapter test/test_vehicle_geometry_adapter.py TIMEOUT 60)
  ament_add_pytest_test(
    test_mode48_1_adjust_transaction test/test_mode48_1_adjust_transaction.py TIMEOUT 60)
  ament_add_pytest_test(
    test_mode48_1_link_order test/test_mode48_1_link_order.py TIMEOUT 60)
  ament_add_pytest_test(
    test_workbay_geometry test/test_workbay_geometry.py TIMEOUT 60)
  ament_add_pytest_test(
    test_vehicle_lidar_follow test/test_vehicle_lidar_follow.py TIMEOUT 60)
  ament_add_pytest_test(
    test_rectangle_wheel_stops test/test_rectangle_wheel_stops.py TIMEOUT 60)
  ament_add_pytest_test(
    test_workbay_mapping_safety test/test_workbay_mapping_safety.py TIMEOUT 60)
  ament_add_pytest_test(
    test_map_metadata test/test_map_metadata.py TIMEOUT 60)
  ament_add_pytest_test(
    test_task_state_machine test/test_task_state_machine.py TIMEOUT 60)
  ament_add_pytest_test(
    test_waypoint_store test/test_waypoint_store.py TIMEOUT 60)
  ament_add_pytest_test(
    test_patrol_path test/test_patrol_path.py TIMEOUT 60)
  ament_add_pytest_test(
    test_wheel_stop_path test/test_wheel_stop_path.py TIMEOUT 60)
  ament_add_pytest_test(
    test_wheel_localize_flow test/test_wheel_localize_flow.py TIMEOUT 60)
  ament_add_pytest_test(
    test_robot_state_fields test/test_robot_state_fields.py TIMEOUT 60)
  ament_add_pytest_test(
    test_protocol5_task_coordinator
    test/test_protocol5_task_coordinator.py
    TIMEOUT 60)
  ament_add_pytest_test(
    test_camera_servo_client
    test/test_camera_servo_client.py
    TIMEOUT 60)

endif()

ament_package()
