# Copyright 2026 WashBot contributors
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(washbot_mapping)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Boost REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)

ament_python_install_package(${PROJECT_NAME})

add_library(polygon_planner planner/src/polygon_planner.cpp)
target_include_directories(polygon_planner
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/planner/include>
    $<INSTALL_INTERFACE:include>
    ${Boost_INCLUDE_DIRS}
)

add_executable(planner_node planner/src/planner_node.cpp)
target_link_libraries(planner_node polygon_planner)
ament_target_dependencies(
  planner_node geometry_msgs nav_msgs rclcpp std_msgs std_srvs visualization_msgs)

add_executable(path_follower_adapter planner/src/path_follower_adapter.cpp)
ament_target_dependencies(
  path_follower_adapter nav2_msgs nav_msgs rclcpp rclcpp_action std_msgs std_srvs)

add_executable(test_vehicle_polygon_publisher
  planner/src/test_vehicle_polygon_publisher.cpp)
ament_target_dependencies(
  test_vehicle_polygon_publisher geometry_msgs nav_msgs rclcpp)

install(
  DIRECTORY planner/include/
  DESTINATION include
)

install(
  TARGETS polygon_planner planner_node path_follower_adapter
    test_vehicle_polygon_publisher
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/envelope_polygon_publisher
    scripts/odom_trust_scheduler
    scripts/p6_mapping_inputs
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config tools planner/config planner/launch planner/rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES resource/${PROJECT_NAME}
  DESTINATION share/ament_index/resource_index/packages
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_polygon_planner planner/test/test_polygon_planner.cpp)
  if(TARGET test_polygon_planner)
    target_link_libraries(test_polygon_planner polygon_planner)
    target_include_directories(test_polygon_planner PRIVATE planner/include)
  endif()

  foreach(vehicle_test IN ITEMS test_vehicle_lidar test_vehicle_workpoints)
    ament_add_pytest_test(${vehicle_test} test/${vehicle_test}.py TIMEOUT 60
      APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../..)
  endforeach()
  ament_add_pytest_test(
    test_odom_trust test/test_odom_trust.py TIMEOUT 60)
  ament_add_pytest_test(
    test_rtabmap_mapping_contract
    test/test_rtabmap_mapping_contract.py TIMEOUT 60)
  ament_add_pytest_test(
    test_envelope_polygon
    test/test_envelope_polygon.py TIMEOUT 60)
  ament_add_pytest_test(
    test_planner_interfaces
    planner/test/test_planner_interfaces.py TIMEOUT 60)
  ament_add_pytest_test(
    test_follow_path_integration
    planner/test/test_follow_path_integration.py TIMEOUT 90)
  if(TEST test_follow_path_integration)
    set_tests_properties(test_follow_path_integration PROPERTIES RUN_SERIAL TRUE)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(polygon_planner)
ament_package()
