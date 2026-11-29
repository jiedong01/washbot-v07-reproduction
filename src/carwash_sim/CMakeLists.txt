cmake_minimum_required(VERSION 3.8)
project(carwash_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(Fortress REQUIRED IMPORTED_TARGET ignition-transport11 ignition-msgs8 protobuf)

add_executable(site_tf_sources site/tf_sources.cpp)
ament_target_dependencies(site_tf_sources rclcpp tf2_msgs)
add_executable(site_vehicle_fixture site/vehicle_fixture.cpp)
target_link_libraries(site_vehicle_fixture PkgConfig::Fortress)
install(TARGETS site_tf_sources site_vehicle_fixture DESTINATION lib/${PROJECT_NAME})

add_library(dynamic_roadmap SHARED site/dynamic_roadmap.cpp site/continuous_obstacle_layer.cpp)
target_compile_features(dynamic_roadmap PRIVATE cxx_std_17)
ament_target_dependencies(dynamic_roadmap geometry_msgs nav2_core nav2_costmap_2d
  nav_msgs pluginlib rclcpp sensor_msgs)
pluginlib_export_plugin_description_file(nav2_core dynamic_roadmap.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d continuous_obstacle_layer.xml)
install(TARGETS dynamic_roadmap LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grid_ray test/test_grid_ray.cpp)
  if(TARGET test_grid_ray)
    target_compile_features(test_grid_ray PRIVATE cxx_std_17)
  endif()
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
