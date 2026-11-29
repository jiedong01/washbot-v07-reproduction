cmake_minimum_required(VERSION 3.8)
project(washbot_base_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(Threads REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(washbot_msgs REQUIRED)

add_library(washbot_protocol4 STATIC
  src/lower_clock_mapper.cpp
  src/protocol4.cpp
  src/protocol5.cpp
  src/protocol5_spray.cpp
  src/protocol5_inertial_bridge.cpp
  src/protocol5_mode_state.cpp
  src/protocol5_runtime.cpp
  src/protocol44_session.cpp
  src/protocol44_control_mode.cpp
  src/maintenance_transaction.cpp
)
target_compile_features(washbot_protocol4 PUBLIC cxx_std_17)
target_include_directories(washbot_protocol4 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# RC1 codec is separate from P5 and the historical 0x01/0x62 protocol.
add_library(washbot_protocol6_rc1 STATIC src/protocol6_rc1.cpp)
target_compile_features(washbot_protocol6_rc1 PUBLIC cxx_std_17)
target_include_directories(washbot_protocol6_rc1 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
install(TARGETS washbot_protocol6_rc1 EXPORT export_washbot_protocol6_rc1
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_washbot_protocol6_rc1 HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

# P6 RC1 0x15 business codec; independent of historical protocol5_spray.
add_library(washbot_protocol6_spray STATIC src/protocol6_spray.cpp)
target_compile_features(washbot_protocol6_spray PUBLIC cxx_std_17)
target_include_directories(washbot_protocol6_spray PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(washbot_protocol6_spray PUBLIC washbot_protocol6_rc1)
install(TARGETS washbot_protocol6_spray EXPORT export_washbot_protocol6_spray
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_washbot_protocol6_spray HAS_LIBRARY_TARGET)


# Socket-free RC1 owner/transaction core; the production node composes this
# library with exactly one transport. The isolated helper below is never installed.
add_library(washbot_p6_session STATIC src/p6_session.cpp)
target_compile_features(washbot_p6_session PUBLIC cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # Do not let global test-hook defines change the installed production target.
  target_compile_options(washbot_p6_session PRIVATE -UWASHBOT_P6_SESSION_TEST_HOOKS)
endif()
target_include_directories(washbot_p6_session PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(washbot_p6_session PUBLIC washbot_protocol6_spray washbot_protocol6_rc1)
install(TARGETS washbot_p6_session EXPORT export_washbot_p6_session
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_washbot_p6_session HAS_LIBRARY_TARGET)

# Socket-free single-direction action orchestration; composed by the sole owner.
add_library(washbot_p6_motion STATIC src/p6_motion.cpp)
target_compile_features(washbot_p6_motion PUBLIC cxx_std_17)
target_include_directories(washbot_p6_motion PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(washbot_p6_motion PUBLIC washbot_p6_session)
install(TARGETS washbot_p6_motion EXPORT export_washbot_p6_motion
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_washbot_p6_motion HAS_LIBRARY_TARGET)

# Explicitly provisioned persistent identity allocator.
add_library(washbot_p6_allocator STATIC src/p6_allocator.cpp)
target_compile_features(washbot_p6_allocator PUBLIC cxx_std_17)
target_include_directories(washbot_p6_allocator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
install(TARGETS washbot_p6_allocator EXPORT export_washbot_p6_allocator ARCHIVE DESTINATION lib)
ament_export_targets(export_washbot_p6_allocator HAS_LIBRARY_TARGET)

# Same executable name, one RC1 runtime; no legacy BaseDriverNode is linked.
add_library(washbot_p6_owner_runtime STATIC src/p6_owner_runtime.cpp)
target_compile_features(washbot_p6_owner_runtime PUBLIC cxx_std_17)
target_include_directories(washbot_p6_owner_runtime PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(washbot_p6_owner_runtime PUBLIC washbot_p6_motion washbot_p6_allocator Threads::Threads)
add_executable(base_driver_node src/p6_owner_node.cpp)
target_compile_features(base_driver_node PUBLIC cxx_std_17)
target_link_libraries(base_driver_node washbot_p6_owner_runtime)
ament_target_dependencies(base_driver_node rclcpp rcl_interfaces nav_msgs sensor_msgs diagnostic_msgs washbot_msgs)

add_executable(tf_edge_probe src/tf_edge_probe.cpp)
target_compile_features(tf_edge_probe PUBLIC cxx_std_17)
ament_target_dependencies(tf_edge_probe rclcpp tf2_msgs)

install(TARGETS base_driver_node tf_edge_probe washbot_protocol4
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  tools/protocol5_spray_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol5_spray_check
)

# Same-name explicit refusal; legacy source remains available for isolated tests.
install(PROGRAMS
  tools/p6_legacy_control_disabled.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol41_bench_motion
)

# Same-name explicit refusal; legacy source remains available for isolated tests.
install(PROGRAMS
  tools/p6_legacy_control_disabled.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol41_keyboard_teleop
)

# Same-name explicit refusal; legacy source remains available for isolated tests.
install(PROGRAMS
  tools/p6_legacy_control_disabled.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME simple_chassis_teleop
)

# Same-name explicit refusal; legacy source remains available for isolated tests.
install(PROGRAMS
  tools/p6_legacy_control_disabled.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME simple_chassis_straight_traj
)

install(PROGRAMS
  tools/protocol42_odom_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol42_odom_check
)

install(PROGRAMS
  tools/protocol42_startup_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol42_startup_check
)

install(PROGRAMS
  tools/protocol43_ultrasonic_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol43_ultrasonic_check
)

install(PROGRAMS
  tools/protocol43_obstacle_recorder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol43_obstacle_recorder
)

# Same-name explicit refusal; legacy source remains available for isolated tests.
install(PROGRAMS
  tools/p6_legacy_control_disabled.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol43b_fake_probe
)

install(PROGRAMS
  tools/protocol43b_acceptance_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol43b_acceptance_check
)

install(PROGRAMS
  tools/protocol44_prerequisite_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_prerequisite_check
)

install(PROGRAMS
  tools/fake_mcu_protocol4.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME fake_mcu_protocol4
)

install(PROGRAMS
  tools/protocol5_loopback.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol5_loopback
)

# Same-name explicit refusal; legacy source remains available for isolated tests.
install(PROGRAMS
  tools/p6_legacy_control_disabled.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME test_protocol5_loopback
)

install(PROGRAMS
  tools/protocol44_fake_probe.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_fake_probe
)

install(PROGRAMS
  tools/protocol44_network_fault_proxy.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_network_fault_proxy
)

install(PROGRAMS
  tools/protocol44_maintenance_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_maintenance_check
)

install(PROGRAMS
  tools/protocol44_acceptance_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_acceptance_check
)

install(PROGRAMS
  tools/protocol44_bench_recorder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_bench_recorder
)

install(PROGRAMS
  tools/protocol44_step41_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_step41_check
)

install(PROGRAMS
  tools/protocol44_brake_recorder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_brake_recorder
)

install(PROGRAMS
  tools/protocol44_ultrasonic_recorder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_ultrasonic_recorder
)

install(PROGRAMS
  tools/protocol44_step42_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_step42_check
)

install(PROGRAMS
  tools/protocol44_maintenance_recorder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_maintenance_recorder
)

install(PROGRAMS
  tools/protocol44_step43_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_step43_check
)

install(PROGRAMS
  tools/protocol44_base_acceptance_recorder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_base_acceptance_recorder
)

install(PROGRAMS
  tools/protocol44_step44_check.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol44_step44_check
)

install(PROGRAMS
  tools/protocol5_imu_axis_calibration.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol5_imu_axis_calibration
)

install(PROGRAMS
  tools/protocol5_imu_static_acceptance.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol5_imu_static_acceptance
)

install(PROGRAMS
  tools/protocol5_imu_covariance_calibration.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME protocol5_imu_covariance_calibration
)

install(FILES
  test/data/protocol44_step31_acceptance_schema.json
  DESTINATION share/${PROJECT_NAME}/test/data
)

install(DIRECTORY include/ DESTINATION include
  PATTERN "*.bak*" EXCLUDE
  PATTERN "*.orig" EXCLUDE
  PATTERN "*.rej" EXCLUDE
  PATTERN "*.sw?" EXCLUDE
  PATTERN "*~" EXCLUDE
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # Socket/fork test remains explicit and non-installed.
  add_executable(test_p6_owner_fork EXCLUDE_FROM_ALL test/test_p6_owner_fork.cpp)
  target_compile_features(test_p6_owner_fork PRIVATE cxx_std_17)
  target_link_libraries(test_p6_owner_fork washbot_p6_owner_runtime)
  add_executable(test_p6_input_freshness test/test_p6_input_freshness.cpp)
  target_compile_features(test_p6_input_freshness PRIVATE cxx_std_17)
  target_include_directories(test_p6_input_freshness PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  add_test(NAME test_p6_input_freshness COMMAND test_p6_input_freshness)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  # No network, ROS node, hardware, or installed test helpers.
  add_executable(test_p6_allocator test/test_p6_allocator.cpp)
  target_compile_features(test_p6_allocator PRIVATE cxx_std_17)
  target_link_libraries(test_p6_allocator washbot_p6_allocator)
  find_package(Threads REQUIRED)
  add_executable(test_p6_allocator_session test/test_p6_allocator_session.cpp)
  target_compile_features(test_p6_allocator_session PRIVATE cxx_std_17)
  target_link_libraries(test_p6_allocator_session washbot_p6_allocator washbot_p6_session)
  add_executable(test_p6_allocator_concurrency test/test_p6_allocator_concurrency.cpp)
  target_compile_features(test_p6_allocator_concurrency PRIVATE cxx_std_17)
  target_link_libraries(test_p6_allocator_concurrency washbot_p6_allocator Threads::Threads)
  set_target_properties(test_p6_allocator_concurrency PROPERTIES ENABLE_EXPORTS ON)
  add_library(p6_allocator_concurrency_gate SHARED test/p6_allocator_concurrency_gate.c)
  target_link_libraries(p6_allocator_concurrency_gate ${CMAKE_DL_LIBS})
  add_executable(p6_allocator_fault_helper test/p6_allocator_fault_helper.cpp)
  target_compile_features(p6_allocator_fault_helper PRIVATE cxx_std_17)
  target_link_libraries(p6_allocator_fault_helper washbot_p6_allocator)
  add_library(p6_allocator_fault_inject SHARED test/p6_allocator_fault_inject.c)
  target_link_libraries(p6_allocator_fault_inject ${CMAKE_DL_LIBS})
  set(p6_allocator_runs "${CMAKE_CURRENT_BINARY_DIR}/p6_allocator_test_runs")
  file(MAKE_DIRECTORY "${p6_allocator_runs}")
  add_test(NAME test_p6_allocator COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/test_p6_allocator_faults.py"
    "$<TARGET_FILE:test_p6_allocator>" "$<TARGET_FILE:p6_allocator_fault_helper>"
    "$<TARGET_FILE:p6_allocator_fault_inject>" "${p6_allocator_runs}"
    "$<TARGET_FILE:test_p6_allocator_session>" "$<TARGET_FILE:test_p6_allocator_concurrency>"
    "$<TARGET_FILE:p6_allocator_concurrency_gate>")
  set_tests_properties(test_p6_allocator PROPERTIES
    ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1" TIMEOUT 120)
  add_test(NAME test_p6_session_observation
    COMMAND "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/test_p6_session_observation.py")
  set_tests_properties(test_p6_session_observation PROPERTIES
    ENVIRONMENT "PYTHONDONTWRITEBYTECODE=1;PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../.." TIMEOUT 15)
  # Test hooks are compiled into a distinct, non-installed library. Production
  # links only washbot_p6_session, which omits those constructors entirely.
  add_library(washbot_p6_session_test STATIC src/p6_session.cpp)
  target_compile_features(washbot_p6_session_test PUBLIC cxx_std_17)
  target_include_directories(washbot_p6_session_test PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_definitions(washbot_p6_session_test PRIVATE WASHBOT_P6_SESSION_TEST_HOOKS=1)
  target_link_libraries(washbot_p6_session_test PUBLIC washbot_protocol6_spray washbot_protocol6_rc1)
  # Explicitly built for loopback-only tests; never installed or selected by a runtime parameter.
  add_executable(base_driver_sim_isolated EXCLUDE_FROM_ALL src/base_driver_node.cpp)
  target_compile_features(base_driver_sim_isolated PUBLIC cxx_std_17)
  target_compile_definitions(base_driver_sim_isolated PRIVATE WASHBOT_ISOLATED_SIMULATOR=1)
  target_include_directories(base_driver_sim_isolated PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(base_driver_sim_isolated washbot_protocol4)
  ament_target_dependencies(base_driver_sim_isolated
    rclcpp geometry_msgs nav_msgs sensor_msgs diagnostic_msgs std_msgs std_srvs
    tf2 tf2_ros washbot_msgs)
  find_package(ament_cmake_gtest REQUIRED)
  # Deterministic in-memory test. Network simulation is explicit, isolated,
  # excluded from normal builds/tests and never installed.
  add_executable(test_p6_motion test/test_p6_motion.cpp)
  target_compile_features(test_p6_motion PRIVATE cxx_std_17)
  target_link_libraries(test_p6_motion washbot_p6_motion)
  add_test(NAME test_p6_motion COMMAND test_p6_motion)
  # Explicit invocation through tools/washbot_sim/isolation/run_isolated.sh only, never installed.
  add_executable(p6_motion_peer EXCLUDE_FROM_ALL test/p6_motion_peer.cpp)
  target_compile_features(p6_motion_peer PRIVATE cxx_std_17)
  target_link_libraries(p6_motion_peer washbot_p6_motion)
  add_executable(test_p6_session test/test_p6_session.cpp)
  target_compile_features(test_p6_session PRIVATE cxx_std_17)
  target_link_libraries(test_p6_session washbot_p6_session_test)
  add_test(NAME test_p6_session COMMAND test_p6_session)
  add_executable(test_p6_session_regressions test/test_p6_session_regressions.cpp)
  target_compile_features(test_p6_session_regressions PRIVATE cxx_std_17)
  target_link_libraries(test_p6_session_regressions washbot_p6_session_test)
  add_test(NAME test_p6_session_regressions COMMAND test_p6_session_regressions)
  set(P6_RC1_SESSION_REFERENCE "" CACHE PATH "Read-only RC1 session C reference for isolated regression")
  if(P6_RC1_SESSION_REFERENCE)
    add_executable(test_p6_session_event_store
      test/test_p6_session_event_store.cpp
      ${P6_RC1_SESSION_REFERENCE}/event_store.c
      ${P6_RC1_SESSION_REFERENCE}/stop_transaction.c
      ${P6_RC1_SESSION_REFERENCE}/control_order.c)
    target_include_directories(test_p6_session_event_store PRIVATE ${P6_RC1_SESSION_REFERENCE})
    target_compile_features(test_p6_session_event_store PRIVATE cxx_std_17)
    target_link_libraries(test_p6_session_event_store washbot_p6_session_test)
    add_test(NAME test_p6_session_event_store COMMAND test_p6_session_event_store)
  endif()
  add_executable(p6_session_isolated EXCLUDE_FROM_ALL test/p6_session_isolated.cpp)
  target_compile_features(p6_session_isolated PRIVATE cxx_std_17)
  target_link_libraries(p6_session_isolated washbot_p6_session_test)
  # Socket-bearing helpers are only invoked manually in the isolated namespace.
  add_executable(p6_session_motion_peer EXCLUDE_FROM_ALL test/p6_session_motion_peer.cpp)
  target_compile_features(p6_session_motion_peer PRIVATE cxx_std_17)
  target_link_libraries(p6_session_motion_peer washbot_p6_session_test)
  add_executable(p6_session_reordered_host EXCLUDE_FROM_ALL test/p6_session_reordered_host.cpp)
  target_compile_features(p6_session_reordered_host PRIVATE cxx_std_17)
  target_link_libraries(p6_session_reordered_host washbot_p6_session_test)
  add_executable(p6_session_lease_peer EXCLUDE_FROM_ALL test/p6_session_lease_peer.cpp)
  target_compile_features(p6_session_lease_peer PRIVATE cxx_std_17)
  target_link_libraries(p6_session_lease_peer washbot_p6_session_test)
  add_executable(test_p6_session_production_policy test/test_p6_session_production_policy.cpp)
  target_compile_features(test_p6_session_production_policy PRIVATE cxx_std_17)
  target_link_libraries(test_p6_session_production_policy washbot_p6_session)
  add_test(NAME test_p6_session_production_policy COMMAND test_p6_session_production_policy)
  add_test(NAME test_p6_session_production_boundary COMMAND bash
    "${CMAKE_CURRENT_SOURCE_DIR}/test/check_p6_session_test_hooks.sh"
    "${CMAKE_CXX_COMPILER}" "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/p6_session_forged_friend.cpp"
    "$<TARGET_FILE:washbot_p6_session>" "$<TARGET_FILE:washbot_p6_session_test>"
    "$<TARGET_FILE:washbot_protocol6_spray>" "$<TARGET_FILE:washbot_protocol6_rc1>")
  # Keep each invocation's mktemp directory under this private build tree.
  set(p6_boundary_tmp "${CMAKE_CURRENT_BINARY_DIR}/p6_boundary_tmp")
  file(MAKE_DIRECTORY "${p6_boundary_tmp}")
  set_tests_properties(test_p6_session_production_boundary PROPERTIES
    ENVIRONMENT "TMPDIR=${p6_boundary_tmp}")
  ament_add_gtest(test_protocol6_rc1 test/test_protocol6_rc1.cpp)
  target_link_libraries(test_protocol6_rc1 washbot_protocol6_rc1)
  # Pure unit tests only; isolated network tests are manually invoked separately.
  ament_add_gtest(test_protocol6_spray_rc1 test/test_protocol6_spray_rc1.cpp)
  target_link_libraries(test_protocol6_spray_rc1 washbot_protocol6_spray)
  # Never installed or run by ordinary colcon/ctest; explicit isolated use only.
  add_executable(protocol6_spray_isolated_codec EXCLUDE_FROM_ALL test/protocol6_spray_isolated_codec.cpp)
  target_compile_features(protocol6_spray_isolated_codec PRIVATE cxx_std_17)
  target_link_libraries(protocol6_spray_isolated_codec washbot_protocol6_spray)
  ament_add_gtest(test_protocol6 test/test_protocol6.cpp)
  target_link_libraries(test_protocol6 washbot_protocol4)
  ament_add_gtest(test_link_publish_order test/test_link_publish_order.cpp)
  target_link_libraries(test_link_publish_order washbot_protocol4)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_protocol5_spray_check test/test_protocol5_spray_check.py TIMEOUT 30)
  ament_add_gtest(test_protocol4 test/test_protocol4.cpp)
  target_link_libraries(test_protocol4 washbot_protocol4)
  ament_add_gtest(test_protocol5 test/test_protocol5.cpp)
  ament_add_gtest(test_protocol5_bench_trace test/test_protocol5_bench_trace.cpp)
  target_link_libraries(test_protocol5_bench_trace washbot_protocol4)
  ament_add_gtest(test_protocol5_heading test/test_protocol5_heading.cpp)
  target_link_libraries(test_protocol5_heading washbot_protocol4)
  ament_add_gtest(test_protocol5_mode_causality test/test_protocol5_mode_causality.cpp)
  target_link_libraries(test_protocol5_mode_causality washbot_protocol4)
  ament_add_gtest(test_protocol5_heading_gate test/test_protocol5_heading_gate.cpp)
  target_link_libraries(test_protocol5_heading_gate washbot_protocol4)
  ament_add_gtest(test_protocol5_heading_buffer test/test_protocol5_heading_buffer.cpp)
  target_link_libraries(test_protocol5_heading_buffer washbot_protocol4)
  ament_add_gtest(test_protocol5_heading_envelope test/test_protocol5_heading_envelope.cpp)
  target_link_libraries(test_protocol5_heading_envelope washbot_protocol4)
  ament_add_gtest(test_protocol5_heading_pipeline test/test_protocol5_heading_pipeline.cpp)
  target_link_libraries(test_protocol5_heading_pipeline washbot_protocol4)
  ament_add_gtest(test_protocol5_heading_safety test/test_protocol5_heading_safety.cpp)
  target_link_libraries(test_protocol5_heading_safety washbot_protocol4)
  ament_add_gtest(test_protocol5_spray test/test_protocol5_spray.cpp)
  target_link_libraries(test_protocol5_spray washbot_protocol4)
  target_link_libraries(test_protocol5 washbot_protocol4)
  ament_add_gtest(test_protocol5_ros test/test_protocol5_ros.cpp)
  target_link_libraries(test_protocol5_ros washbot_protocol4)
  ament_target_dependencies(test_protocol5_ros sensor_msgs washbot_msgs)
  ament_add_gtest(
    test_protocol5_inertial_bridge
    test/test_protocol5_inertial_bridge.cpp
  )
  target_link_libraries(test_protocol5_inertial_bridge washbot_protocol4)
  ament_add_gtest(
    test_protocol5_mode_state
    test/test_protocol5_mode_state.cpp
  )
  target_link_libraries(test_protocol5_mode_state washbot_protocol4)
  ament_add_gtest(
    test_protocol5_runtime
    test/test_protocol5_runtime.cpp
  )
  target_link_libraries(test_protocol5_runtime washbot_protocol4)
  ament_add_gtest(test_protocol44_session test/test_protocol44_session.cpp)
  target_link_libraries(test_protocol44_session washbot_protocol4)
  ament_add_gtest(
    test_protocol44_control_mode
    test/test_protocol44_control_mode.cpp
  )
  target_link_libraries(test_protocol44_control_mode washbot_protocol4)
  ament_add_pytest_test(
    test_protocol5_node_surface
    test/test_protocol5_node_surface.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol5_launch_config
    test/test_protocol5_launch_config.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol5_loopback
    test/test_protocol5_loopback.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol5_heading_model
    test/test_protocol5_heading_model.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol5_heading_loopback
    test/test_protocol5_heading_loopback.py
    TIMEOUT 60
  )
  file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/pytest_tmp")
  ament_add_pytest_test(
    test_protocol5_heading_get_parameter_integration
    test/test_protocol5_heading_get_parameter_integration.py
    ENV "WASHBOT_TEST_BASE_DRIVER=$<TARGET_FILE:base_driver_node>"
        "PYTEST_DEBUG_TEMPROOT=${CMAKE_CURRENT_BINARY_DIR}/pytest_tmp"
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol41_bench_motion
    test/test_protocol41_bench_motion.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol41_keyboard_teleop
    test/test_protocol41_keyboard_teleop.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_simple_chassis_wasd
    test/test_simple_chassis_wasd.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol42_readiness
    test/test_protocol42_readiness.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol42_startup
    test/test_protocol42_startup.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol43_fake_mcu
    test/test_protocol43_fake_mcu.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol43b_acceptance
    test/test_protocol43b_acceptance.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_prerequisite
    test/test_protocol44_prerequisite.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_maintenance
    test/test_protocol44_maintenance.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_fake_mcu
    test/test_protocol44_fake_mcu.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_launch_config
    test/test_protocol44_launch_config.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_step41
    test/test_protocol44_step41.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_step42
    test/test_protocol44_step42.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_step43
    test/test_protocol44_step43.py
    TIMEOUT 60
  )
  ament_add_pytest_test(
    test_protocol44_step44
    test/test_protocol44_step44.py
    TIMEOUT 60
  )
endif()

ament_package()
