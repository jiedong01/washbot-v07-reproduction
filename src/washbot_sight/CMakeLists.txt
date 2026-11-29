cmake_minimum_required(VERSION 3.8)
project(washbot_sight)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  PROGRAMS
    scripts/nodes/polygon_tf_node
    scripts/nodes/synthetic_tf_test
    scripts/nodes/integration_probe
    scripts/nodes/visualization_fixture
    scripts/nodes/create_synthetic_bag
    scripts/nodes/output_probe
    scripts/nodes/polygon_stability
    scripts/nodes/vehicle_polygon_extractor
    scripts/nodes/synthetic_geometry_source
    scripts/nodes/vision_geometry_probe
    scripts/nodes/vision_geometry_benchmark
    scripts/nodes/oak_rgbd_preflight
    scripts/nodes/oak_bpu_geometry_static
    scripts/nodes/oak_usb2_rgbd_node
    scripts/nodes/tagged_keyframe_node
    scripts/nodes/wheel_stop_node
    scripts/nodes/ground_plane_mount_calib
    scripts/nodes/export_vehicle_parts_cloud
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS run.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME washbot_sight
)

install(
  FILES
    inference/__init__.py
    inference/base_backend.py
    inference/bpu_backend.py
    inference/onnx_backend.py
  DESTINATION lib/${PROJECT_NAME}/inference
)

install(
  PROGRAMS
    scripts/check_semantic_wheel_stops.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS run.sh
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES config.json README.md requirements.txt geometry_README.md
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY models
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_geometry_extractor test/test_geometry_extractor.py TIMEOUT 60)
  ament_add_pytest_test(test_geometry_frame_context test/test_geometry_frame_context.py TIMEOUT 60)
  ament_add_pytest_test(test_part_cloud_extractor test/test_part_cloud_extractor.py TIMEOUT 60)
  ament_add_pytest_test(test_voxel_cloud_accumulator test/test_voxel_cloud_accumulator.py TIMEOUT 60)
  ament_add_pytest_test(test_queue_capture_logic test/test_queue_capture_logic.py TIMEOUT 60)
  ament_add_pytest_test(test_oak_usb2_alignment test/test_oak_usb2_alignment.py TIMEOUT 60)
  ament_add_pytest_test(test_wheel_stop_localizer test/test_wheel_stop_localizer.py TIMEOUT 60)
  ament_add_pytest_test(test_ground_plane_mount_calib test/test_ground_plane_mount_calib.py TIMEOUT 60)
endif()

ament_package()
