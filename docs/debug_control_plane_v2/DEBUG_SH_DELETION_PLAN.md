# debug.sh deletion plan — no deletion authorized

The bootstrap before the first function and final top-level dispatch remain KEEP_BOOTSTRAP. Ranges use the next top-level definition, including intervening comments. Nine shadowed definitions are candidates only; lexical graph analysis cannot prove dynamic dead code. All deletions require runtime parity, a dynamic-call audit and a future wrapper migration. Existing functions remain unchanged.

| Lines | Function | Disposition | Modes |
|---|---|---|---|
| 313-316 | source_ros2 | KEEP_BOOTSTRAP | shared helper |
| 317-320 | print_separator | KEEP_TEMPORARILY | shared helper |
| 321-331 | print_header | KEEP_TEMPORARILY | shared helper |
| 332-340 | check_terminal | KEEP_TEMPORARILY | shared helper |
| 341-373 | open_terminal | KEEP_TEMPORARILY | shared helper |
| 374-392 | ask_yes_no | KEEP_TEMPORARILY | shared helper |
| 393-396 | make_timestamp | KEEP_TEMPORARILY | shared helper |
| 397-409 | get_latest_2d_map_yaml | KEEP_TEMPORARILY | shared helper |
| 410-422 | get_latest_3d_db | KEEP_TEMPORARILY | shared helper |
| 423-426 | clean_processes | KEEP_TEMPORARILY | shared helper |
| 427-430 | clean_base_processes | KEEP_TEMPORARILY | shared helper |
| 431-451 | print_real_base_config | KEEP_TEMPORARILY | shared helper |
| 452-489 | make_base_driver_cmd | KEEP_TEMPORARILY | shared helper |
| 490-500 | start_real_base_stack | KEEP_TEMPORARILY | shared helper |
| 501-526 | start_lidar_static_tf | KEEP_TEMPORARILY | shared helper |
| 527-567 | start_wheel_static_tf | KEEP_TEMPORARILY | shared helper |
| 568-587 | start_real_lidar_stack | KEEP_TEMPORARILY | shared helper |
| 588-602 | start_rviz | KEEP_TEMPORARILY | shared helper |
| 603-649 | make_rtabmap_mapping_cmd | KEEP_TEMPORARILY | shared helper |
| 650-688 | debug_sim_custom | KEEP_TEMPORARILY | shared helper |
| 689-731 | debug_mapping_3d | LEGACY_ONLY | 2 |
| 732-758 | debug_save_2d_map | LEGACY_ONLY | 3 |
| 759-790 | debug_navigation | LEGACY_ONLY | 4 |
| 791-797 | debug_teleop | LEGACY_ONLY | 5 |
| 798-804 | debug_rviz | LEGACY_ONLY | 6 |
| 805-865 | debug_check | KEEP_TEMPORARILY | shared helper |
| 866-871 | debug_clean | KEEP_TEMPORARILY | shared helper |
| 872-886 | debug_quick_drive | LEGACY_ONLY | 9 |
| 887-906 | debug_view_db | LEGACY_ONLY | 10 |
| 907-941 | debug_mapping_rgbd | LEGACY_ONLY | 11 |
| 942-962 | debug_real_base | DEAD_CANDIDATE | shared helper |
| 963-978 | debug_real_lidar_base_check | DEAD_CANDIDATE | shared helper |
| 979-1017 | debug_real_mapping | DEAD_CANDIDATE | shared helper |
| 1018-1050 | debug_real_navigation | DEAD_CANDIDATE | shared helper |
| 1051-1085 | debug_real_rectangle_or_line | DEAD_CANDIDATE | shared helper |
| 1086-1115 | debug_real_decision | DEAD_CANDIDATE | shared helper |
| 1116-1143 | show_menu | DEAD_CANDIDATE | shared helper |
| 1144-1175 | run_choice | DEAD_CANDIDATE | shared helper |
| 1176-1190 | main | DEAD_CANDIDATE | shared helper |
| 1191-1194 | is_dry_run | KEEP_TEMPORARILY | shared helper |
| 1195-1223 | setup_ros_env | KEEP_BOOTSTRAP | shared helper |
| 1224-1245 | ensure_run_dir | KEEP_TEMPORARILY | shared helper |
| 1246-1261 | validate_existing_run_dir | KEEP_TEMPORARILY | shared helper |
| 1262-1281 | ensure_global_run_dir | KEEP_TEMPORARILY | shared helper |
| 1282-1307 | run_with_workflow_lock | KEEP_TEMPORARILY | shared helper |
| 1308-1316 | print_command | KEEP_TEMPORARILY | shared helper |
| 1317-1325 | require_package | KEEP_TEMPORARILY | shared helper |
| 1326-1333 | require_packages | KEEP_TEMPORARILY | shared helper |
| 1334-1339 | pid_start_ticks | KEEP_TEMPORARILY | shared helper |
| 1340-1364 | component_record_valid | KEEP_TEMPORARILY | shared helper |
| 1365-1379 | component_session_status | KEEP_TEMPORARILY | shared helper |
| 1380-1383 | component_session_alive | KEEP_TEMPORARILY | shared helper |
| 1384-1399 | component_record_signal_safe | KEEP_TEMPORARILY | shared helper |
| 1400-1415 | wait_component_exit | KEEP_TEMPORARILY | shared helper |
| 1416-1434 | stop_unrecorded_session | KEEP_TEMPORARILY | shared helper |
| 1435-1454 | stop_unidentified_pid | KEEP_TEMPORARILY | shared helper |
| 1455-1624 | start_component | KEEP_TEMPORARILY | shared helper |
| 1625-1674 | safe_stop_component_locked | KEEP_TEMPORARILY | shared helper |
| 1675-1699 | safe_stop_component | KEEP_TEMPORARILY | shared helper |
| 1700-1735 | set_current_mode | KEEP_TEMPORARILY | shared helper |
| 1736-1743 | get_current_mode | KEEP_TEMPORARILY | shared helper |
| 1744-1751 | get_last_mode | KEEP_TEMPORARILY | shared helper |
| 1752-1766 | get_mode_flag | KEEP_TEMPORARILY | shared helper |
| 1767-1831 | safe_cleanup_all | KEEP_TEMPORARILY | shared helper |
| 1832-1854 | prompt_bool | KEEP_TEMPORARILY | shared helper |
| 1855-1861 | validate_port | KEEP_TEMPORARILY | shared helper |
| 1862-1879 | list_serial_devices | KEEP_TEMPORARILY | shared helper |
| 1880-1898 | prompt_serial_port | KEEP_TEMPORARILY | shared helper |
| 1899-1957 | resolve_c1_serial_port | KEEP_TEMPORARILY | shared helper |
| 1958-1994 | prompt_base_transport | KEEP_TEMPORARILY | shared helper |
| 1995-2015 | prompt_base_udp_endpoint | KEEP_TEMPORARILY | shared helper |
| 2016-2106 | build_base_driver_command | KEEP_TEMPORARILY | shared helper |
| 2107-2141 | validate_protocol5_imu_settings | KEEP_TEMPORARILY | shared helper |
| 2142-2209 | validate_protocol5_communication_settings | KEEP_TEMPORARILY | shared helper |
| 2210-2217 | print_protocol5_communication_contract | KEEP_TEMPORARILY | shared helper |
| 2218-2240 | validate_protocol5_ultrasonic_settings | KEEP_TEMPORARILY | shared helper |
| 2241-2248 | print_protocol5_ultrasonic_contract | KEEP_TEMPORARILY | shared helper |
| 2249-2275 | apply_protocol5_hard_stop_distance | KEEP_TEMPORARILY | shared helper |
| 2276-2286 | build_protocol5_base_driver_command | KEEP_TEMPORARILY | shared helper |
| 2287-2295 | append_protocol5_ultrasonic_driver_parameters | KEEP_TEMPORARILY | shared helper |
| 2296-2303 | protocol5_message_field | KEEP_TEMPORARILY | shared helper |
| 2304-2419 | protocol5_topic_rate_at_least | KEEP_TEMPORARILY | shared helper |
| 2420-2493 | protocol5_parameter_snapshot_ready | KEEP_TEMPORARILY | shared helper |
| 2494-2529 | verify_protocol5_communication_parameters | KEEP_TEMPORARILY | shared helper |
| 2530-2690 | run_protocol5_communication_link_check | KEEP_TEMPORARILY | shared helper |
| 2691-2734 | run_protocol5_imu_link_check | KEEP_TEMPORARILY | shared helper |
| 2735-2792 | request_protocol5_mode | KEEP_TEMPORARILY | shared helper |
| 2793-2847 | verify_protocol5_command_echo | KEEP_TEMPORARILY | shared helper |
| 2848-2871 | verify_protocol5_imu_parameters | KEEP_TEMPORARILY | shared helper |
| 2872-2895 | verify_protocol5_ultrasonic_parameters | KEEP_TEMPORARILY | shared helper |
| 2896-2906 | protocol5_ultrasonic_field_value | KEEP_TEMPORARILY | shared helper |
| 2907-2922 | protocol5_diagnostic_value_from_sample | KEEP_TEMPORARILY | shared helper |
| 2923-2949 | print_protocol5_ultrasonic_failure_diagnostics | KEEP_TEMPORARILY | shared helper |
| 2950-3035 | print_protocol5_imu_failure_diagnostics | KEEP_TEMPORARILY | shared helper |
| 3036-3154 | run_protocol5_ultrasonic_link_check | KEEP_TEMPORARILY | shared helper |
| 3155-3182 | build_protocol41_bench_base_driver_command | KEEP_TEMPORARILY | shared helper |
| 3183-3194 | build_protocol43b_base_driver_command | KEEP_TEMPORARILY | shared helper |
| 3195-3203 | build_protocol5_supervised_base_driver_command | KEEP_TEMPORARILY | shared helper |
| 3204-3215 | build_protocol43_gate_review_base_driver_command | KEEP_TEMPORARILY | shared helper |
| 3216-3259 | verify_protocol43_gate_review_base_driver_contract | KEEP_TEMPORARILY | shared helper |
| 3260-3297 | verify_protocol43b_base_driver_contract | KEEP_TEMPORARILY | shared helper |
| 3298-3354 | verify_protocol5_supervised_base_driver_contract | KEEP_TEMPORARILY | shared helper |
| 3355-3364 | ros_parameter_value | KEEP_TEMPORARILY | shared helper |
| 3365-3384 | base_driver_parameter_snapshot_value | KEEP_TEMPORARILY | shared helper |
| 3385-3419 | protocol41_bench_parameter_equals | KEEP_TEMPORARILY | shared helper |
| 3420-3478 | verify_protocol41_bench_base_driver_contract | KEEP_TEMPORARILY | shared helper |
| 3479-3495 | node_exists | KEEP_TEMPORARILY | shared helper |
| 3496-3510 | capture_graph_snapshot | KEEP_TEMPORARILY | shared helper |
| 3511-3547 | topic_publisher_count | KEEP_TEMPORARILY | shared helper |
| 3548-3579 | topic_subscription_count | KEEP_TEMPORARILY | shared helper |
| 3580-3599 | topic_publisher_nodes | KEEP_TEMPORARILY | shared helper |
| 3600-3619 | topic_subscription_nodes | KEEP_TEMPORARILY | shared helper |
| 3620-3627 | tf_edge_probe | KEEP_TEMPORARILY | shared helper |
| 3628-3642 | tf_edge_count | KEEP_TEMPORARILY | shared helper |
| 3643-3662 | require_pgrep_absent | KEEP_TEMPORARILY | shared helper |
| 3663-3668 | preflight_no_software_mcu | KEEP_TEMPORARILY | shared helper |
| 3669-3678 | ps_lines_matching_regex | KEEP_TEMPORARILY | shared helper |
| 3679-3742 | os_process_lines | KEEP_TEMPORARILY | shared helper |
| 3743-3753 | os_process_count | KEEP_TEMPORARILY | shared helper |
| 3754-3765 | reject_os_component | KEEP_TEMPORARILY | shared helper |
| 3766-3829 | os_startup_wrapper_lines | KEEP_TEMPORARILY | shared helper |
| 3830-3841 | reject_startup_wrapper | KEEP_TEMPORARILY | shared helper |
| 3842-3884 | ros_component_nodes | KEEP_TEMPORARILY | shared helper |
| 3885-3895 | reject_ros_component | KEEP_TEMPORARILY | shared helper |
| 3896-3901 | reject_component_anywhere | KEEP_TEMPORARILY | shared helper |
| 3902-3905 | canonical_device_path | KEEP_TEMPORARILY | shared helper |
| 3906-3916 | reject_same_serial_device | KEEP_TEMPORARILY | shared helper |
| 3917-3927 | preflight_no_duplicate_nodes | KEEP_TEMPORARILY | shared helper |
| 3928-3945 | preflight_no_speed_publishers | KEEP_TEMPORARILY | shared helper |
| 3946-3951 | preflight_real_common_cached | KEEP_TEMPORARILY | shared helper |
| 3952-3967 | preflight_start_real_base | KEEP_TEMPORARILY | shared helper |
| 3968-3982 | require_udp_listener_absent | KEEP_TEMPORARILY | shared helper |
| 3983-3995 | reject_protocol41_bench_motion_processes | KEEP_TEMPORARILY | shared helper |
| 3996-4008 | reject_protocol41_bench_motion_nodes | KEEP_TEMPORARILY | shared helper |
| 4009-4051 | preflight_start_protocol41_bench | KEEP_TEMPORARILY | shared helper |
| 4052-4077 | preflight_protocol41_bench_action | KEEP_TEMPORARILY | shared helper |
| 4078-4093 | prompt_protocol41_keyboard_control | KEEP_TEMPORARILY | shared helper |
| 4094-4105 | nav2_any_node_exists | KEEP_TEMPORARILY | shared helper |
| 4106-4158 | preflight_start_real_joint | KEEP_TEMPORARILY | shared helper |
| 4159-4205 | run_protocol42_readiness_check | KEEP_TEMPORARILY | shared helper |
| 4206-4216 | run_protocol42_acceptance_check | KEEP_TEMPORARILY | shared helper |
| 4217-4220 | run_mode24_readiness_check | KEEP_TEMPORARILY | shared helper |
| 4221-4238 | base_driver_installed_executable | KEEP_TEMPORARILY | shared helper |
| 4239-4254 | report_base_driver_exit_code | KEEP_TEMPORARILY | shared helper |
| 4255-4288 | load_protocol42_base_driver_start_plan | KEEP_TEMPORARILY | shared helper |
| 4289-4331 | run_protocol42_startup_check | KEEP_TEMPORARILY | shared helper |
| 4332-4458 | start_and_verify_protocol42_base_driver | KEEP_TEMPORARILY | shared helper |
| 4459-4483 | require_safe_base_prerequisite | KEEP_TEMPORARILY | shared helper |
| 4484-4499 | preflight_tf_edge_absent | KEEP_TEMPORARILY | shared helper |
| 4500-4511 | preflight_tf_edge_present_once | KEEP_TEMPORARILY | shared helper |
| 4512-4637 | preflight_navigation_framework | KEEP_TEMPORARILY | shared helper |
| 4638-4659 | verify_nav2_output_contract | KEEP_TEMPORARILY | shared helper |
| 4660-4710 | topic_expected_in_mode | KEEP_TEMPORARILY | shared helper |
| 4711-4714 | topic_has_sample | KEEP_TEMPORARILY | shared helper |
| 4715-4723 | base_state_reports_odom_invalid | KEEP_TEMPORARILY | shared helper |
| 4724-4730 | base_driver_configured_rate_hz | KEEP_TEMPORARILY | shared helper |
| 4731-4851 | health_topic | KEEP_TEMPORARILY | shared helper |
| 4852-4886 | health_tf_edge | KEEP_TEMPORARILY | shared helper |
| 4887-4937 | debug_env_check_new | RUNTIME_VALIDATION_REQUIRED | 1 |
| 4938-5104 | debug_health_new | RUNTIME_VALIDATION_REQUIRED | 7 |
| 5105-5110 | debug_clean_new | RUNTIME_VALIDATION_REQUIRED | 8 |
| 5111-5141 | debug_real_base_new | RUNTIME_VALIDATION_REQUIRED | 12 |
| 5142-5172 | prepare_protocol43_acceptance_dir | KEEP_TEMPORARILY | shared helper |
| 5173-5187 | write_protocol43_acceptance_checksum | KEEP_TEMPORARILY | shared helper |
| 5188-5282 | debug_protocol43_ultrasonic_new | RUNTIME_VALIDATION_REQUIRED | 25 |
| 5283-5304 | preflight_protocol43b_action | KEEP_TEMPORARILY | shared helper |
| 5305-5317 | preflight_protocol43b_drive | KEEP_TEMPORARILY | shared helper |
| 5318-5360 | run_protocol43b_zero_gate | KEEP_TEMPORARILY | shared helper |
| 5361-5385 | require_protocol43b_real_acceptance | KEEP_TEMPORARILY | shared helper |
| 5386-5421 | require_protocol43_mapping_acceptance | KEEP_TEMPORARILY | shared helper |
| 5422-5444 | run_protocol43_stack_gate | KEEP_TEMPORARILY | shared helper |
| 5445-5473 | protocol43b_cleanup | KEEP_TEMPORARILY | shared helper |
| 5474-5502 | verify_protocol43b_record | KEEP_TEMPORARILY | shared helper |
| 5503-5509 | finalize_protocol43b_record | KEEP_TEMPORARILY | shared helper |
| 5510-5560 | print_protocol43b_steps | KEEP_TEMPORARILY | shared helper |
| 5561-5570 | print_protocol43b_keyboard_quick_guide | KEEP_TEMPORARILY | shared helper |
| 5571-5775 | debug_protocol43b_supervised_new | RUNTIME_VALIDATION_REQUIRED | 26 |
| 5776-5815 | debug_simple_chassis_teleop | RUNTIME_VALIDATION_REQUIRED | 46, 42.5 |
| 5816-5879 | debug_simple_chassis_straight_traj | RUNTIME_VALIDATION_REQUIRED | 46.1 |
| 5880-6304 | debug_rtabmap_washbot_topics_test | RUNTIME_VALIDATION_REQUIRED | 47 |
| 6305-6317 | wait_for_protocol41_bench_base_driver | KEEP_TEMPORARILY | shared helper |
| 6318-6345 | wait_for_rtabmap_node | KEEP_TEMPORARILY | shared helper |
| 6346-6390 | wait_for_oak_rgbd_topics | KEEP_TEMPORARILY | shared helper |
| 6391-6422 | wait_for_wheel_odom_message | KEEP_TEMPORARILY | shared helper |
| 6423-6437 | protocol41_bench_run_node | KEEP_TEMPORARILY | shared helper |
| 6438-6467 | protocol41_bench_cleanup | KEEP_TEMPORARILY | shared helper |
| 6468-6580 | debug_protocol41_bench_new | RUNTIME_VALIDATION_REQUIRED | 22 |
| 6581-6616 | debug_protocol42_calibration_new | RUNTIME_VALIDATION_REQUIRED | 23 |
| 6617-6638 | postcheck_real_joint | KEEP_TEMPORARILY | shared helper |
| 6639-6736 | debug_real_joint_new | RUNTIME_VALIDATION_REQUIRED | 13 |
| 6737-6760 | postcheck_mapping | KEEP_TEMPORARILY | shared helper |
| 6761-6778 | postcheck_mapping_ekf | KEEP_TEMPORARILY | shared helper |
| 6779-6808 | preflight_mapping_keyboard_control | KEEP_TEMPORARILY | shared helper |
| 6809-6842 | run_mapping_keyboard_control | KEEP_TEMPORARILY | shared helper |
| 6843-6850 | debug_mapping_keyboard_new | RUNTIME_VALIDATION_REQUIRED | 24 |
| 6851-6869 | mapping_base_lifecycle_action | KEEP_TEMPORARILY | shared helper |
| 6870-7064 | debug_mapping_new | RUNTIME_VALIDATION_REQUIRED | 14.1 |
| 7065-7095 | preflight_protocol43_mapping_components | KEEP_TEMPORARILY | shared helper |
| 7096-7131 | postcheck_protocol43_mapping_stage | KEEP_TEMPORARILY | shared helper |
| 7132-7160 | preflight_protocol43_mapping_keyboard | KEEP_TEMPORARILY | shared helper |
| 7161-7201 | run_protocol43_mapping_keyboard | KEEP_TEMPORARILY | shared helper |
| 7202-7359 | debug_protocol43_mapping_new | RUNTIME_VALIDATION_REQUIRED | 14.4 |
| 7360-7378 | preflight_workbay_mapping_preview | KEEP_TEMPORARILY | shared helper |
| 7379-7424 | debug_workbay_mapping_preview | RUNTIME_VALIDATION_REQUIRED | 14.2 |
| 7425-7441 | debug_workbay_mapping_execute_locked | KEEP_TEMPORARILY | 14.3 |
| 7442-7463 | debug_workbay_mapping_submenu | RUNTIME_VALIDATION_REQUIRED | 14 |
| 7464-7532 | debug_protocol43_map_save_new | RUNTIME_VALIDATION_REQUIRED | 27 |
| 7533-7630 | debug_navigation_new | RUNTIME_VALIDATION_REQUIRED | 15 |
| 7631-7645 | resolve_latest_wheel_stops_yaml | KEEP_TEMPORARILY | shared helper |
| 7646-7839 | debug_nav2_follow_48_export | RUNTIME_VALIDATION_REQUIRED | 49 |
| 7840-7869 | preflight_protocol43_localization_keyboard | KEEP_TEMPORARILY | shared helper |
| 7870-7905 | run_protocol43_localization_keyboard | KEEP_TEMPORARILY | shared helper |
| 7906-8063 | debug_protocol43_localization_new | RUNTIME_VALIDATION_REQUIRED | 28 |
| 8064-8073 | debug_rectangle_locked | KEEP_TEMPORARILY | 16 |
| 8074-8082 | debug_decision_locked | KEEP_TEMPORARILY | 17 |
| 8083-8106 | preflight_software_regression | KEEP_TEMPORARILY | shared helper |
| 8107-8233 | debug_protocol4_regression | RUNTIME_VALIDATION_REQUIRED | 18 |
| 8234-8245 | run_foreground | KEEP_TEMPORARILY | shared helper |
| 8246-8304 | debug_navigation_static_check | RUNTIME_VALIDATION_REQUIRED | 19 |
| 8305-8359 | debug_logs_new | RUNTIME_VALIDATION_REQUIRED | 20 |
| 8360-8404 | debug_arbiter_independent | RUNTIME_VALIDATION_REQUIRED | 21 |
| 8405-8413 | motion_chain_lifecycle_active | KEEP_TEMPORARILY | shared helper |
| 8414-8432 | motion_chain_topic_contract | KEEP_TEMPORARILY | shared helper |
| 8433-8446 | motion_chain_require_no_publishers | KEEP_TEMPORARILY | shared helper |
| 8447-8606 | debug_motion_chain_isolated | RUNTIME_VALIDATION_REQUIRED | 29 |
| 8607-8611 | stop_protocol43_gate_review | KEEP_TEMPORARILY | shared helper |
| 8612-8905 | debug_protocol43_gate_review_new | RUNTIME_VALIDATION_REQUIRED | 30 |
| 8906-8918 | legacy_locked | KEEP_TEMPORARILY | shared helper |
| 8919-8942 | legacy_show_commands | RUNTIME_VALIDATION_REQUIRED | 90 |
| 8943-8951 | legacy_open_terminal_locked | KEEP_TEMPORARILY | shared helper |
| 8952-8955 | legacy_start_lidar_static_tf_locked | KEEP_TEMPORARILY | shared helper |
| 8956-8959 | legacy_start_wheel_static_tf_locked | KEEP_TEMPORARILY | shared helper |
| 8960-8963 | legacy_start_real_base_stack_locked | KEEP_TEMPORARILY | shared helper |
| 8964-8968 | legacy_start_real_lidar_stack_locked | KEEP_TEMPORARILY | shared helper |
| 8969-8972 | debug_real_base | KEEP_TEMPORARILY | shared helper |
| 8973-8976 | debug_real_lidar_base_check | KEEP_TEMPORARILY | shared helper |
| 8977-8980 | debug_real_mapping | KEEP_TEMPORARILY | shared helper |
| 8981-8984 | debug_real_navigation | KEEP_TEMPORARILY | shared helper |
| 8985-8988 | debug_real_rectangle_or_line | KEEP_TEMPORARILY | shared helper |
| 8989-8996 | debug_real_decision | KEEP_TEMPORARILY | shared helper |
| 8997-9025 | setup_isolated_validation_domain | KEEP_TEMPORARILY | shared helper |
| 9026-9048 | validation_src_script | KEEP_TEMPORARILY | shared helper |
| 9049-9189 | debug_mapping_validation_run | RUNTIME_VALIDATION_REQUIRED | 31, 31.1, 31.2, 31.3, 31.4, 31.5, 31.6 |
| 9190-9291 | debug_vision_geometry_run | RUNTIME_VALIDATION_REQUIRED | 32, 32.1, 32.2, 32.3, 32.4, 32.5, 32.6, 32.7, 32.8 |
| 9292-9394 | debug_perception_integration_run | RUNTIME_VALIDATION_REQUIRED | 33, 33.1, 33.2, 33.3, 33.4, 33.5, 33.6, 33.7, 33.8 |
| 9395-9457 | debug_path_planner_run | RUNTIME_VALIDATION_REQUIRED | 34, 34.1, 34.2 |
| 9458-9502 | debug_protocol44_prerequisite_gate | V2_REPLACED | 35 |
| 9503-9507 | protocol44_step41_cleanup | KEEP_TEMPORARILY | shared helper |
| 9508-9643 | debug_protocol44_step41 | RUNTIME_VALIDATION_REQUIRED | 36 |
| 9644-9714 | debug_protocol44_step42 | RUNTIME_VALIDATION_REQUIRED | 37 |
| 9715-9791 | debug_protocol44_step43 | RUNTIME_VALIDATION_REQUIRED | 38 |
| 9792-9880 | debug_protocol44_step44 | RUNTIME_VALIDATION_REQUIRED | 39 |
| 9881-9898 | debug_protocol5_odom_trust_live | RUNTIME_VALIDATION_REQUIRED | 45 |
| 9899-10097 | debug_protocol5_imu_static_acceptance | RUNTIME_VALIDATION_REQUIRED | 40 |
| 10098-10292 | debug_protocol5_imu_covariance_calibration | RUNTIME_VALIDATION_REQUIRED | 44 |
| 10293-10426 | debug_protocol5_imu_axis_calibration | RUNTIME_VALIDATION_REQUIRED | 43 |
| 10427-10438 | semantic_stack_available | KEEP_TEMPORARILY | shared helper |
| 10439-10448 | preflight_semantic_stack_start | KEEP_TEMPORARILY | shared helper |
| 10449-10459 | preflight_vehicle_lidar_follow | KEEP_TEMPORARILY | shared helper |
| 10460-10501 | debug_mapping_semantic_stack_start | KEEP_TEMPORARILY | shared helper |
| 10502-10529 | debug_mapping_semantic_manual_test | KEEP_TEMPORARILY | shared helper |
| 10530-10623 | debug_lap1_follow_stack_start | RUNTIME_VALIDATION_REQUIRED | 42.1, 42.2 |
| 10624-10647 | debug_mapping_semantic_capture_once | KEEP_TEMPORARILY | shared helper |
| 10648-10707 | debug_mapping_semantic_motion_choice | RUNTIME_VALIDATION_REQUIRED | 41.4 |
| 10708-10750 | debug_mapping_semantic_export_cloud | RUNTIME_VALIDATION_REQUIRED | 41.5 |
| 10751-10812 | debug_mapping_semantic_run | RUNTIME_VALIDATION_REQUIRED | 41, 41.1, 41.2, 41.3 |
| 10813-10833 | debug_vehicle_lidar_follow_execute_locked | RUNTIME_VALIDATION_REQUIRED | 42.4 |
| 10834-10895 | debug_vehicle_lidar_follow_run | RUNTIME_VALIDATION_REQUIRED | 42, 42.3 |
| 10896-10925 | debug_wheel_stop_rect_stack_start | KEEP_TEMPORARILY | shared helper |
| 10926-10955 | debug_wheel_stop_modes_run_tool | KEEP_TEMPORARILY | shared helper |
| 10956-11002 | debug_wheel_stop_save_slam_map | KEEP_TEMPORARILY | shared helper |
| 11003-11119 | debug_wheel_stop_export | V2_REPLACED | 48.3 |
| 11120-11220 | ensure_protocol5_base_for_follow48 | KEEP_TEMPORARILY | shared helper |
| 11221-11244 | start_follow48_motion_bridge | KEEP_TEMPORARILY | shared helper |
| 11245-11250 | _follow48_read_float_topic | KEEP_TEMPORARILY | shared helper |
| 11251-11270 | _follow48_format_measure | KEEP_TEMPORARILY | shared helper |
| 11271-11291 | watch_mode48_1_until_done | KEEP_TEMPORARILY | shared helper |
| 11292-11357 | watch_follow48_until_done | KEEP_TEMPORARILY | shared helper |
| 11358-11431 | wait_mode48_1_sync_ready | KEEP_TEMPORARILY | shared helper |
| 11432-11439 | normalize_mode48_1_start_confirmation | KEEP_TEMPORARILY | shared helper |
| 11440-11550 | debug_wheel_stop_follow_session | RUNTIME_VALIDATION_REQUIRED | 48.1-legacy |
| 11551-11585 | debug_wheel_stop_modes_run | RUNTIME_VALIDATION_REQUIRED | 48, 48.1, 48.2 |
| 11586-11638 | debug_protocol5_spray_run | RUNTIME_VALIDATION_REQUIRED | 50, 50.1, 50.2, 50.3 |
| 11639-11710 | show_menu | KEEP_BOOTSTRAP | shared helper |
| 11711-11823 | run_choice | KEEP_BOOTSTRAP | shared helper |
| 11824-11852 | main | KEEP_BOOTSTRAP | shared helper |
