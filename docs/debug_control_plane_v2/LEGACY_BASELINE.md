# Legacy baseline

```json
{
  "base_commit": "4b88a768d4c1714c5b07d55e5388e8d8b9837f32",
  "sha256": "dc07a6ed234f3e41d46710cfb504b67cbafd8811fc20029b82a92eb3cf53b854",
  "lines": 11852,
  "function_definitions": 286,
  "unique_functions": 277,
  "duplicates": {
    "debug_real_base": 2,
    "debug_real_lidar_base_check": 2,
    "debug_real_mapping": 2,
    "debug_real_navigation": 2,
    "debug_real_rectangle_or_line": 2,
    "debug_real_decision": 2,
    "show_menu": 2,
    "run_choice": 2,
    "main": 2
  },
  "reachable_modes": 97,
  "final_definitions": {
    "show_menu": 11639,
    "run_choice": 11711,
    "main": 11824
  }
}
```

## Overridden definitions

- `debug_real_base`: 942, 8969
- `debug_real_lidar_base_check`: 963, 8973
- `debug_real_mapping`: 979, 8977
- `debug_real_navigation`: 1018, 8981
- `debug_real_rectangle_or_line`: 1051, 8985
- `debug_real_decision`: 1086, 8989
- `show_menu`: 1116, 11639
- `run_choice`: 1144, 11711
- `main`: 1176, 11824

Only final definitions are dispatch authority. Bash resolves function names at call time; earlier definitions are not separate implementations reachable by that name. Potential references are conservatively recorded in legacy_functions.json; dynamic evaluation is NOT proven. No function was deleted.

## Final menu

```bash
show_menu() {
    print_header
    echo -e "${BOLD}安全集成菜单：${NC}"
    echo ""
    echo "  1   环境与组件检查"
    echo ""
    echo "  2   无车RTAB-Map建图"
    echo "  3   保存旧2D地图"
    echo "  4   仿真Nav2"
    echo "  5   /cmd_vel键盘控制（请确认控制目标）"
    echo "  6   RViz入口"
    echo "  7   系统状态和导航健康检查"
    echo "  8   安全清理debug.sh记录的进程"
    echo "  9   快速驾驶（请确认控制目标）"
    echo "  10  RTAB-Map数据库查看"
    echo "  11  有车融合建图"
    echo ""
    echo "真实机器人无运动框架："
    echo "  12  Protocol 5真实下位机+四路超声+IMU无运动通信"
    echo "  13  Protocol 5真实下位机+四路超声+C1+IMU无运动联合检查"
    echo "  14  工位建图子菜单（14.1/14.2/14.3/14.4）"
    echo "  15  新版定位和Nav2未激活框架"
    echo "  16  旧矩形巡航（安全锁定）"
    echo "  17  旧行为树/洗车总任务（安全锁定）"
    echo ""
    echo "高级工具："
    echo "  18  Protocol 4/5软件回归测试"
    echo "  19  导航框架静态检查"
    echo "  20  日志和PID查看"
    echo "  21  cmd_vel_arbiter独立启动（不接底盘）"
    echo "  22  Protocol 4.1键盘底盘控制"
    echo "  23  Protocol 4.2轮式里程计验收与标定记录（不驱动）"
    echo "  24  Protocol 5建图固定低速键盘控制（需已有建图模式）"
    echo "  25  四路超声波无运动兼容验收（Protocol 4.3 profile）"
    echo "  26  Protocol 5四路超声受监督低速障碍停车兼容验收"
    echo "  27  Protocol 4.3地图与pose graph成套保存"
    echo "  28  Protocol 4.3保存地图定位验收（Nav2不启动）"
    echo "  29  阶段D软件运动链隔离检查（不接底盘）"
    echo "  30  阶段F真实上位机无运动门控回审（输出锁定）"
    echo ""
    echo "隔离验证（合入包，不接底盘）："
    echo "  31  bringup离线建图定位验证（真机建图用14.4）"
    echo "  32  视觉几何验证（washbot_sight geometry / PIDNet；TF/规划见33/34）"
    echo "  33  感知TF验证（washbot_sight perception）"
    echo "  34  路径规划验证（washbot_decision planner，execution锁定）"
    echo "  35  Protocol 4.4阶段0完整签署验收（只读、零运动）"
    echo "  36  Protocol 4.4步骤4.1台架（默认local；real需机械隔离授权）"
    echo "  37  Protocol 4.4步骤4.2标定工具（默认local；review只读复核）"
    echo "  38  Protocol 4.4步骤4.3维护/Flash工具（默认local；review只读复核）"
    echo "  39  Protocol 4.4步骤4.4 base-only闭环工具（默认local；review只读复核）"
    echo "  40  Protocol 5 IMU水平静态验收（只读/无运动）"
    echo "  43  Protocol 5 IMU轴向标定（静置+前冲+逆时针；映射改MCU）"
    echo "  44  Protocol 5 IMU协方差标定（PHASE=static|slow|merge；APPLY=1写入）"
    echo "  45  Protocol 5 odom衔接自适应信任（straight/turn on/off对比）"
    echo "  46  Protocol 5简易底盘键盘（WASD点按累加，无超声门控；41.4①/42.5同此）"
    echo "  46.1 简易底盘连续直行（默认1.6m无中停+全面诊断CSV；同46运动栈+/odom）"
    echo "  47  一键：…+RTAB+语义0.5m捕获+键盘；退出导出PLY"
    echo ""
    echo "第一圈语义+贴车（分两路；挪车用46简易底盘，超声验收仍用26）："
    echo "  41  建图+分割（41.4 自动实机起栈；41.1 隔离域可用 WASHBOT_SEMANTIC_REAL=1）"
    echo "  42  贴车绕圈子菜单（42.1–42.5；默认矩形停点）"
    echo "  48  轮停点流程：自动底盘→确认绕圈→导出（见 docs/WHEEL_STOP_MODES.md）"
    echo "  50  Protocol 5喷头只读验收（50.1自动环境匹配 /50.2 UDP纯接收 /50.3人工动作清单）"
    echo "  49  Nav2跟随48导出绕车路径（posegraph+wheel_stops→FollowPath；默认不接底盘）"
    echo "  90  Legacy旧命令只读查看"
    echo ""
    echo "  0   退出"
    echo ""
    echo "FINAL_MOTION_CHAIN_READY=${FINAL_MOTION_CHAIN_READY}"
    echo "WASHBOT_DRY_RUN=${WASHBOT_DRY_RUN}"
}
```

## Final dispatcher

```bash
run_choice() {
    local choice="$1"
    shift || true

    case "${choice}" in
        1) debug_env_check_new ;;
        2) run_with_workflow_lock debug_mapping_3d ;;
        3) run_with_workflow_lock debug_save_2d_map ;;
        4) run_with_workflow_lock debug_navigation ;;
        5) run_with_workflow_lock debug_teleop ;;
        6) run_with_workflow_lock debug_rviz ;;
        7) debug_health_new ;;
        8) run_with_workflow_lock debug_clean_new ;;
        9) run_with_workflow_lock debug_quick_drive ;;
        10) run_with_workflow_lock debug_view_db ;;
        11) run_with_workflow_lock debug_mapping_rgbd ;;
        12) run_with_workflow_lock debug_real_base_new ;;
        13) run_with_workflow_lock debug_real_joint_new ;;
        14) debug_workbay_mapping_submenu ;;
        14.1) run_with_workflow_lock debug_mapping_new ;;
        14.2) run_with_workflow_lock debug_workbay_mapping_preview ;;
        14.3) debug_workbay_mapping_execute_locked ;;
        14.4) run_with_workflow_lock debug_protocol43_mapping_new ;;
        15) run_with_workflow_lock debug_navigation_new ;;
        16) debug_rectangle_locked ;;
        17) debug_decision_locked ;;
        18) run_with_workflow_lock debug_protocol4_regression ;;
        19) run_with_workflow_lock debug_navigation_static_check ;;
        20) debug_logs_new ;;
        21) run_with_workflow_lock debug_arbiter_independent ;;
        22) run_with_workflow_lock debug_protocol41_bench_new ;;
        23) run_with_workflow_lock debug_protocol42_calibration_new ;;
        24) run_with_workflow_lock debug_mapping_keyboard_new ;;
        25) run_with_workflow_lock debug_protocol43_ultrasonic_new ;;
        26) run_with_workflow_lock debug_protocol43b_supervised_new ;;
        27) run_with_workflow_lock debug_protocol43_map_save_new ;;
        28) run_with_workflow_lock debug_protocol43_localization_new ;;
        29) run_with_workflow_lock debug_motion_chain_isolated ;;
        30) run_with_workflow_lock debug_protocol43_gate_review_new ;;
        31) run_with_workflow_lock debug_mapping_validation_run "$@" ;;
        31.1) run_with_workflow_lock debug_mapping_validation_run static "$@" ;;
        31.2) run_with_workflow_lock debug_mapping_validation_run synthetic "$@" ;;
        31.3) run_with_workflow_lock debug_mapping_validation_run diagnostics "$@" ;;
        31.4) run_with_workflow_lock debug_mapping_validation_run rviz "$@" ;;
        31.5) run_with_workflow_lock debug_mapping_validation_run cleanup "$@" ;;
        31.6) debug_mapping_validation_run real ;;
        32) run_with_workflow_lock debug_vision_geometry_run "$@" ;;
        32.1) run_with_workflow_lock debug_vision_geometry_run synthetic "$@" ;;
        32.2) run_with_workflow_lock debug_vision_geometry_run tf "$@" ;;
        32.3) run_with_workflow_lock debug_vision_geometry_run planner "$@" ;;
        32.4) run_with_workflow_lock debug_vision_geometry_run rviz "$@" ;;
        32.5) run_with_workflow_lock debug_vision_geometry_run benchmark "$@" ;;
        32.6) run_with_workflow_lock debug_vision_geometry_run diagnostics "$@" ;;
        32.7) run_with_workflow_lock debug_vision_geometry_run real-camera "$@" ;;
        32.8) run_with_workflow_lock debug_vision_geometry_run ground-mount "$@" ;;
        33) run_with_workflow_lock debug_perception_integration_run "$@" ;;
        33.1) run_with_workflow_lock debug_perception_integration_run static "$@" ;;
        33.2) run_with_workflow_lock debug_perception_integration_run dynamic "$@" ;;
        33.3) run_with_workflow_lock debug_perception_integration_run mapping "$@" ;;
        33.4) run_with_workflow_lock debug_perception_integration_run planner "$@" ;;
        33.5) run_with_workflow_lock debug_perception_integration_run rviz "$@" ;;
        33.6) run_with_workflow_lock debug_perception_integration_run diagnostics "$@" ;;
        33.7) run_with_workflow_lock debug_perception_integration_run rosbag "$@" ;;
        33.8) debug_perception_integration_run real ;;
        34) run_with_workflow_lock debug_path_planner_run "$@" ;;
        34.1) run_with_workflow_lock debug_path_planner_run rectangle "$@" ;;
        34.2) run_with_workflow_lock debug_path_planner_run trapezoid "$@" ;;
        35) run_with_workflow_lock debug_protocol44_prerequisite_gate ;;
        36) run_with_workflow_lock debug_protocol44_step41 "$@" ;;
        37) run_with_workflow_lock debug_protocol44_step42 "$@" ;;
        38) run_with_workflow_lock debug_protocol44_step43 "$@" ;;
        39) run_with_workflow_lock debug_protocol44_step44 "$@" ;;
        40) run_with_workflow_lock debug_protocol5_imu_static_acceptance "$@" ;;
        43) run_with_workflow_lock debug_protocol5_imu_axis_calibration "$@" ;;
        44) run_with_workflow_lock debug_protocol5_imu_covariance_calibration "$@" ;;
        45) run_with_workflow_lock debug_protocol5_odom_trust_live "$@" ;;
        46) run_with_workflow_lock debug_simple_chassis_teleop ;;
        46.1) run_with_workflow_lock debug_simple_chassis_straight_traj ;;
        47) run_with_workflow_lock debug_rtabmap_washbot_topics_test ;;
        41) debug_mapping_semantic_run "$@" ;;
        41.1) debug_mapping_semantic_run 41.1 ;;
        41.2) debug_mapping_semantic_run 41.2 ;;
        41.3) debug_mapping_semantic_run 41.3 ;;
        41.4) run_with_workflow_lock debug_mapping_semantic_motion_choice ;;
        41.5) debug_mapping_semantic_export_cloud ;;
        42) debug_vehicle_lidar_follow_run "$@" ;;
        42.1) run_with_workflow_lock debug_lap1_follow_stack_start false false ;;
        42.2) run_with_workflow_lock debug_lap1_follow_stack_start true false ;;
        42.3) debug_vehicle_lidar_follow_run 42.3 ;;
        42.4) debug_vehicle_lidar_follow_execute_locked ;;
        42.5) run_with_workflow_lock debug_simple_chassis_teleop ;;
        48) debug_wheel_stop_modes_run "$@" ;;
        48.1) debug_wheel_stop_modes_run 48.1 ;;
        48.1-legacy) run_with_workflow_lock debug_wheel_stop_follow_session false mode48_1_geometry ;;
        48.2) debug_wheel_stop_modes_run 48.2 ;;
        48.3) debug_wheel_stop_export ;;
        50) debug_protocol5_spray_run "$@" ;;
        50.1) debug_protocol5_spray_run 50.1 ;;
        50.2) debug_protocol5_spray_run 50.2 ;;
        50.3) debug_protocol5_spray_run 50.3 ;;
        49) run_with_workflow_lock debug_nav2_follow_48_export ;;
        90) legacy_show_commands ;;
        0)
            echo "退出 WashBot 调试工具。"
            return 0
            ;;
        *)
            echo -e "${RED}无效选择：${choice}${NC}"
            return 1
            ;;
    esac
}
```

The exit entry 0 and default error branch are not counted in the 97 selectable commands. Each command is preserved in legacy_modes.json.
