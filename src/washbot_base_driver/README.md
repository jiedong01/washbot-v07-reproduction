# washbot_base_driver

WashBot ROS 2 Protocol 4 底盘驱动。Protocol 4.0、4.1、4.2、4.3、4.4 共用
`AA 55`/version `0x01`/CRC16-MODBUS codec，由 `protocol_version`
选择阶段行为。

## 接口

- 订阅配置的 `cmd_topic`（默认 `/cmd_vel`）；
- 发布 `/base/state`、`/base/safety_state`、`/diagnostics`；
- Protocol 4.2 里程计连续有效后发布 `/wheel/odom`；
- Protocol 4.3 继续使用 4.2 里程计，并要求四路真实
  `ULTRASONIC_STATE` 连续健康后建立运动 session；
- Protocol 4.4 使用独立 `Protocol44SessionController` 管理 STOP echo、
  实际零速、BASE/ULTRA 连续健康、boot/session 轮换、硬超时和链路丢失；
  READY 前不缓存 Twist，异常恢复后必须接收新的 Twist；
- Protocol 4.4 提供 `/base/set_parameter`、`/base/get_parameter`、
  `/base/clear_fault` 和 `/base/maintenance_status`，维护准入复用会话状态机；
- 4.1 强制 `ODOM_INVALID=1`，不发布轮式里程计；
- 4.0 保留串口/完整 Protocol 4 行为；
- 4.1/4.2/4.3/4.4 强制 UDP。

Protocol 4.2 默认不发布 TF。正式建图由
`robot_localization` 独占 `odom -> base_footprint`，导航专用静态 TF
提供 `base_footprint -> base_link`。`/wheel/odom` 消息保持
`odom -> base_link`，以匹配当前项目的静态 TF 与 EKF 配置。

## Protocol 4 历史调试菜单

以下编号属于早期 Protocol 4 工具。当前实机通过 `src/washbot_debug_control/scripts/debug-v2` 启动，当前可用功能见该入口的 `list` 输出。旧菜单当时提供以下功能：

- 12：Protocol 4.2 底盘无运动验收；
- 13：底盘 + C1 无运动联合验收；
- 14.1：前置检查通过后的人工建图框架；
- 23：只读里程计标定记录。
- 25：Protocol 4.3 四路超声波无运动验收。
- 26：Protocol 4.3-B受监督固定低速方向停车验收；只有现场用户可输入
  `START/W/S/A/D/Space/Q`，自动测试不得连接真实底盘或代输非零速度。
- 14.4：真实4.3-B经人工审核后，按底盘、C1、EKF、SLAM的顺序启动
  Protocol 4.3安全人工建图；每阶段重新执行零运动栈门控。
- 27：在14.4零速健康时成套保存栅格地图、pose graph、Git SHA、参数哈希
  和原始记录来源；不会自动声明地图质量PASS。
- 28：只有真实闭环地图质量复核PASS后才启动保存地图定位；Nav2保持关闭。

底层 launch 只用于定位问题：

```bash
ros2 launch washbot_base_driver base_driver.launch.py \
  protocol_version:=4.2 transport:=udp publish_tf:=false
```

`verify_mcu_ip` 与 `verify_mcu_port` 分别控制 UDP 来源校验。旧
`verify_udp_peer=true` 兼容为两项同时开启，但已弃用。

Protocol 4.4 使用独立的 `config/base_driver_protocol44.yaml`，显式固定
50 Hz、100 ms `cmd_timeout_ms`、100 ms `valid_ms` 和 `/cmd_vel_final`。
该文件不改变默认 `base_driver.yaml` 的 4.2 回退配置。纯本地零运动 bench
应从上位机源码工作空间启动：

```bash
ros2 launch washbot_bringup washbot_protocol44_bench.launch.py
```

bench 强制使用 `127.0.0.1` UDP 端点，临时把 base 订阅覆盖为
`/protocol44/bench/base_cmd`，不启动任何上游速度 publisher；motion gate
仍以 `output_enabled=false` 发布部署锁状态。不要将 bench 参数改成真实网卡、
`/cmd_vel`、`/cmd_vel_final` 或打开 gate 输出；错误配置会在创建 ROS 节点前拒绝。
该入口只验证上位机图和零输出，不替代步骤 4.1 的真实下位机台架验收。

步骤 4.1 的本地工具入口为 `bash debug.sh 36 local`。它只运行 fake/pcap
确定性自检，生成带内容哈希的 JSON 与 DLT_USER0 pcap，并明确写入
`joint_bench_acceptance=NOT_TESTED`。真实联合台架使用 `36 real` 和
`washbot_protocol44_joint_bench.launch.py`；该入口默认拒绝启动，必须显式确认
真实硬件授权、机械隔离、专用抓包网卡、硬件标识和下位机固件标识。真实 launch
只包含 base driver、`output_enabled=false` 的 motion gate 与只读
`protocol44_bench_recorder`，base 唯一命令入口固定为无人发布的
`/protocol44/joint_bench/base_cmd`。记录完成后必须复制
`docs/protocol44_step41_review_template.json` 人工复核，再由
`protocol44_step41_check` 校验 ROS JSON、pcap、零实际速度和四方签署；工具不会
自动覆盖 `latest` 或把本地 PASS 提升为真实步骤 4.1 PASS。

步骤 4.2 的本地入口为 `bash debug.sh 37 local`。它只比较合成
STOP/QUICK_STOP 曲线、复核动态停车距离公式并运行既有 fake 超声场景；输出明确
写入 `real_hardware=false`、`real_calibration_acceptance=NOT_TESTED` 和
`calibration_parameters=NOT_MEASURED`。模式 37 不提供真实运动入口，也不启动 ROS
或速度 publisher。

真实标定必须在步骤 4.1 真实台架、低速方向和物理急停均 PASS 后，由签署 runbook
分别调用只读 `protocol44_brake_recorder` 和 `protocol44_ultrasonic_recorder`。
记录器只订阅 `/base/state`、`/base/link_state` 和
`/base/ultrasonic_state`，不会创建速度 publisher，也不会根据记录自动判定 PASS。
应复制 `docs/protocol44_step42_review_template.json`，填写干/湿、空/满载、四方向、
STOP/QUICK_STOP 共 32 项制动矩阵，四路盲区以及干燥基准/水雾/泡沫/湿水误差统计，
并绑定每份记录的 SHA-256。四方签署后可用
`bash debug.sh 37 review /absolute/review.json` 只读校验；模板原件保持
`NOT_TESTED`，本地合成数据不能生成产品制动或超声参数。

步骤 4.3 的本地入口为 `bash debug.sh 38 local`，它只运行 fake
维护事务、双区 Flash/CRC/提交标志回退和 `CLEAR_FAULT` 边界自检；
不启动 ROS、不写物理 Flash且不控制电源。真实台架只能通过已审批
runbook 启动 `washbot_protocol44_maintenance_bench.launch.py`，该 launch
固定隔离命令话题、关闭 motion gate 输出，并且只启动不调用服务、
不控制电源的 `protocol44_maintenance_recorder`。记录完成后复制
`docs/protocol44_step43_review_template.json`，绑定完整参数快照、写次数、
wire/Flash/掉电/故障注入证据哈希与四方签署，再使用
`bash debug.sh 38 review /absolute/review.json` 只读复核。模式 38 不提供
`real`/`write`/`power` 自动化入口。

## Protocol 4.4 本地验证

源码工作空间位于 `/home/bot/桌面/protocol4.4`。ROSIDL 在含中文的绝对
构建路径下可能截断路径，因此构建时应复制源码到 ASCII 临时目录，并显式
使用系统 Python 3.10：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-up-to washbot_msgs washbot_base_driver \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
colcon test --packages-select washbot_base_driver
colcon test-result --all --verbose
```

两个脚本均只绑定 localhost 且不发布 Twist：

```bash
./protocol44_step13_loopback.sh /path/to/install
./protocol44_step22_compat_loopback.sh /path/to/install
```

完整阶段依据、参数含义和未验证硬件项见
`docs/protocol_4_1_to_4_2_upgrade.md`。
模式26软件、fake闭环和当前真实链路阻塞见
`docs/protocol43b_status_20260731.md`。

模式14.4需要 `${ROS2_WS}/acceptance/protocol43b_latest.json`。该文件必须
引用模式26只读记录及其SHA-256，并由现场复核人员逐项确认真实前/后/旋转
停车、远离障碍退出、失联、单路故障和不恢复旧命令。模板位于
`docs/protocol43b_acceptance_template.json`；默认 `NOT_TESTED` 模板不能
打开建图入口。
