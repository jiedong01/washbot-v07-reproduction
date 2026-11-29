# 双工位自主作业 / Protocol 6 B 范围交接

交付对象：`sunrise@washbot`，RDK X5 / ARM64 / Ubuntu 22.04 / ROS 2 Humble。
现场源码基线：`9c9c639dc7ecb9dbf30fe705f4f27209384a9b05`，分支
`refactor/debug-control-plane-v2-delivery`。现场未提交的车辆检测包保留，未用远端覆盖实机。

## 操作者入口

```bash
/home/sunrise/ros2_ws/src/washbot_debug_control/scripts/debug-v2
```

原菜单 1～5 顺序保持，增加 **6. 双工位自主作业**，内部 ID `dual_bay`，
`motion_capable: true`。bootstrap 原文件未修改，SHA256：
`2354c7c5581e13d8fd52ca7130de2126cc9235d14363d35b27af56b7918d2bb4`。
仍加载本工作区 `install_v2/local_setup.bash`，不要求第二个总控脚本或另开控制终端。

```bash
entry=/home/sunrise/ros2_ws/src/washbot_debug_control/scripts/debug-v2
"$entry" list
"$entry" plan dual_bay
"$entry" run dual_bay --dry-run
```

`dry-run` 只产生计划，不能作为执行通过证据。真实选择 6 仍保留 START 和急停准入；
目前会在启动真实底盘前显示具体阻断项。模拟授权只对显式 localhost 独立 ROS 域有效。

## 当前实机缺项

- 真实 STM32 未实现/未接入 P6，未修改、未烧录。本轮 HOME 零点必须由 P6 MCU 回显确认。
- LEVEL、DOWN 两档完整 `base_footprint → optical` 外参都未完成现场标定；不能从舵机命令角推导。
- 缺少两档同墙或地面投影的实测对比。解析回放仅验证软件，不表示实测机械到位。
- 现场 Nav2 的 0.4 m 底盘 footprint 明确标为临时值，完整机器人外廓还需核实。
- 只读复查没有发现可用的现场 C1/OAK 输入。实际 MCU 网口地址也必须具备。

这些缺项写入 `config/dual_bay.yaml`，缺少实测数据时不填假值。
`physical_footprint_validation` 应提供 `source` 和以 base_footprint 为参考的完整二维 `polygon`；
包络半径须覆盖该多边形。全局、局部规划采用同一保守圆包络，并保留额外离散化余量。
真实运动验收状态为 **待下位机、标定与现场输入接入**。

## 直接复用的现场接口

| 组件 | 调用入口 | 本次补充 |
|---|---|---|
| 会话、安全、进程所有权 | `SessionRunner.execute`、`Supervisor.start/rollback`、原安全门与锁 | 第六项分发；先确认停车再回收本会话进程 |
| C1/OAK/里程计/RTAB | `rtab.start_inputs`、`rtabmap_mapping.launch.py` | 输入函数可注入已拥有的驱动；不启动第二个 SLAM；按采集时间切档闸门 |
| 场地几何 | `washbot_decision.workbay_geometry.detect_workbay` | 保守入口推断、在线边界更新、两工位和估计六点模板 |
| 覆盖 | 现场旧 planner 只对已知车辆多边形绕行 | 同一 mapping 包内新增 `CoverageService`，保留已观测/已访问进度 |
| 轮位 | `washbot_sight.geometry.wheel_stop_localizer.localize_wheel_stops` | 有合格实测轮点时可用；历史累计云不能假冒当前车辆新观测 |
| Nav2/BT | `Nav2GoalClient`、`ComputePathToPose`、`NavigateToPose`、已安装 RPP 控制插件、Navfn 与现有 BT | 全路径保守检查、有限重规划、独立实测航向校正和停稳计时 |
| 运动链 | task/nav → arbiter → smoother → collision monitor → motion gate | 唯一 `/cmd_vel_dual_final` 出口；P6 最终转换在原 C++ 驱动内 |
| 检测模型 | `VehicleDetector.detect(BGR)`、`hobot_dnn.pyeasy_dnn` X5 BPU | 绑定原图采集时间、深度几何和工位/同车关联；不训练、不复制模型 |

部署清单 `deployment_manifest.json` 逐文件记录旧、新 SHA256。每次改动先校验现场哈希，
备份到 `/home/sunrise/ros2_ws/dual_bay_backups/`；初始完整备份
`/tmp/dual_bay_prechange_src_20261103.tgz` 的 SHA256 为
`0e281151c6e6f2eae8e614d006d16149a68f814643a272d1cb16ec5dd8455c80`。

## 主要文件

- `washbot_debug_control/config/registry.yaml`、`profiles/loader.py`、`ui.py`、`cli.py`、`workflows.py`：六项注册、校验、菜单和同会话分发。
- `washbot_debug_control/dual_bay.py`：组合现有启动函数，整轮阶段、六点、回 HOME 和去重。
- `dual_bay_ros.py`：真实 ROS/TF/时间戳/检测/导航适配；`dual_bay_core.py`：确认、停留、双工位与几何判定。
- `dual_bay_observations.py`：真实 RGB-D 地面标线及轮位输入适配；`dual_bay_scene.py`：明确标注的隔离传感器/车辆测试夹具。
- `dual_bay_feedback.py`：会话所有的专用只读 ROS 接收进程，原始 CDR 与真实接收时间通过私有 RAM 快照交付；不发布运动。
- `washbot_mapping/online_coverage.py`：动态边界、保守可达观测前沿、进度与盲区输出。
- `washbot_base_driver/src/base_driver_node.cpp`、`include/washbot_base_driver/protocol6.hpp`：原驱动中的 P6 身份、零点、状态和最终发送转换。
- `washbot_msgs/msg/HeadingState.msg`：采集时间明确的航向反馈；JSON 诊断不用于停稳证明。
- `washbot_bringup`：原运动门 P6 准入、Nav2 配置文件注入；其余模式默认参数保持。

全程仅调用运动、相机档位和必要模式服务，无开水、泡沫或实际冲洗命令。
六处全部为位姿及航向到位、实际反馈停稳后连续 10 秒。

## 构建与复测

RDK 可用内存约 3 GiB，无 swap。不要直接对整工作区执行默认并行构建。
实际受影响包为 `washbot_msgs`、`washbot_base_driver`、`washbot_mapping`、
`washbot_bringup`、`washbot_debug_control`。

```bash
bash /home/sunrise/ros2_ws/dual_bay_delivery_20261103/resource_limited_build.sh
```

脚本使用 user systemd scope：MemoryMax/High=1400 MiB、TasksMax=64，并用 taskset 固定单核，
`--executor sequential`、MAKEFLAGS=-j1、CMAKE_BUILD_PARALLEL_LEVEL=1，
GCC `-O0 -g0 --param=ggc-min-expand=5 --param=ggc-min-heapsize=16384`。
先生成消息，再构建驱动和三个 Python 包，最后构建/执行 `test_protocol6` 和 `test_protocol5_mode_state`。

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install_v2/local_setup.bash
python3 -m pytest -q \
  src/washbot_debug_control/test/test_registry.py \
  src/washbot_debug_control/test/test_profile_loader.py \
  src/washbot_debug_control/test/test_minimal_workflows.py \
  src/washbot_debug_control/test/test_no_legacy_shell.py \
  src/washbot_debug_control/test/test_dual_bay*.py \
  src/washbot_base_driver/test/test_protocol6_vectors.py \
  src/washbot_bringup/test/test_motion_gate.py
ctest --test-dir build_v2/washbot_base_driver -R '^(test_protocol6|test_protocol5_mode_state)$' --output-on-failure
```

完整模拟仍使用同一个工作流和实际入口，运行限额为内存 1400 MiB、八核中的六核。
板端模拟在六核预算内将建图/导航限制在0～4核，MCU模拟器、原驱动和只读反馈接收器固定在5核；6～7核留给系统。
当前用户 scope 没有 cpu.max，CPU 限制由 taskset 实际落实；线程上限 384。

```bash
systemd-run --user --scope --unit=washbot-dual-acceptance \
  -p MemoryMax=1400M -p MemoryHigh=1400M -p TasksMax=384 /usr/bin/taskset -c 0-5 \
  env ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 \
  /home/sunrise/ros2_ws/src/washbot_debug_control/scripts/debug-v2 \
  --session-dir /home/sunrise/ros2_ws/dual_bay_delivery_20261103/arm-sessions \
  run dual_bay --action simulate
```

模拟 MCU 硬绑定 127.0.0.1:36501/36502，拒绝真实 20001 端口及串口选项。
DDS 直接复用交付 V2 的 `isolated_udp.xml`，限定 loopback UDP。
工程复测采用域86，以避开 Linux 默认临时端口范围；早期域188的原始记录保留。
范围依据 [ROS 2 Humble 域号文档](https://github.com/ros2/ros2_documentation/blob/humble/source/Concepts/Intermediate/About-Domain-ID.rst)，
不将改域本身当作故障根因证明。场景里程计用深度1 BestEffort 接收最新实测样本；
关键 BaseState/HeadingState/Odom 由独立接收进程读取，避免建图 Python GIL 延迟。
RAM 快照校验 generation、长度与 SHA256，保留原始 ROS CDR、Header 和真实接收单调时间；
重读/定时发布快照不会刷新接收年龄，接收进程异常或过期仍停机。
扫描、RGB-D 仍拒绝超过150ms的采集时间，不用当前时间覆盖过期反馈。
Nav2 关闭本模式 autostart，原生命周期管理器先建立连接，经两轮 GetState 查询后
调用一次 `manage_nodes/STARTUP`，再核实五节点 ACTIVE 和 action 可用。
运动链的原生命周期管理器采用同样过程，核实两个节点 ACTIVE。
冷启动服务发现等待15秒，运行中反馈新鲜度阈值仍为200ms。
会话内复用服务客户端，只读 GetState 超时至多重试三次；STARTUP、运动授权不自动重试。
姿态从实际收到并接受的 P6 帧积分产生，C1/RGB-D 由该反馈位姿生成；RTAB、Nav2、
仲裁、安全门和 C++ 驱动实际运行。正常成功场景从零位姿开始，不传送目标或跳跃到点。
检测输出夹具独立按4Hz定时发布，时间戳取自测得的底盘反馈；它不经过图像推理。
解析 RGB-D 渲染、C1、里程计和 RTAB 仍实际运行，真实模式调用交付检测器的路径不使用此夹具。
`tools/replay_dual_bay_turn.py` 的非零初始位姿只是局部组件排障夹具，不能算整轮验收。

对已结束会话独立复核，并生成俯视 PNG/SVG：

```bash
python3 src/washbot_debug_control/tools/verify_dual_bay_session.py \
  /home/sunrise/ros2_ws/dual_bay_delivery_20261103/arm-sessions/实际会话目录
```

工程故障复测沿用同一个 `run dual_bay --action simulate` 工作流。bootstrap 原有环境白名单不透传故障注入变量，因此工程人员在加载同一个 V2 overlay 后直接调用同一个 CLI；操作者菜单不增加测试脚本。

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install_v2/local_setup.bash
# 一次只跑一个场景；替换为 detector_gap 或 p5 可复测另外两项。
systemd-run --user --scope --unit=washbot-dual-fault \
  -p MemoryMax=1400M -p MemoryHigh=1400M -p TasksMax=384 /usr/bin/taskset -c 0-5 \
  env ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 DUAL_BAY_SIM_SCENARIO=blocked_point \
  /usr/bin/python3 -m washbot_debug_control.cli --workspace /home/sunrise/ros2_ws \
  --session-dir /home/sunrise/ros2_ws/dual_bay_delivery_20261103/fault-retests \
  run dual_bay --action simulate
```

## 数据性质与验收证据

完整成功会话、六处独立计时、故障场景和俯视图以交付目录内的最终验收报告为准。
失败排障会话原样保留；不把已有四点通过或 dry-run 记为六点成功。
审核器独立读原始 MCU 字节和反馈单调时钟，核对无 0x01、无喷头 0x15、六个不同目标、
每处连续停稳至少 10 秒、30 秒新鲜同车观测、返回 HOME、去重、RTAB 数据库及正常关闭。

检测 API 另在 X5 BPU 上对已归档图片真实推理：`vehicle_oak.png` 得分约 **0.603608**，
低于 0.90，不用于冒充 30 秒通过。模型 SHA256：
`ad0d72dccc5bea80611afc4aa727f1767c4ba0b5f20a1ac47cdf820c136d1a55`。
完整模拟中的 0.98 是显式几何/检测测试输入，不是模型实推；轮位缺少当前观测时标为估算。
相机同平面回放使用解析外参及带噪声投影，误差只验证软件，LEVEL/DOWN 实机标定仍都缺失。
解析回放 LEVEL RMSE=6.250mm、DOWN RMSE=5.616mm；误用 LEVEL TF 投影 DOWN 地面时明显超限。
模拟 FOV 若不能完整观察工位，不能据此证明离开并解锁；短暂遮挡保持服务锁。

最终受影响 Python 测试为133项；P6 C++目标含7个 P6 gtest，另复测18项原模式状态测试。此数字不代表整个历史工作区全部测试通过。
扩展运行旧底盘包全量 CTest 时，P4.2/P4.4 的三个旧目标失败另存记录；本轮未改旧入口以迁就旧测试。
首条完整成功记录为 `20261103T151740_modedual_bay_06f228cc818f`，
第二条为 `20261103T162207_modedual_bay_cbd240e9c829`；均由独立审核器16项检查通过。
检测中断用例证明重新累计30秒，但其后第六点因路径不安全暂停、仅完成五点，
这条故障记录不计完整成功。停留中途移动用例是记录反馈中显式注入一帧0.04m/s的策略回放，
并非再次真实移动或对原记录的修改。完整闭环、板端补测与每项具体范围见交付报告。

## 协议与参考

- 正式规范：[protocol6.md](protocol6.md)。P5 本地原文保留在 `docs/protocol5.md`。
- 固件向量：`src/washbot_base_driver/test/data/protocol6_vectors.json`。
- 独立 MCU：`src/washbot_base_driver/tools/protocol6_sim.py`。
- 实际驱动 P5 拒配及运动原语：`tools/protocol6_host_check.py`，仅独立域和 loopback。
- 三层地图组织参照 [HSGM 论文](https://arxiv.org/html/2606.00095v1) 的几何、语义、决策层，未复制 VLM 系统。

USB 救援与资源限制记录保留在 evidence。曾发生板端失联，用户重上电后串口显示正常启动，
ext4 错误计数为 0；缺少当时直接 OOM 证据，不能断言失联原因。后续全部构建受 cgroup 限制。
救援未操作 STM32 或运动电源，主机 brltty 仅在本次运行停止，未更改其开机配置。

P6长会话准入补充：`protocol5_mode_state.{hpp,cpp}` 新增仅由P6启用的有效确认序号基准推进，
解决初始固定基准跨16位半区间后错误禁行；ACK、RUNNING、身份、代次和逐帧新序号校验保留，P5默认不启用。
新P6测试跨70000帧，同时拒绝重复/旧帧和错会话，并测试P5默认行为保持。

到位核对直接查询与Nav2相同的 `map→base_footprint` 最新共同TF时刻，避免新里程计与新地图修正跨优化时刻混用；
停车后允许最多1秒等待姿态更新，位姿/航向容差和连续10秒要求不变。
理想模拟夹具不注入编码器噪声、仅有毫米/毫弧度量化，故里程计协方差显式用1e-4（标准差1cm/0.01rad）；
真实驱动协方差配置不随之修改，不将理想里程计误差报告为实机误差。

板端BT RPC适配：本模式派生配置将 `bt_loop_duration` 设为50ms、`default_server_timeout` 设为1000ms，
复用原BT和恢复节点，给规划/清图/action服务确认留出板端调度时间。此参数是ROS服务确认等待，
不是运动有效期；MCU命令100ms、实际反馈200ms以及六点连续10秒不变。
参数类型依据 [Nav2 Humble BtActionNode](https://github.com/ros-navigation/navigation2/blob/humble/nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp)。

HOME回环锚点直接订阅RTAB原生`MapGraph`的优化位姿，深度1，不需要`MapData`的传感器/特征载荷。完整数据库仍由RTAB保存；锚点固定ID随优化结果移动、相对工位/目标同步修正有单独回归测试。私有快照仍按原SHA256校验，读取端采用1024字节分块更新，避免hashlib大块更新释放GIL；不更改采集/接收时间和200ms限制。
