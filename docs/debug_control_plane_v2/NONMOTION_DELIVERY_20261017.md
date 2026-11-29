# Washbot V2 Native Non-motion Delivery — 2026-10-17

本轮交付为 **V2_RUNTIME_PARTIAL**。新增的是可执行的非运动分支；未达到生产入口替换门槛。

REMOTE_HOST: sunrise@10.10.32.38 (hostname washbot)
SOURCE_WORKSPACE: /home/sunrise/ros2_ws
SOURCE_REALPATH: /home/sunrise/ros2_ws
BRANCH: refactor/debug-control-plane-v2-delivery
START_HEAD: 03525797576be397787f8c85027b452d8bf3058c
IMPLEMENTATION_SHA: 0399e2b5048ca86ab8c7f01e877b74adab59e13c
FILESYSTEM_WRITABLE: YES
CURRENT_FILESYSTEM_BLOCKER: NONE_OBSERVED

正式工作区已包含上轮导入的 V2，本轮没有重新复制参考工作区。
SSH 恢复后确认本地/远端分支均在 START_HEAD；读取 AGENTS.md，备份后才修改。
根目录和 V2 父目录均通过创建、写入、fsync、回读、重命名、删除探针。
挂载为 rw；空间约 4.9 GiB；未发现工作期间新增 EROFS/EIO 或 ext4 I/O 错误。
启动时 FAT 未正常卸载警告保留为历史风险，本轮没有修盘、重挂载、重启。

## 覆盖率及统计口径

| 指标 | BEFORE | AFTER |
|---|---:|---:|
| NATIVE（有真实 Native 执行分支的入口） | 14 | 22 |
| STATIC_ONLY | 73 | 65 |
| LEGACY_ONLY（无 Native runner） | 8 | 8 |
| LOCKED | 3 | 3 |
| 总入口 | 98 | 98 |
| LEGACY_BASH_DEPENDENCIES | 98 | 82 |
| 实际 Legacy Bash 执行回退 | 0 | 0 |
| 完全没有 Native 分支的非锁定入口 | 81 | 73 |

Native 分支覆盖率 14/98 → 22/98（22.45%），**不等于完整行为等价率**。
36/39/44/51 仍有明确阻断分支；不把整个入口的所有行为算作已交付。
Bash dependency 的可复核口径是：逐入口调用 configuration view，实际读取 debug.sh 的入口数。
这是源码读取依赖；不是已启用的 Shell 执行回退，也不是函数引用数量。
本轮让 16 个共享 Native adapter 入口的配置查询直接使用审查关系，
因此该项减少 16；其中新增 Native 执行入口为 8，原有 Native 入口为 8。
完整 98 行状态、原/现分类、剩余 runner 缺口和逐入口读取记录见
[nonmotion_coverage_20261017.json](nonmotion_coverage_20261017.json)。

## 实际新增执行入口

| 入口 | 替代原 Bash 职责 | 原生执行 / 测试证据 | 剩余边界 |
|---|---|---|---|
| 20 | 验证运行目录、显示 mode/last_mode、PID 文件、主日志尾20行和最近20份 ROS 日志尾10行 | 有限只读文件操作；拒绝链接/非正规文件；单文件读取上限64KiB、总记录上限200；安装态 NO_RECORDS 正常返回 | PID 文件不授予停止权；不导入 Legacy 所有权 |
| 90 | 显示历史配置命令及环境覆盖值 | 字符串显示，无 eval/子进程；带 shell 文本的覆盖值也不会执行 | 只是原本的只读命令说明，不是旧任务实现 |
| 31.3 | 原 mapping graph checker 的输入、节点重复、类型/发布者、禁止速度源、可选 TF direct owner、等待 topic | Typed arguments → reviewed relation → RosAdapter → structured result → cleanup；与原 inspect_graph 的行为对照；真实 Humble 类型正反向测试 | 图检查不证明数据新鲜度；无法获取 GID 时明确失败，不合成唯一来源 |
| 32.6 | 视觉几何只读 topic/endpoint 诊断、禁止速度发布者 | RosAdapter 订阅图查询；安装态、隔离冲突测试；缺失传感器显示 NOT_OBSERVED | PASS_NO_MOTION_PUBLISHERS 不代表 SENSOR_DATA_READY |
| 33.6 | 感知 topic 诊断、TF 查询、polygon_tf_node/use_sim_time 查询 | 仅允许该 GetParameters 查询；原3秒 TF 窗口；隔离成功/拒绝测试 | TF/参数未观察到分别报告，不伪造数据 |
| 36 local | Protocol4.4 step4.1 本地验收工具、pcap/结构化报告保存 | 运行冻结的原 Python checker，由现有 Supervisor 持有进程；schema/result 校验及 ArtifactManager 登记 | local 是软件协议自检，实机联合台架分支 NOT_IMPLEMENTED |
| 42.4 | follow 启动说明、检查记录身份、无自动 START | PID/birth/PGID/SID/uid 只读核对；真实测试外部进程存活；安装态无记录时说明缺项 | 不请求任务、不采用外部进程、不把 PID 文件变成授权 |
| 44 merge | 读取两份标定 JSON、运行原合并数学、保存结果/SHA256 | 原输入校验 → 字节快照 → 原 checker 实际 argv → schema/result/applied_yaml=false → 原子会话结果 | static/slow 采样、任意 checker、latest 猜测、YAML apply 均未实现并拒绝 |

44 的安装态测试使用明确标记的离线 fixture；不能作为真实 IMU 标定或精度验收。
合并结果记录输入路径、快照、内容哈希；原输入与算法未修改，采集身份仍 EXTERNAL_UNVERIFIED。
所有新增运行均复用现有 SessionRunner、Supervisor、RosAdapter 和 ArtifactManager。
新输入没有进入 RuntimeProgram 兼容视图；源 hash、profile hash 和重编译比较阻止计划被篡改。

## 远端实际修改

全部相对以下唯一根目录：/home/sunrise/ros2_ws。

- src/washbot_debug_control/washbot_debug_control/native.py：
  接通8入口、结构化诊断、标定输入快照、报告/产物保存。
- 同目录 native_diagnostics.py：
  本轮有限只读操作与已审查合同转换；没有另建 Supervisor/Runner/Registry。
- 同目录 planner.py：
  共享 Native 配置视图不再读取 debug.sh。
- 同目录 cli.py：
  直接显示 native-result 及路径；36/39/44 明确显示分支限制。
- 同目录 profiles/schema.py：
  补齐已有 ArtifactResolver 所用 calibration 类型，保留原类型及检查。
- src/washbot_debug_control/config/native_relations.json：
  新入口原静态合同及相关原脚本/算法文件 hash；冻结清单未改。
- src/washbot_debug_control/test/test_native_nonmotion.py、test_native_ros_isolated.py：
  执行、失败、源身份、不可变输入、原算法结果、外部进程和 ROS 接口回归。
- test/test_phase25_profiles.py：
  保留无 ensure_base/无 apply-yaml 断言，改为同时验证原输入 → 快照 → 实际 argv；
  不再假设程序直接读可能变化的外部输入。没有删断言或放宽冻结检查。
- 本报告及98入口覆盖记录。

## 构建、安装与测试来源

候选目录：
/home/sunrise/ros2_ws/build_v2
/home/sunrise/ros2_ws/install_v2
/home/sunrise/ros2_ws/log_v2

ARM64 / Ubuntu22.04 / ROS Humble / Python3.10。
仅构建 washbot_debug_control，executor sequential、MAKEFLAGS=-j1。
未覆盖 build/install/log，未 source 旧验证工作区，也未修改 .bashrc。
58个已安装 Python/config 文件逐字节匹配 IMPLEMENTATION_SHA。
实际加载模块：
/home/sunrise/ros2_ws/install_v2/washbot_debug_control/lib/python3.10/site-packages/washbot_debug_control

复现构建（在受控 shell 先 source /opt/ros/humble/setup.bash 和 install_v2/local_setup.bash）：

```bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base log_v2 build \
  --base-paths src --build-base build_v2 --install-base install_v2 \
  --packages-select washbot_debug_control --executor sequential
```

测试证据均在：
/home/sunrise/washbot_audit/20261017T154420_native_delivery/

- IMPLEMENTATION_SHA 全量源码离线：376 passed、70 skipped、2 failed，offline-0399e2b.log。
  一项为两份既存相机现场文件与云端冻结不一致；另一项为上述旧 merge 路径断言。
  merge 合同测试已增强并定向回归22 passed，merge-contract-followup.log。
  **不把该次全量现场测试写为 PASS。**
- 597 文件严格云端基线保持原样；field-delta-0399e2b.json：
  NO_UNAUTHORIZED_CHANGE，精确解释两个相机文件，新增未授权差异0。
  11个受保护现场文件与备份哈希完全一致。
- 新 Native 定向执行48 passed；后续 CLI 输出和外部进程测试2 passed。
- 新 ROS 诊断6 passed；集成旧 ROS 的首次组合16 passed、1 failed：
  map_saver exited1。没有放宽原时限/断言。
  使用已存在 isolated_udp.xml 后两个导出分支复测通过；
  默认传输下首次失败的精确原因仍未确认，不能将该次运行改标PASS。
- 三个 workbay profile 的真实 V2→隔离ROS→完成/cleanup 回归3 passed：
  workbay-complete-0399e2b.log。其余故障场景本轮未重复全跑；旧测试保留。
- 安装态 identity/validate/config/menu、20/90/36/32.6/33.6/42.4 成功。
  31.3 要求 /scan 时按真实观察拒绝，并 CLEANED；不是生产雷达缺失结论。
- 安装态44 merge成功：20261017T075738_mode44_50b0f4c0e848。
- 安装态用户取消：20261017T075648_mode31_3_50a539468ead，
  USER_ABORT → CLEANED；stop 返回 CLEANUP_CONFIRMED；不是物理停止证明。
- 51重新完成真实照片采集，见下节。
- 最终提交的 Actions head_sha、完整步骤结果和后续传输回归单独保存于本轮证据目录；
  初始0399e2b的CI为失败（旧 merge 路径断言），不能作为绿色CI。
  后续提交仅修正测试/报告，运行实现保持 IMPLEMENTATION_SHA。

## 一条真实设备执行证据

会话：20261017T075704_mode51_c60a2db82fb7。
链路：V2 typed photo inputs → 来源 hash / USB 占用核验 → 现有前台照片组件 →
真实 OAK ROS RGB/Depth → 原现场存储实现 → Supervisor 清理 → photo-result.json/哈希。

- 实际 USB /dev/bus/usb/001/003；打开前 owners=[]、errors=[]。
- DepthAI 2.32.0.0；640×400 RGB，相机字段取自实际设备/驱动。
- /washbot/camera/color/image_raw；
  /washbot/camera/aligned_depth_to_color/image_raw；
  frame oak_rgb_camera_optical_frame。
- 观察/采集：2026-10-17 07:57:10–07:57:27 UTC；
  两次采集时驱动分别报告10/15组 RGB+Depth，paired_count10/15，
  publish_failures0；设备配对时间差0.149/0.196ms。
- 保存 RGB1、Depth1、PointCloud0；两份 PNG 内容 SHA256 已保存。
- photo 子进程 PID13504、PGID13504、birth188467，退出0；会话 CLEANED。
  最终未残留 photo/oak/诊断子进程。
- 外部生产 PID1278（product launch）、1524（task_manager）、1526（aggregator）仍在，
  未向其发信号，未接管其生命周期。
- 结果是采集/存储路径验证；不是标定、点云精度、运动或整机验收。
  本轮没有重新验收真实 Protocol5/rearm/物理停止。

## 剩余具体代码缺口

CODE_NOT_IMPLEMENTED：

- 7完整健康入口的模式相关频率/TF所有者/lifecycle合同、8旧进程清理/交接。
- 19导航配置静态校验的实际 launch/xacro/可执行程序适配。
- 31/32/33父分发中剩余 synthetic、RViz、replay、cleanup；
  32.5 benchmark、32.7相机preflight兼容、32.8挂载标定入口。
- 23轮速验收、40真实IMU静态验收的安全底盘复用/采样合同。
- 36真实联合台架；39review证据晋升；43轴向标定；
  44 static/slow采集及独立 YAML 写回合同。
- 27签署地图/posegraph成套保存；41.5云导出服务/回退的原生接线；
  其余完整清单逐入口见 JSON。
- 8个历史终端入口2/3/4/5/6/9/10/11仍无Native runner，
  没有擅自废弃或用不等价模式替换。
- mapping47、navigation49、manual46/46.1及其相关入口的真实完整编排。
- workbay48.1/legacy/48.2真实执行器启动/复用、授权接口接线、受监督任务、
  取消确认/停止证据、进程长期保留/交接；隔离共享链不代替这些实现。
- 51运动分支；所有未实现 operation 仍拒绝，没有 Bash执行回退。

RUNTIME_NOT_VERIFIED：
真实运行中尚未验证的分支、默认DDS传输下map_saver首轮失败原因、
51点云采集本轮未测。既有真实准备适配结果不升级为当前设备全部READY。

HARDWARE_NOT_READY：
本轮没有重新审计底盘/雷达状态；不得据隔离域缺 /scan 推断实机掉线。
相机采集实际成功，其余硬件状态不能由本轮结果代替。

SAFETY_ACCEPTANCE_PENDING：
真实 rearm、授权丢失、急停/物理停止、受监督运动、导航精度与标定验收。
本轮未执行任何真实速度、START、rearm、运动 action 或 MCU持久化写入。

## 入口与回退

DEBUG_SH_BEFORE_LINES: 11865
DEBUG_SH_AFTER_LINES: 11865
LEGACY_EXECUTION_FALLBACKS: 0
NATIVE_V2_MODES: 22 (bounded branches)
STATIC_ONLY_MODES: 65
LOCKED_MODES: 3
ALGORITHM_BEHAVIOR_CHANGED: NO
SAFETY_POLICY_RELAXED: NO
PRODUCTION_ENTRY_SWITCHED: NO
REAL_MOTION_TESTED: NO
HARDWARE_ACCEPTANCE_PENDING: YES

本轮未删除原 Bash 函数。生产 debug.sh、相机修复、算法和配置保持原字节；
候选薄入口23行。尚未达到全部旧入口职责闭环，不能切换生产入口。
没有新增 debug_legacy.sh/debug_old.sh 或隐式回退。

可用候选命令（在正式工作区）：

```bash
./src/washbot_debug_control/scripts/debug-v2
./src/washbot_debug_control/scripts/debug-v2 list
./src/washbot_debug_control/scripts/debug-v2 config 31.3
./src/washbot_debug_control/scripts/debug-v2 run 31.3 --input 'arguments=["--expect-scan"]'
./src/washbot_debug_control/scripts/debug-v2 run 36 --input scope=local
./src/washbot_debug_control/scripts/debug-v2 run 44 --input phase=merge \
  --input static_json=/absolute/static.json --input slow_json=/absolute/slow.json
```

开发分支正常提交/push；未强推、合并、部署或修改 washbot.service。
回退保留 START_HEAD 和外部备份，不在脏现场执行 reset/覆盖。
待后续受监督授权、所有必要原入口实现和入口切换回归完成，再评估薄入口正式替换。
