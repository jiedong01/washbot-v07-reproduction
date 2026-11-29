# Washbot V2 Non-motion Delivery — 2026-10-20

状态：**V2_RUNTIME_PARTIAL / HARDWARE_ACCEPTANCE_PENDING**。

REMOTE_HOST: sunrise@10.10.32.38 (washbot)
SOURCE_WORKSPACE: /home/sunrise/ros2_ws
SOURCE_REALPATH: /home/sunrise/ros2_ws
BRANCH: refactor/debug-control-plane-v2-delivery
START_HEAD: 7b1b85dcf9dba5f68cfab78feeaff3a0addfadd0
IMPLEMENTATION_SHA: 2c6e86610f9c70a862d9d448e2fa7130c0a5125e
FILESYSTEM_WRITABLE: YES

所有源码、构建、测试与 Git 写操作均在上述远端工作区完成。
参考工作区 ros2_ws_debug_v2 未修改；未复制整仓。
入口替换门槛仍未满足，生产入口和服务未切换。

## 实际覆盖变化

| 指标 | BEFORE | AFTER |
|---|---:|---:|
| NATIVE（至少一个可执行原生分支） | 22 | 25 |
| STATIC_ONLY | 65 | 62 |
| LEGACY_ONLY（仍待迁移） | 8 | 8 |
| LOCKED | 3 | 3 |
| 总入口 | 98 | 98 |
| LEGACY_BASH_DEPENDENCIES | 82 | 79 |
| Legacy Bash 执行回退 | 0 | 0 |

完整 98 项清单与逐入口读取审计见 nonmotion_coverage_20261020.json。
Native 分支覆盖率为 25/98（25.51%），不是完整语义等价率。
Bash dependencies 沿用上轮口径：实际调用 configuration view 时读取 debug.sh 的入口数；
不是 Shell 调用次数。仍有 70 个非锁定入口没有 Native 分支。
32.8、36、39、44、51 存在明确限制分支，不计为全功能完成。

## 本轮新增可执行入口

| 入口 | 原 Bash 职责及 V2 替代 | 验证范围 |
|---|---|---|
| 32.5 | debug_vision_geometry_run benchmark：调用原性能算法，默认 60 帧；固定源码/模块身份、受管前台进程、结构化报告、失败传播 | ARM 安装态完成；合成输入是原 benchmark 的定义，不是传感器数据 |
| 32.8 | ground-mount：只读获取 RGB/Depth/CameraInfo，调用原 process_frame，保存全部 8 个产物及哈希，结束清理 | 隔离真实 ROS 类型测试；真实 OAK 输入成功；取消和重复 stop |
| 41.2 | check_semantic_wheel_stops.sh：原服务类型、topic、节点告警、隔离域速度发布者检查迁到 RosAdapter | 12 个条件组合与原只读脚本对照；隔离 ROS 正反向；真实 Domain 0 明确拒绝缺依赖 |

32.8 只支持现有话题及有限 capture timeout 输入。--launch-camera、
--camera-cmd、外部 --output-dir 和自定义算法参数均明确拒绝，尚未迁移。
默认算法参数保持 distance_threshold=0.02、iterations=500、sample_step=2。
未改 washbot_sight 算法或现场相机文件，也没有借旧 debug.sh 执行。

## 实际发现并修复的问题

修改均在 src/washbot_debug_control/ 下：

- native.py：把三项操作接入已有 SessionRunner/Supervisor；编译后的 typed contract、
  argv 与执行边界再次一致性校验；结构化失败及产物完整性验证。
- native_diagnostics.py：41.2 的纯图判定与只读观察；服务 allowlist 为空，
  capture/reset/localize_wheels 从未调用。几何工具的执行关系绑定。
- native_geometry.py：有限前台 worker，固定原算法源码、核对实际 import 路径/哈希，
  会话内输出；明确区分 benchmark、estimate 与硬件验收。
- config/native_relations.json：新增三项已审查执行关系及原源码哈希。
  原 597 文件冻结清单、Registry/static profiles 未修改。
- cli.py：显示 32.8 的分支限制。
- test_native_geometry.py / test_native_geometry_ros.py：输入拒绝、关系篡改、
  原脚本行为对照、真实 ROS 消息接口、缺数据、无效深度与清理。

首次真实 32.8 抓到启动帧，原算法以“有效采样点 19，少于原要求”拒绝。
同一轮 51 稍后的照片已有 35,680 个有效采样点，证实存在启动瞬态。
修复只对原算法的准确“有效点不足”错误在同一个 capture deadline 内等待下一帧；
逐帧保存拒绝原因，不修改最低点数、不延长总期限、不忽略其他异常。
增加连续无效帧直到期限结束的负向验证。
修复提交：2c6e86610f9c70a862d9d448e2fa7130c0a5125e。

## 真实执行证据

证据根目录：
/home/sunrise/washbot_audit/20261020T150413_native_delivery

最终实际链：
安装态 V2 输入/配置
→ 51 检查 USB 无外部所有者后启动既有、已审查的相机组件
→ 32.8 只读订阅真实 RGB/Depth/CameraInfo
→ 拒绝启动无效深度帧
→ 原算法估算、保存产物
→ 两个会话 CLEANED。

- 相机会话：20261020T071705_mode51_c67be701527b。
  USB /dev/bus/usb/001/006，现场配置 oak_usb2_rgbd.yaml，DepthAI 2.32.0.0。
  数据窗口 UTC 2026-10-20 07:17:09.373704 至 07:17:25.126262。
  RGB 1 张、Depth 1 张；fake_data_used=false；无运动授权。
  受管 photo PID/PGID 12419，出生身份 141697，exit 0。
- 估算会话：20261020T071704_mode32_8_2c9b0c681c4e。
  受管 worker PID/PGID 12406，出生身份 141609，exit 0。
  capture 单调窗口 1418.736977327 至 1430.428137956；
  三个拒绝帧有效点 0、2、10；随后接受一组三种真实消息。
  原算法采样 31,590 点，图像 640x400，frame oak_rgb_camera_optical_frame。
- topic：
  /washbot/camera/color/image_raw、
  /washbot/camera/aligned_depth_to_color/image_raw、
  /washbot/camera/color/camera_info。
  发布节点 /oak_usb2_rgbd，类型 Image/Image/CameraInfo；
  endpoint GID/QoS、原源码哈希、实际导入路径记录于报告。
- geometry-result.json、native-result.json、artifacts.json、
  mount/summary.json、mount/mount_estimate.json 及 6 个图像/点云文件均在估算会话内；
  photo-result.json 与照片/相机诊断在相机会话内。
- 本次拟合平面角度为约 90°；最大平面尚未确认是地面。
  结果为 ESTIMATE_ONLY，不能作为安装标定验收。未写 URDF/TF/YAML。
- endpoint 图不等同于单条消息来源证明：
  message_publisher_gid=NOT_OBSERVED，header clock UNKNOWN，
  freshness=NOT_VERIFIED；未把这些缺口伪装成传感器 readiness。
  photo 子驱动的独立 PID 未持久化，保留该证据限制；其受管前台父进程身份已记录。
- 没有执行本轮真实 Protocol5/rearm/物理停止验收。

真实 41.2：real-semantic.json 中 READINESS_FAILED → CLEANED。
缺 /washbot/semantic/capture、/washbot/semantic/reset、
/washbot/map/vehicle_parts_cloud；未调用任何服务或用 fake 补齐。

取消会话 20261020T071729_mode32_8_49140d1308b9：
USER_ABORT → CLEANED，受管 worker 12761 已停止。
cancel-stop.json / repeat-stop.json 均为 CLEANUP_CONFIRMED；
重复 stop 标明 already_finished=true。

## 构建、回归与 SHA

候选 build_v2/install_v2/log_v2，只构建 washbot_debug_control，sequential、MAKEFLAGS=-j1。
没有覆盖生产 build/install/log。
安装模块路径：
/home/sunrise/ros2_ws/install_v2/washbot_debug_control/lib/python3.10/site-packages/washbot_debug_control

59 个 Python/配置文件与正式源码逐一匹配：
installed-2c6e866.json。候选 marker 指向 IMPLEMENTATION_SHA。
原算法由该工作区 src/washbot_sight 中的固定源码导入，实际路径另存，
不是从旧验证工作区加载。

- 早期定向源码回归：87 passed（b01636e 实现内容）。
- 最终完整源码回归 @2c6e866：414 passed、74 skipped、1 failed。
  唯一失败是云端冻结断言发现两项此前已记录的现场相机差异。
  **不报告现场全套 PASS**；没有还原相机文件或删减断言。
- verify_field_delta：597 文件云端基线保留，NO_UNAUTHORIZED_CHANGE；
  两项现场差异精确匹配原哈希，未发现本轮未授权算法变化。
- 最终隔离 ROS @2c6e866：21 passed（新工具、既有 Native 诊断、旧 ROS 适配/导出回归）。
  域 187、本机 UDP、真实 ROS 消息类型；不等于硬件验收。
- workbay @2c6e866：5 passed（三个 profile 完成链及两项外部进程保护），48 deselected；
  见 workbay-2c6e866.log。完整故障矩阵未在本轮重复，
  现有测试保留，未放宽期限和断言。
- ARM 安装态 CLI：32.5、真实 32.8、51、41.2 的真实缺依赖拒绝；
  validate=PASS/98 入口；候选菜单可进入、退出。
- Bash 语法及本轮提交差异检查通过；生产 debug.sh 未改变。
- b01636e 的 Actions 已核对成功，head_sha 一致。
  编写此报告时后续 CI 查询接口超时；不得用 b01636e 的结果冒充最终提交结果。
  最终 CI 查询证据应保存在证据目录，交付答复另报准确状态。

## 现场保护与文件系统

根目录及 V2 目录均通过创建/写入/fsync/回读/改名/删除验证。
当前仍 rw；约 4.6 GiB 可用；本轮没有 EROFS/EIO/回读校验失败。
sudo 只读检查当前启动周期、本轮开始后的内核日志，没有新的 ext4/mmc/I/O 错误。
启动前的 FAT 非正常卸载记录保留为风险，不作为继续开发阻断；未修盘或重挂载。

11 个保护文件与起始备份逐字节哈希一致。
现存 .gitignore、debug.sh、相机配置/源码及历史日志的修改保留，未混入提交。
5 个已记录的外部生产进程 PID/出生身份/命令保持一致，未向其发送信号。
本轮相机与 worker 已退出；没有长期进程交接。

DEBUG_SH_BEFORE_LINES: 11865
DEBUG_SH_AFTER_LINES: 11865
LEGACY_EXECUTION_FALLBACKS: 0
NATIVE_V2_MODES: 25
STATIC_ONLY_MODES: 62
LOCKED_MODES: 3
ALGORITHM_BEHAVIOR_CHANGED: NO
SAFETY_POLICY_RELAXED: NO
PRODUCTION_ENTRY_SWITCHED: NO
REAL_MOTION_TESTED: NO
REAL_REARM_SENT: NO
REAL_START_SENT: NO
MCU_PERSISTENT_CONFIG_CHANGED: NO
EXTERNAL_PROCESS_TERMINATED: NO

## 仍需实现与下一轮范围

CODE_NOT_IMPLEMENTED：
62 个 STATIC_ONLY 和 8 个 LEGACY_ONLY 入口见覆盖清单。
重点包括 7 完整健康检查，19 真实 Nav2 launch 条件输出合同解释，
23/40 底盘受限复用与采样，32.7 DepthAI 兼容 preflight，
32.8 安全相机启动/自定义参数分支，
36 real、39 promotion、43 引导标定、44 static/slow/apply、
27/41.5 产物保存与服务回退、RViz/旧终端生命周期。
19 旧 grep 要求固定 cmd_vel_nav 字面映射，与现源码条件 remap 不兼容；
本轮未放宽该检查，也未把它算作 Native。

运动/运行编排：
47 mapping、49 Nav2/planner、46/46.1 manual、
48.1/48.1-legacy/48.2 的真实底盘初始化审查与复用、许可/任务/取消/停止适配、
长期所有权交接仍未完成。三个 workbay 控制器保持原实现，隔离执行能力保留。
51 运动分支继续拒绝。生产入口替换、旧 Bash 职责删除仍有代码缺口。

RUNTIME_NOT_VERIFIED：
真实持续流的新鲜度与逐消息来源身份、所有 62 个静态入口的等价执行、
真实栈的完整生命周期及长期交接均不能用本轮结果替代。

HARDWARE_NOT_READY / NOT_OBSERVED：
当前真实语义栈缺上述服务/topic；相机最大平面缺少地面真值确认。
本轮未重新判定底盘、雷达、IMU/odom 的硬件状态。

SAFETY_ACCEPTANCE_PENDING：
真实 rearm/START、紧急停止、物理停稳和监督运动验收仍未完成。

可用候选入口：
src/washbot_debug_control/scripts/debug-v2
支持既有 menu/list/describe/plan/run/status/stop/sessions/config/explain/diagnostics。
本轮新增 run 32.5、run 32.8、run 41.2；32.8 需要相同隔离域中的相机数据，
默认不会启动相机，41.2 默认使用隔离语义域。真实 Domain 0 只读诊断需受控 shell
显式 WASHBOT_SEMANTIC_REAL=1；无自动 fake fallback。

回滚依靠本轮 Git 提交和远端 audit 原件；只反向撤销本轮 V2 文件，
不重置工作区、不还原现场相机改动。本轮无需生产部署回滚，因生产入口未切换。
