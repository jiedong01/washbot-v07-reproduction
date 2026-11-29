# workbay_follow 隔离执行交付（2026-10-12）

本轮基于 `762763863eebee45a1234a015f965813e85ccb81`，只改 V2 编排、测试、CI 与接管记录。普通 `run` 的静态模式全局保护继续生效。新增 `run-isolated-follow --backend isolated_ros_fake` 是独立、显式的测试入口。

没有启动生产 driver，也没有向生产 ROS 接口发送 motion、rearm、START 或 FollowPath；真实 bridge 的 mode/rearm/allow 发布只连接 domain 187、localhost-only、`/washbot_debug_test/workbay` 中的 fake peers。fake action servers 使用真实类型且拒绝所有 goal，readiness 只发现接口。本轮没有重新审计现场，没有替换生产 debug.sh、修改算法、安全阈值或冻结清单。

## 实现关系与执行边界

`Planner.plan` -> `static_contract`（typed inputs 绑定）-> `compile_execution` -> `WorkbayRunner.execute` -> `WorkbayROS` / `Supervisor` -> `result.json`。这三个 profile 的 `plan.runtime_program` 为 `None`；`programs.py` 的旧视图只保留作已有证据测试，无法接收本轮新输入或执行。

编译器检查三个已审查 profile 的全部条件/操作/cleanup/safety 条款，再用同一输入重新编译并逐项比较合同。未知操作、改过的条件、argv、服务端点、未解析输入、非隔离后端及长期保留策略均拒绝。原 profile 文件、冻结清单不变。review seal 不是算法冻结清单，也不能通过更新它绕过适配审查。

`execution.json` 保留原 argv、typed inputs、合同摘要以及每个隔离替换的含义；`execution_trace.json` 记录实际创建的 argv、阶段、ROS 结果、故障和 cleanup。fake peer 以真实 GetParameters 接口读回不可变的合同摘要与原 launch 参数，验证正在运行的配置。bridge 使用原 Python 模块与原参数，仅对全部五个绝对 ROS 端点及 namespace 重映射。fake mapping 实现测试状态机，**不运行三种控制器算法**。

进程管理复用 `Supervisor`：前台进程、独立进程组、保留的 Popen handle 和出生标识；外部 fake base 要同时通过身份、argv、合同文件和运行中配置读回才允许只读复用。mapping/bridge 的外部替换、旧终端工具、脱离进程组的守护进程、跨进程/重启后的长期交接仍拒绝。没有 pkill/fuser。

## ARM 运行中发现并修复的缺陷

暂停前的矩阵包含两项真实正常路径失败，不能算作人为暂停失败：session/trace 的同步 fsync 阻塞单线程 ROS 接收，导致持续发布中的 SystemState/allow lease 被错误判断为过期。修复为单独、可 join 的 ROS 接收线程，主线程 service future 通过事件等待；共享观察值由短时锁保护。新增三个 profile 的 450 ms 慢写入回归，保留原 300 ms lease、原服务时限和所有既有断言。

首次 ARM 重验又触发 Humble wait set 的 action-client 销毁竞争。service/action clients 现按 session 保留，在唯一接收线程停止后才销毁。观察线程异常仍返回 RUNTIME_PROCESS_DIED；线程无法停止仍返回 CLEANUP_FAILED，不忽略异常。两次失败证据及暂停记录都保留在独立原始证据目录，最终通过结果单独记录。

最终 ARM 全矩阵的 61 项断言通过，但旧 `test_ros_isolated.py` 地图导出夹具出现过一次 timer 与接收线程并发销毁警告。该警告保留在原始日志；中间的 cancel timer 修复仍产生一次未取回的 timer-canceled future；进一步定位到 ARM 旧 Humble 的 shutdown 不 join 尚未开始的线程池回调；最终夹具显式 join 自己的 spinner 和线程池、逐个取回回调结果，再停止 executor 和销毁 timer，数据停更用例仅停止消息发布，原无新样本断言保持不变，并新增线程异常断言。其 11 项用例随后在两个平台单独重验，使用线程警告视为错误的选项；具体结果见交付验证清单。没有屏蔽异常或删除原断言。

## 每步状态

以下状态对应本轮明确允许的**隔离共享执行链**，测试位置均在 `src/washbot_debug_control/test/`。生产适配缺口另外逐项列出，不能把隔离状态解释为生产运行授权。

| 执行步骤 | 状态 | 实现位置（`src/washbot_debug_control/washbot_debug_control/`） | 测试位置 |
|---|---|---|---|
| 输入解析 | IMPLEMENTED_AND_TESTED | `inputs.py:InputResolver`、`workbay.py:compile_execution` | `test_workbay_execution.py:test_single_typed_contract_no_compatibility_view`、`test_device_production_and_retention_are_explicitly_blocked` |
| 配置解析 | IMPLEMENTED_AND_TESTED | `planner.py:plan`、`static_profiles.py:compile_profile`、`workbay_ros.py:verify_peer` | `test_workbay_execution.py:test_unreviewed_contract_rejected_before_side_effect`、`test_workbay_ros_e2e.py:test_workbay_real_chain` |
| 组件启动/复用 | IMPLEMENTED_AND_TESTED | `workbay.py:WorkbayRunner.execute`、`supervisor/process.py:ensure/reuse` | `test_workbay_ros_e2e.py:test_workbay_real_chain`、`test_external_fake_base_reused_and_never_killed` |
| Protocol5 状态检查 | IMPLEMENTED_AND_TESTED | `workbay_ros.py:receive/protocol/wait_protocol`，复用原 bridge predicate | `test_workbay_ros_e2e.py:test_workbay_real_chain` 的 data_stop/stale_header/session_mismatch/generation_mismatch；原 `washbot_decision/test/test_follow_debug_motion_bridge.py` |
| readiness | IMPLEMENTED_AND_TESTED | `workbay_ros.py:wait_stack/nav2_readiness/assert_health` | `test_workbay_ros_e2e.py:test_workbay_real_chain` 的 complete/readiness_reject |
| 用户确认门 | IMPLEMENTED_AND_TESTED | `workbay.py:WorkbayRunner.execute` 的 user_gate | `test_workbay_ros_e2e.py:test_user_gate_refusal_before_task`、complete |
| 任务请求 | IMPLEMENTED_AND_TESTED | `workbay_ros.py:request_start`，真实 Trigger transport | `test_workbay_ros_e2e.py:test_workbay_real_chain` 的 service_reject/service_timeout/complete |
| monitor | IMPLEMENTED_AND_TESTED | `workbay_ros.py:monitor/status_evidence` | `test_workbay_ros_e2e.py:test_workbay_real_chain` 的 complete/status_stop/process_exit |
| 取消/停止 | IMPLEMENTED_AND_TESTED | `workbay_ros.py:abort_confirm`，复用原 `AbortConfirmation` | `test_workbay_ros_e2e.py:test_workbay_real_chain` 的 cancel/cancel_unconfirmed/cancel_nonzero/abort_reject |
| cleanup | IMPLEMENTED_AND_TESTED | `workbay.py` 的 finally、`Supervisor.rollback` | 每个 `test_workbay_real_chain` 都再次 rollback；`test_unrelated_external_process_is_rejected_and_survives` |
| 进程保留/交接 | NOT_IMPLEMENTED | `IsolatedBackend.__init__` 明确拒绝 durable handoff；原 in-process Supervisor.transfer 不等于持久接管 | `test_workbay_execution.py:test_device_production_and_retention_are_explicitly_blocked` 验证阻断，不是实现证明 |
| 结果保存 | IMPLEMENTED_AND_TESTED | `session/manifest.py:SessionStore`、`workbay.py:record`、`result.json` | `test_workbay_ros_e2e.py:test_workbay_real_chain`、`test_workbay_execution.py:test_isolation_cannot_fall_back` |

checkpoint 时输入与静态配置解析已有测试；static_contract 的组件启动、状态/readiness 适配、门、任务、monitor、取消、cleanup 和结果串联尚无可执行链。旧内核与零散 ROS transport 存在，不等于这些 workbay profile 已经实现。本轮补的是上述串联和隔离适配。

隔离执行还要求 `nfc=false`（默认值）。`nfc=true` 仅完成参数绑定，NFC 节点适配为 NOT_IMPLEMENTED；执行入口在启动 ROS/进程前明确拒绝，回归位置为 `test_workbay_execution.py:test_unimplemented_nfc_branch_refused_before_ros_or_processes`。

## 三个 profile 的覆盖与剩余阻断

| profile | 保留的原控制器与参数 | 本轮执行覆盖 | 尚未实现的生产步骤 |
|---|---|---|---|
| 48.1 | `mode48_1_nav2`；Nav2/BT；`max_mapping_linear_speed=0.025`、`max_mapping_angular_speed=0.12` 及其余原 launch 参数 | 原 bridge + fake typed Protocol5 + 五个 lifecycle ACTIVE、四个 typed action presence、唯一 output owner；原 geometry status/abort 合同 | 真实 base 冷启动/复用与 capability 校验适配、真实 sensor/device preflight、真实 Nav2/BT 栈启动适配、TTY r/resume、持久保留/交接 |
| 48.1-legacy | `mode48_1_geometry`；geometry follow；原参数 | 原 bridge + typed Protocol5 + geometry status/abort、任务、取消、cleanup | 真实 base/device preflight、真实 geometry 栈启动适配、TTY、持久保留/交接 |
| 48.2 | 原 lidar-follow/keyframe/semantic；`start_semantic=true`、Nav2=false；没有替换为 geometry/Nav2 | 原 bridge + typed Protocol5 + 原 String task state、Trigger、Twist 确认、任务、取消、cleanup | 真实 base/device preflight、真实 lidar/keyframe/semantic 栈启动适配、TTY、持久保留/交接 |

三个 profile 都保持 `allow_autonomous_motion=false`。fixture 不运行控制算法，不能证明控制器效果或传感器可用。48.2 原 scalar state 没有 task UUID/source stamp，证据只声称请求后的接收和关联的 Protocol5 identity；无法证明任意旧任务的唯一归属。需要更强关联时应阻断，不能杜撰接口字段。

协议逻辑与 MCU 分开：真实 ROS 消息验证了 header/receive freshness、boot/session echo、command_generation 固定以及原 bridge rearm/allow 逻辑；没有验证 MCU 固件、DEVICE_INFO capability admission、UDP wire、真实 rearm、物理急停或停止距离。完整生产链不是“只差实机验证”，上表所列适配代码仍未实现。已完成的编排/观测/确认逻辑仍需真实环境证据，但这不解除生产适配阻断。

## 完整执行证据

ARM 安装包的最终补充验证提交为 `bd204aa4d15173aa7837cf33a5dbb2a91890a188`；安装目录与源码逐个 Python 文件的 SHA256 相同，证据保存在验证清单的 `installed_provenance`。三个正常路径使用相同最终实现：

| profile | ARM session | 完整原始字段摘录 |
|---|---|---|
| 48.1 | `20261012T100803_mode48_1_fcbbc84bc1dd` | [执行合同、真实 argv、阶段、结果和进程](workbay_evidence_20261012/48_1_complete.json) |
| 48.1-legacy | `20261012T100822_mode48_1_legacy_d459b40fa222` | [完整证据](workbay_evidence_20261012/48_1-legacy_complete.json) |
| 48.2 | `20261012T100840_mode48_2_14f425517449` | [完整证据](workbay_evidence_20261012/48_2_complete.json) |

48.1 的实际链路为 `WorkbayRunner → fake BaseLinkState/SystemState + 原 follow_debug_motion_bridge → 五个 lifecycle / 四个 action 接口检查 → START 门 → Trigger(success=true) → COMPLETED 状态 → 停止 bridge → rollback → COMPLETED`。全部 ROS 交互使用真实 DDS 和接口类型；最终 base/mapping/bridge 均为 stopped/exited，cleanup errors 为空。

故障链另外保留 [取消未确认](workbay_evidence_20261012/48_1_cancel_unconfirmed.json) 和 [关键进程退出](workbay_evidence_20261012/48_1_process_exit.json)。前者保留 USER_ABORT 主因，后者保留 RUNTIME_PROCESS_DIED 主因；二者都因缺少停止确认返回 CLEANUP_FAILED，即使操作系统子进程已经清理，也不把业务 cleanup 报成成功。

完整矩阵在 `1bedccbf096e2c23c19138e0bf0cb79508dc4e2a` 上实跑：本地 61 项、ARM 61 项（50 项 workbay + 11 项既有 ROS 测试）。之后 `7705f9e` 只增加 NFC=true 的提前拒绝和回归，`bd204aa` / `823a092` / `821678b` 只修复既有测试夹具；补充验证单独登记，不能将全矩阵测试提交冒充最终文档提交。14 个故障/正常场景各覆盖三个 profile；每例都再次 cleanup，额外验证确认门拒绝、外部复用与无关进程不被误杀、慢写入。

最终计数：离线 289 passed / 61 skipped（这 61 项在显式 ROS 矩阵中另跑）；两个平台完整 ROS 矩阵各 61 passed；最终实现的三个正常路径加三个慢写入回归在两个平台各 6 passed；修复旧测试夹具后两个平台各 11 passed 且日志无未取回异常；ARM 最终边界测试 18 passed；原 bridge 协议逻辑 10 passed。重复检查不累计为额外场景覆盖。冻结检查保留 597 文件、原 97 模式，变更列表为空，Bash 语法和提交差异检查通过。

## 复现（只在隔离验证环境）

不要 source 生产 overlay。接口包可由原 source 在独立 build/install/log 目录构建，算法 source 不修改。需要 ROS Humble、`washbot_msgs`、`washbot_mode48_interfaces`、原 `washbot_decision` 模块和本轮 V2 包。实际构建、测试平台、测试提交和逐用例结果见 [验证清单](workbay_validation_20261012.json)。下列构建只写指定测试目录：

```bash
# 当前目录为独立 ros2_ws_debug_v2 checkout；在清洁子 shell 执行。
source /opt/ros/humble/setup.bash
FOLLOW_TEST_ROOT=/tmp/washbot-follow-build
colcon --log-base "$FOLLOW_TEST_ROOT/log" build \
  --base-paths src/washbot_msgs src/washbot_mode48_interfaces src/washbot_debug_control \
  --build-base "$FOLLOW_TEST_ROOT/build" --install-base "$FOLLOW_TEST_ROOT/install" \
  --executor sequential --cmake-args -DBUILD_TESTING=OFF
source "$FOLLOW_TEST_ROOT/install/setup.bash"
export PYTHONPATH="$PWD/src/washbot_decision:$PYTHONPATH"
```

```bash
# 在独立 checkout 中，使用清洁子 shell；以下变量必须显式设置。
source /opt/ros/humble/setup.bash
# source 独立接口/V2 install/setup.bash；禁止生产 ros2_ws/install
export ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1 WASHBOT_V2_ROS_TEST=1
export FINAL_MOTION_CHAIN_READY=0
python3 -m washbot_debug_control.cli --workspace "$PWD" \
  --session-dir /tmp/workbay-v2-evidence run-isolated-follow 48.1 \
  --backend isolated_ros_fake --input serial=/dev/washbot_debug_fake --input start=START
python3 -m pytest src/washbot_debug_control/test/test_workbay_ros_e2e.py src/washbot_debug_control/test/test_ros_isolated.py -q
```

补充验证命令（保留现有检查）：

```bash
python3 -m pytest src/washbot_decision/test/test_follow_debug_motion_bridge.py -q
WASHBOT_V2_ROS_TEST=0 PYTHONPATH=src/washbot_debug_control python3 -m pytest src/washbot_debug_control/test -q -p no:cacheprovider
python3 tools/debug_control_plane_baseline/phase25_audit.py
bash -n debug.sh
git diff --check
git show --format= --check HEAD
```

测试命名空间内的 start/abort service、mode/rearm 以及故障注入 Twist 不接机器人。CLI 不提供生产 backend，也不会默认降级到生产接口。普通 run 的三个 profile 和其它静态模式继续阻断。

## 现场增量与完整性

[现场增量清单](field_takeover_delta_20261012.json) 独立登记现场 `51/photo_capture/rgbd_capture` 的入口、7 个拍照 source/test/doc 文件，以及 OAK 配置和兼容代码、拍照输出的 `.gitignore` 差异，共 11 项。来源是 2026-10-08 已验证、已备份的现场快照，每个文件附 SHA256 与尚缺的兼容测试。没有把此清单静默并入或覆盖原 97 模式云端基线。本轮未进行拍照/相机算法或硬件接管。

CI 工作流只扩充 push branch filter，保留 pytest、597 文件冻结审查、Bash 语法与提交差异检查。CI 是否通过必须查提交后的 Actions 运行记录及 `head_sha`，不能从本地结果或 checkpoint 推断。
