# 洗车机器人 Protocol 4.4 当前开发交接

更新时间：2026-08-19（上位机增量代码步骤 6.1～6.8、隔离集成、最小编译/协议验证与非强制快进推送完成）

当前上位机共享工作空间：`/home/sunrise/ros2_ws`

目标仓库：`git@github.com:Aatrox114/washbot_ros2.git`

目标分支：`protocol4.4`（已从推送前 `22edc9424078a0bd75ae79968964e3efa60800f1` 快进更新）

共享工作区分支/HEAD：`fix/protocol44-post-merge-regressions-20260818` / `f031bc86ae9c7582372957da14f79e101b9b2510`（未配置 upstream）

隔离集成区：`/home/sunrise/protocol44_integration_20260819_134747`

目标运行环境：Ubuntu + ROS 2 Humble；底盘上位机默认地址 `192.168.10.2`，下位机默认地址 `192.168.10.5:20001`

当前软件状态：Protocol 4.4 的上位机协议解析、session/boot 恢复、显式控制模式、维护事务、
六路超声安全一致性检查、隔离运动链和分阶段验收工具已在当前上位机 Git 基线中实现。
2026-08-18～19 已完成合并后步骤 6.1～6.8 审计和增量修复：严格帧解析、session 重臂证据、
控制 override 的 session 绑定、维护响应顺序与坏帧序号门已进入当前 HEAD；BASE/ULTRA
语义、节点/CMake/ROS 接口、4.4 独立配置和默认 4.2 回滚入口经核查无需重复修改。关键文件
哈希一致的隔离副本已通过最小构建、相关协议测试、定向安全用例和 localhost fake MCU
零运动回环。现有步骤 4.1～4.4 本地报告仍只能证明离线/fake 检查，不能证明当前
Protocol 4.4 已通过真机联合、真实标定、真实掉电持久化或真实底盘运动验收。

当前部署状态必须保持：

```text
PROTOCOL44_WIRE_ADDENDUM=SIGNED_PASS
PROTOCOL44_OFFLINE_BUILD_AND_TEST=PASS_20260817
PROTOCOL44_POST_MERGE_REGRESSION_FIXES=PASS_20260819
PROTOCOL44_MINIMAL_BUILD_AND_TEST=PASS_EXACT_HASH_ISOLATED_COPY_20260819
PROTOCOL44_LOCALHOST_FAKE_LOOPBACK=PASS_ZERO_MOTION_20260819
PROTOCOL44_REAL_JOINT_BENCH=NOT_TESTED_IN_CURRENT_WORKSPACE
PROTOCOL44_REAL_BASE_MOTION=NOT_TESTED
FINAL_MOTION_CHAIN_READY=false
NAV2_AUTOSTART=false
MOTION_GATE_OUTPUT_ENABLED=false_BY_DEFAULT
CURRENT_WORKSPACE_GIT_IDENTITY=fix/protocol44-post-merge-regressions-20260818@f031bc86
CURRENT_WORKSPACE_SHARED_DIRTY=true
```

本文是当前 Protocol 4.4 上位机 Git 基线的交接入口。Protocol 4.3 交接文档只用于本文的章节、
证据表达和交接风格参考；本文没有把 Protocol 4.3 的技术结论直接当作 Protocol 4.4
事实。凡本地不能从代码、配置、验收 JSON、哈希或本轮命令复核的项目均标为“待确认”
或 `NOT TESTED`。

## 一、必须先知道的当前结论

- 当前目录 `/home/sunrise/ros2_ws` 是 Git 仓库；当前分支为
  `fix/protocol44-post-merge-regressions-20260818`，HEAD 为
  `f031bc86ae9c7582372957da14f79e101b9b2510`，`origin` 指向
  `git@github.com:Aatrox114/washbot_ros2.git`，当前分支未配置 upstream。
- 当前共享工作区 dirty：存在其他工程师的 bringup/mapping/decision/description 删除和
  `src/washbot_mapping/` 未跟踪内容。Protocol 4.4 核心目标路径无本任务未提交差异；
  `src/washbot_bringup/package.xml`、`setup.py` 是既有他人删除，本轮没有恢复、stash、clean
  或覆盖。
- `acceptance/protocol44/prerequisite_latest.json` 保存的是历史签署前置状态：阶段
  0.1/0.2/0.3 为 PASS、stage 0 为 GO，但其记录的工作空间是
  `/home/sunrise/ros2_ws`、分支是 `protocol4.3A`、HEAD 是
  `90456798d9ee064b2c2db2bcff8fe288ce77c7f6`，且记录为 dirty。它不是当前
  `f031bc86` 上位机基线的身份凭证。
- 线协议附录 `docs/protocol4_4_wire_addendum.md` 状态为 `SIGNED / PASS`，签署时间
  `2026-08-14T12:11:22+08:00`。签署范围只放行离线开发、fake MCU 和受控联调准备，
  不放行真实运动链、Nav2 或真实底盘运动。
- 线协议帧中的 `version` 仍固定为 `0x01`；`4.4` 是上层行为 profile，绝不能把
  wire version 写成 `0x44`。
- `src/washbot_base_driver/config/base_driver_protocol44.yaml` 虽将 `cmd_topic` 命名为
  `/cmd_vel_final`，但 `protocol44_base_acceptance_authorized=false`，base driver 默认
  拒绝连接该最终运动入口。
- `src/washbot_bringup/config/motion_chain_protocol44.yaml` 中 `output_enabled=false` 且
  `protocol44_base_acceptance_authorized=false`；
  `washbot_motion_chain.launch.py` 中 `FINAL_MOTION_CHAIN_READY=False`。这些是部署锁，
  不是待随手修改的调试开关。
- 真实 base-only 验收 launch 必须同时得到七项明确确认、双端授权 gate 输出，并输入
  真实步骤 4.1、4.2、4.3 PASS 报告；其中 4.2 必须 `real_motion=true`，4.3 必须
  `real_power_cycle=true`。当前本地报告不满足这些条件。
- 当前源码的安全恢复原则是 fail-closed：boot 改变、链路失联、硬超时、安全状态、
  状态陈旧、维护事务或上游抑制均关门；恢复后不会自动恢复旧 Twist，必须显式 rearm
  并接收新命令。
- 当前 HEAD 已包含四个合并后增量修复提交：`2c6235b` 严格帧解析、`7ba1a11` session
  重臂证据、`de243e0` 控制模式确认按 session 刷新、`f031bc8` 维护响应顺序。步骤 6.1、
  6.3、6.7、6.8 经逐项审计无需制造空提交。
- 机器人运动和维护写入只能在授权、机械隔离/隔离试验区、现场监管和物理急停可用时
  进行。未经真实证据签署不得启用 Nav2，不得把 fake/local PASS 写成真机 PASS。

## 二、当前完成度矩阵

本文使用 `PASS`、`PARTIAL`、`FAIL`、`BLOCKED` 和 `NOT TESTED`。`PASS（代码/离线）`
与 `PASS（localhost fake）` 均不等于 `PASS（真机）`。

| 项目 | 当前状态 | 可核验结论 |
|---|---|---|
| Protocol 4.4 线协议附录 | PASS（签署文档） | 附录和 golden vectors 已形成，wire version 为 `0x01` |
| 通用帧、CRC、维护类型解析 | PASS（代码/离线） | C++ 单元测试及 golden frame 覆盖 |
| session、boot 变化和 500 ms 硬超时恢复 | PASS（代码/localhost fake） | 单元测试与 step13 loopback 通过；当前真机未复验 |
| STOP/VELOCITY/QUICK_STOP/DISABLE | PASS（代码/localhost fake） | step21 零运动闭环通过；真实制动性能未由本轮证明 |
| 参数 GET/SET、readback、persist/reboot 语义 | PASS（代码/localhost fake） | step22 fake Flash 流程通过；真实 Flash/掉电未测试 |
| CLEAR_FAULT 与新鲜状态确认 | PASS（代码/离线） | 实现和测试存在；真实故障注入/清除未测试 |
| 参数白名单与范围检查 | PASS（代码/离线） | 20 个 uint32 参数在实现与测试中受限 |
| 六路超声 mask 与一致性检查 | PASS（代码/离线） | active/valid/warning/stop/hard-stop/fault 规则有测试 |
| BASE/ULTRASONIC 跨帧一致性 | PASS（代码/离线） | 连续 4 次矛盾才锁定的策略已实现；250/300 ms 差异待确认 |
| 隔离 localhost bench | PASS（代码/localhost fake） | launch 强制 loopback、隔离命令话题、gate 输出关闭 |
| 真实零运动 joint bench | NOT TESTED（当前 HEAD） | launch 和 recorder 已实现，但当前没有签署的真实 4.1 报告 |
| 真实标定和真实运动步骤 4.2 | NOT TESTED（当前 HEAD） | 本地报告明确 `real calibration NOT_TESTED`、参数 `NOT_MEASURED` |
| 真实维护写入/掉电步骤 4.3 | NOT TESTED（当前 HEAD） | 本地报告使用 fake Flash，无真实写入、掉电或故障注入 |
| base-only 真实运动步骤 4.4 | NOT TESTED | 本地报告中 base link accepted=false、P4.4-BASE ready=false |
| 通用运动链配置 | PASS（隔离软件） | arbiter/smoother/collision monitor/gate 静态合同与测试通过 |
| `/cmd_vel_final` 真实连接 | BLOCKED | 双端授权默认关闭；缺真实 4.1～4.3 前置证据 |
| Nav2 自动运动 | BLOCKED | `FINAL_MOTION_CHAIN_READY=false`，base-only launch 明确禁止 Nav2 |
| 历史快照三包构建 | PASS（临时副本，2026-08-17） | 3 packages finished |
| 历史快照全量测试 | PASS（临时副本，2026-08-17） | 391 tests，0 errors，0 failures，1 skipped |
| 当前上位机最小构建 | PASS（同哈希隔离副本，2026-08-19） | `washbot_msgs`、`washbot_base_driver` 构建通过；协议库、节点和三项 C++ 测试 clean-first 重编译通过 |
| 当前上位机相关协议测试 | PASS（同哈希隔离副本，2026-08-19） | 5/5 CTest、底层 99 项用例通过；6/6 定向安全用例通过 |
| 当前上位机 bringup 静态合同 | PASS（同哈希隔离副本，2026-08-19） | motion gate/node/base acceptance/bench 相关 55 项测试通过 |
| 独立步骤哈希清单 | PASS | step31/41/42/43/44 对应独立清单均核验通过 |
| 总体 `acceptance/protocol44/SHA256SUMS` | FAIL（当前上位机） | `debug.sh` 在共享工作区被他人删除，另有 2 个现存文件哈希不匹配 |
| 当前 Git 基线与远端关系 | PASS（集成目标） | `protocol4.4` 已从记录基线普通快进推送并经 `git ls-remote` 核对；共享工作区仍 dirty 且共享修复分支无 upstream |

## 三、项目背景、目标和当前完成范围

### 3.1 开发目标

当前代码把 Protocol 4 通用底盘链扩展为可审计的 4.4 profile，目标集中在四类能力：

1. 明确上下位机维护线协议、事务关联、重试幂等、参数版本和持久化语义；
2. 以 session、boot、STOP 回显和实际零速建立可恢复但不自动复动的链路状态机；
3. 把控制模式变更、参数维护、故障清除和六路超声安全状态纳入统一 fail-closed 约束；
4. 提供从 localhost fake、物理隔离联合台架、维护台架到 base-only 低速真机的分级入口，
   且默认不能绕过前置证据和运动门。

### 3.2 相对既有 Protocol 4 代码层的主要变化

以下变化均来自当前 4.4 代码与附录，不代表对 Protocol 4.3 历史实现作未经复核的描述：

- 在原通用帧上增加 `SET_PARAM`、`GET_PARAM`、`PARAM_REPORT`、`CLEAR_FAULT`、`ACK`
  和 `NACK` 的完整合同；
- 引入 transaction ID、按消息 type 独立序号、重复响应重放、冲突事务拒绝和单事务并发；
- 引入整套参数的 `parameter_version`、运行/Flash 来源以及持久化后的重启读回确认；
- 引入显式 `BaseLinkState`、boot 变化、session 重建、STOP 建链和硬超时锁定恢复；
- 引入 STOP、VELOCITY、QUICK_STOP、DISABLE 显式控制模式服务与回显完成条件；
- 强化六路超声 active mask 计算、hard-stop 全方向规则、跨 BASE/ULTRASONIC 状态一致性；
- 新增 `/base/*` 维护服务和 `/base/maintenance_status` 可观测状态；
- 新增 Protocol 4.4 专用配置、safe-by-default launch、fake MCU、网络故障代理、recorder、
  分步骤 checker 和机器可读验收报告；
- 引入 base-only 低速链，但保留双端授权、真实前置报告与 Nav2 禁止门禁。

### 3.3 本阶段未完成的范围

- 目标 `protocol4.4` 已完成快进推送；共享修复分支仍未配置 upstream，PR/审核责任人仍待协调；
- 没有证明下位机当前运行固件与历史签署身份一致，也没有下位机二进制哈希；
- 没有完成当前 HEAD 的真实 4.1 joint bench；
- 没有完成真实里程/转角标定、真实运动和制动验收；
- 没有完成真实 Flash 写入、真实掉电重启、真实故障注入和故障清除；
- 没有完成 base-only 低速真实运动或 soak；
- 没有开放 `/cmd_vel_final` 的常规部署输出，没有启用 Nav2 或自动洗车。

## 四、正式线协议

### 4.1 通用帧

```text
AA 55 | version | type | seq | len | payload | crc_L crc_H
```

| 项目 | 合同 |
|---|---|
| `version` | 固定 `0x01`，不得使用 `0x44` |
| 多字节字段 | 小端；`float32` 为 IEEE 754 小端；有符号数为二进制补码 |
| CRC | CRC16-MODBUS，初值 `0xFFFF`，多项式 `0xA001`，低字节先发 |
| CRC 范围 | 从帧头到 payload 末尾，不含 CRC 字段本身 |
| 最大 payload | 64 字节 |
| UDP 边界 | 每个数据报恰好一个完整帧 |
| 非法输入 | 未知 type/枚举、非零保留位、错误长度必须丢弃，不猜测解析 |

### 4.2 Protocol 4.4 维护消息

| type | 方向 | 名称 | payload 长度 | 核心字段 |
|---:|---|---|---:|---|
| `0x10` | 上位机→下位机 | `SET_PARAM` | 10 | transaction_id、param_id、value_type、persist、value |
| `0x11` | 下位机→上位机 | `PARAM_REPORT` | 16 | transaction_id、param_id、value_type、source、persisted、reserved、value、parameter_version |
| `0x12` | 上位机→下位机 | `CLEAR_FAULT` | 6 | fault_mask、`confirm_code=0xA55A` |
| `0x13` | 上位机→下位机 | `GET_PARAM` | 4 | transaction_id、param_id |
| `0x7E` | 下位机→上位机 | `ACK` | 10 | transaction_id、request_type、result_code、error_code、parameter_version |
| `0x7F` | 下位机→上位机 | `NACK` | 10 | 与 ACK 相同布局 |

`SET_PARAM`、`GET_PARAM`、`CLEAR_FAULT` 必须各自产生一次可缓存 ACK/NACK；成功
`GET_PARAM` 的顺序是 ACK 后 PARAM_REPORT。`CMD_VEL` 不发送 ACK/NACK。

参数值类型为 `0=int32`、`1=uint32`、`2=float32`。PARAM_REPORT 的来源为
`0=DEFAULT`、`1=FLASH`、`2=RUNTIME`、`3=FACTORY_CALIBRATION`。ACK 的 error code
必须为 0，NACK 的 error code 必须非零。

结果码：

| 值 | 名称 | 规则 |
|---:|---|---|
| `0x00` | `SUCCESS` | 只用于 ACK |
| `0x01` | `REJECTED` | 修正请求/条件后使用新事务 |
| `0x02` | `BUSY_RETRYABLE` | 可复用同一事务重试 |
| `0x03` | `FAILED_NO_CHANGE` | 确认未生效或未持久化 |

错误码：

| 范围 | 定义 |
|---|---|
| `0x0000` | `NONE` |
| `0x0001`～`0x0006` | unsupported type、长度/保留位、参数不存在、类型不符、越界、persist 标志非法 |
| `0x0007`～`0x000C` | 未停车/模式错误、故障仍在、确认码错误、busy、Flash 写失败、session 未就绪 |
| `0x000D` | `DUPLICATE_TRANSACTION_CONFLICT` |
| `0x000E` | `INTERNAL_ERROR` |

错误码逐项权威名称以 `docs/protocol4_4_wire_addendum.md` 为准；新增或改码必须重签
附录并更新 golden vectors，不能只改单边实现。

### 4.3 序号、事务与幂等

- 每个消息 type 独立维护 16 位 TX/RX 序号；`delta=(uint16_t)(new-last)`，0 是重复，
  1～32767 是新包，32768～65535 是旧包；
- 新请求的 `transaction_id` 必须非零且等于请求帧 `seq`；CLEAR_FAULT 直接用帧 seq；
- 超时重试必须逐字节复用原请求、原 seq 和原 transaction ID；
- 内容一致的重复事务不重复执行，而是重放缓存响应；同事务号但 type 或 payload 不同
  返回 `DUPLICATE_TRANSACTION_CONFLICT`，不得改运行值或 Flash；
- 下位机按当前 session 至少缓存最近 32 个事务或至少 10 秒，取更严格者；
- ACK、NACK、PARAM_REPORT 各自使用独立下位机发送 seq。响应 frame seq 不是事务号，
  事务关联只看 payload 中的 transaction ID；
- 当前上位机采用单维护事务并发模型；维护期间拒绝控制模式变化和 Twist。

### 4.4 参数版本和持久化

`parameter_version` 是整套生效参数的 uint32 版本，启动后不得为 0。只有实际值成功改变
才恰好递增一次；拒绝、失败、重复重放和写相同值不得递增。`0xFFFFFFFF` 回绕到 1，跳过
0。Flash 合同要求结构版本、CRC、提交标记和主备/双区事务，未提交区不得被加载。

上位机 SET 的完成条件不是“收到 ACK”这么简单：

- 所有成功 SET 都要求立即 GET/readback 与请求值一致；
- `persist=1` 还要求真实重启后读到 `source=FLASH`、`persisted=1` 和一致值；
- CLEAR_FAULT 的 ACK 后还要等待新鲜 BASE_STATE 验证目标故障位确实清除；
- 物理急停、驱动/编码器严重故障、过流/过温/欠压或硬停车障碍仍存在时不得通过
  CLEAR_FAULT 绕过物理联锁。

### 4.5 Golden vectors

共同字节级基准位于：

`src/washbot_base_driver/test/data/protocol44_golden_frames.yaml`

该文件包含 SET_PARAM、GET_PARAM、PARAM_REPORT、ACK、CLEAR_FAULT、NACK 共 6 组完整帧
及 CRC。上下位机若生成不同字节，步骤 0.3 应失败并停止联调。

## 五、session、控制状态与超声安全

### 5.1 session、boot 和链路状态机

- 配置 `session_id=0` 时，上位机进程生成非零 session；
- 检测到 `boot_id` 改变时立即关门，清除旧命令、入站序号和事务状态，并生成不同的新
  session；
- 新 session 先发 STOP；只有 session/command seq 回显证明 STOP 被接受、实际轮速为零，
  且 BASE/ULTRASONIC 连续健康达到配置帧数后，链路才能 READY；
- 通信硬超时上限固定为 500 ms，不允许远程参数把它调大；
- CRC 错误、错误 session、错误长度、重复包、旧包不刷新 lease 或硬超时计时；
- 硬超时恢复固定为“合法 STOP → STOP 回显 → 实际零速 → 硬超时位清除 → 新 VELOCITY”；
- 异常解除只恢复资格，不恢复缓存旧速度。

`BaseLinkState.msg` 的 link state：

| 值 | 名称 | 含义摘要 |
|---:|---|---|
| 0 | DISCONNECTED | 未连接 |
| 1 | ESTABLISHING_STOP | 建链 STOP 阶段 |
| 2 | VERIFYING | 连续健康验证 |
| 3 | READY | session 和安全条件就绪 |
| 4 | BOOT_CHANGED | 检测到下位机重启 |
| 5 | LOST | 状态流失联 |
| 6 | HARD_TIMEOUT_LOCKED | 硬超时锁定 |
| 7 | SAFETY_LOCKED | 安全条件锁定 |
| 255 | UNSUPPORTED | 不支持的组合/版本 |

### 5.2 显式控制模式

| 值 | 模式 | 上位机完成条件 |
|---:|---|---|
| 0 | STOP | 模式回显且实际零速 |
| 1 | VELOCITY | 完成解锁后 rearm，仍需一条新 Twist |
| 2 | QUICK_STOP | 模式回显且实际零速 |
| 3 | DISABLE | 模式回显且实际零速 |

ROS 服务为 `/base/set_control_mode`。STOP、QUICK_STOP、DISABLE 不能只以服务接受作为
完成；必须观察下位机回显和实际零速。维护事务活动时控制模式切换和 Twist 均被拒绝。

### 5.3 六路超声规则

六路完整 mask 为 `0x3F`：

```text
fault_mask = (~valid_mask) & 0x3F
v_translation_i = max(0, vx_applied * cos(theta_i))
v_rotation_i    = abs(wz_applied) * r_i * k_rot_i / 1000
v_close_i       = v_translation_i + v_rotation_i
```

- epsilon 为 20 mm/s 和 20 mrad/s；原地旋转超过 epsilon 时六路均进入 active mask；
- active mask 表示几何上应参与判断的通道，不能预先与 valid mask 相与；
- warning/stop 必须是 active 且 valid 的子集；hard-stop 必须是 valid 的子集，但全方向
  生效且不依赖 active mask；
- stop 或 hard-stop 导致 `OBSTACLE_STOP`，active fault 导致 `FAULT_STOP`，warning 导致
  `SPEED_LIMITED`；
- stop/fault 时 forward、reverse、rotation 三个 limit 必须全部为 0；
- BASE_STATE 与 ULTRASONIC_STATE 矛盾连续 4 次才确认并锁定，短暂单帧差异不立即定性；
- 恢复还必须满足连续有效、超过滞回阈值、实际速度符合预期以及收到新命令。

## 六、关键模块、文件和职责

| 路径 | 职责 |
|---|---|
| `docs/protocol4_4_wire_addendum.md` | 签署的 4.4 线协议权威附录 |
| `protocol4_4_wire_addendum.md` | 顶层副本；当前与 docs 副本一致，长期需防漂移 |
| `src/washbot_base_driver/include/washbot_base_driver/protocol4.hpp` / `src/washbot_base_driver/src/protocol4.cpp` | 通用帧、CRC、既有状态/命令与 4.4 帧编解码 |
| `src/washbot_base_driver/include/washbot_base_driver/protocol_profile.hpp` | 协议 profile 和字段能力选择 |
| `src/washbot_base_driver/include/washbot_base_driver/protocol44_session.hpp` / `src/washbot_base_driver/src/protocol44_session.cpp` | session、boot、seq、状态健康与恢复 |
| `src/washbot_base_driver/include/washbot_base_driver/protocol44_control_mode.hpp` / `src/washbot_base_driver/src/protocol44_control_mode.cpp` | 显式控制模式请求、回显和完成状态 |
| `src/washbot_base_driver/include/washbot_base_driver/maintenance_transaction.hpp` / `src/washbot_base_driver/src/maintenance_transaction.cpp` | 维护事务、重试、readback、持久化确认 |
| `src/washbot_base_driver/src/base_driver_node.cpp` | UDP/串口节点、ROS 接口、安全门、状态发布与参数白名单 |
| `src/washbot_base_driver/config/base_driver_protocol44.yaml` | 4.4 底盘默认产品配置和维护超时 |
| `src/washbot_msgs/msg/BaseLinkState.msg` | 链路/session/控制模式可观测状态 |
| `src/washbot_msgs/msg/BaseMaintenanceStatus.msg` | 维护事务状态、尝试次数、结果和统计 |
| `src/washbot_msgs/msg/BaseState.msg` | BASE_STATE 的完整 ROS 映射 |
| `src/washbot_msgs/msg/UltrasonicState.msg` | 六路距离、mask、安全态和速度限制 |
| `src/washbot_msgs/srv/SetBaseControlMode.srv` | 控制模式请求和完成结果 |
| `src/washbot_msgs/srv/SetBaseParameter.srv` | 参数写入、readback 和 reboot 验证结果 |
| `src/washbot_msgs/srv/GetBaseParameter.srv` | 参数读取和版本/来源返回 |
| `src/washbot_msgs/srv/ClearBaseFault.srv` | 故障清除及状态确认 |
| `src/washbot_bringup/washbot_bringup/cmd_vel_arbiter.py` | nav/task/teleop 速度源仲裁 |
| `src/washbot_bringup/washbot_bringup/motion_gate.py` / `motion_gate_node.py` | fail-closed 最终运动门、rearm 和原因发布 |
| `src/washbot_bringup/config/motion_chain_protocol44.yaml` | 通用 4.4 隔离运动链参数 |
| `src/washbot_bringup/config/protocol44_base_acceptance.yaml` | base-only 低速验收限幅配置 |
| `src/washbot_bringup/launch/washbot_protocol44_bench.launch.py` | localhost fake 零运动 bench |
| `src/washbot_bringup/launch/washbot_protocol44_joint_bench.launch.py` | 授权、机械隔离的真实零运动联合 bench |
| `src/washbot_bringup/launch/washbot_protocol44_maintenance_bench.launch.py` | 授权、监管、快照确认的真实维护 bench |
| `src/washbot_bringup/launch/washbot_protocol44_base_acceptance.launch.py` | 有真实 4.1～4.3 前置报告的 base-only 低速链 |
| `src/washbot_base_driver/tools/fake_mcu_protocol4.py` | localhost fake 下位机与故障/重启场景 |
| `src/washbot_base_driver/tools/protocol44_*` | 各步骤 checker、recorder、fake probe 和网络故障代理 |
| `protocol44_step13_loopback.sh` | session/boot/硬超时零运动闭环 |
| `protocol44_step21_control_mode_loopback.sh` | 控制模式零运动闭环 |
| `protocol44_step22_compat_loopback.sh` | 维护、持久化、重启与互斥零运动闭环 |
| `debug.sh` | HEAD 中的模式 35～39 前置、分步检查和安全调试入口；当前共享 worktree 被他人删除，禁止本任务擅自恢复 |
| `acceptance/protocol44/` | 签署前置、本地步骤报告、pcap 和哈希清单 |

## 七、ROS 接口、白名单和关键默认配置

### 7.1 主要 ROS 接口

| 类别 | 默认名称 |
|---|---|
| 最终命令输入 | `/cmd_vel_final`（默认仍受授权锁拒绝） |
| 轮式里程计 | `/wheel/odom` |
| 底盘状态 | `/base/state` |
| 安全状态 | `/base/safety_state` |
| 超声状态 | `/base/ultrasonic_state` |
| 链路状态 | `/base/link_state` |
| 维护状态 | `/base/maintenance_status` |
| 诊断 | `/diagnostics` |
| 设置/读取参数 | `/base/set_parameter`、`/base/get_parameter` |
| 清除故障 | `/base/clear_fault` |
| 设置控制模式 | `/base/set_control_mode` |
| 运动门 rearm | `/motion_gate/rearm` |
| 受控 base-only 输入 | `/protocol44/base_acceptance/teleop` |

### 7.2 可维护参数白名单

当前上位机白名单全部要求 `uint32`：

| ID | 名称 | 允许范围 |
|---:|---|---:|
| `0x0001` | `wheel_track_mm` | 100～3000 |
| `0x0002` | `left_wheel_radius_um` | 10000～1000000 |
| `0x0003` | `right_wheel_radius_um` | 10000～1000000 |
| `0x0004` | `left_encoder_ticks_per_rev` | 1～10000000 |
| `0x0005` | `right_encoder_ticks_per_rev` | 1～10000000 |
| `0x0006` | `max_linear_speed_mm_s` | 1～3000 |
| `0x0007` | `max_angular_speed_mrad_s` | 1～10000 |
| `0x0008` | `max_acceleration_mm_s2` | 1～30000 |
| `0x0009` | `normal_deceleration_mm_s2` | 1～30000 |
| `0x000A` | `quick_stop_deceleration_mm_s2` | 1～30000 |
| `0x0010` | `ultrasonic_max_distance_mm` | 50～10000 |
| `0x0011` | `hard_stop_distance_mm` | 20～5000 |
| `0x0012` | `brake_delay_ms` | 1～2000 |
| `0x0013` | `safe_brake_deceleration_mm_s2` | 1～30000 |
| `0x0014` | `fixed_safety_margin_mm` | 0～5000 |
| `0x0015` | `warning_buffer_mm` | 0～5000 |
| `0x0016` | `recovery_hysteresis_mm` | 0～3000 |
| `0x0017` | `ultrasonic_timeout_ms` | 10～2000 |
| `0x0018` | `rotation_warning_distance_mm` | 20～5000 |
| `0x0019` | `rotation_stop_distance_mm` | 20～5000 |
| `0x001A` | `near_obstacle_max_angular_speed_mrad_s` | 1～10000 |

白名单只证明上位机预检查；下位机仍必须执行相同或更严格的类型、范围、停车状态、故障
条件和持久化检查。

### 7.3 base driver 默认值

来源：`src/washbot_base_driver/config/base_driver_protocol44.yaml`。

| 项目 | 默认值 |
|---|---|
| profile / transport | `4.4` / UDP |
| local / MCU | `192.168.10.2:20001` / `192.168.10.5:20001` |
| peer 检查 | IP=true，port=false |
| 发送频率 | 50 Hz |
| cmd timeout / valid | 100 ms / 100 ms |
| state hard timeout | 500 ms |
| startup/stopped/odom/ultrasonic 连续帧数 | 各 3 |
| 零速阈值 | 0.02 m/s、0.03 rad/s |
| 速度上限 | 1.0 m/s、0.6 rad/s |
| session / 初始 tx seq | 0（自动生成）/ 0 |
| maintenance response / backoff / attempts | 250 ms / 50 ms / 3 |
| 初始 transaction ID | 1 |
| state confirm / persist reboot / rearm | 1000 / 30000 / 5000 ms |
| ultrasonic timeout / valid frames | 300 ms / 3 |
| publish TF | false |
| base acceptance authorization | false |

### 7.4 运动链默认值

通用 `motion_chain_protocol44.yaml`：

- 链路：`/cmd_vel_nav|task|teleop → arbiter → smoother → collision monitor → motion_gate → /cmd_vel_final`；
- arbiter 30 Hz，三路输入 timeout 均 0.10 s，优先级 teleop > task > nav；
- smoother 限幅 ±0.30 m/s、±0.60 rad/s；
- motion gate 50 Hz，selected/collision timeout 0.25 s，base/link timeout 0.50 s；
- `blocking_status_mask=7421934`（`0x00713FEE`），允许 safety state 仅 `[0,1]`；
- boot/link/safety/external inhibit 均 fail-closed，解除后需要显式 rearm；
- `output_enabled=false`，授权 false。

base-only acceptance 配置更严格：±0.10 m/s、±0.20 rad/s；加速度 0.25/0.50，减速度
0.50/1.00；selected/collision timeout 0.20 s。配置文件本身仍把 gate 和授权设为 false，
只能由专用验收 launch 在所有门禁通过后同时 override。

## 八、构建、安装、启动和部署

### 8.1 环境与构建

当前上位机 `/home/sunrise/ros2_ws` 是可追溯 Git 仓库和 ASCII 路径，但共享 worktree
包含其他工程师改动。发布前应在独立 clean clone 或隔离构建目录从同一确认 HEAD 执行，
不要直接清理共享工作区。常规命令：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select washbot_msgs washbot_base_driver washbot_bringup \
  --cmake-clean-cache \
  --cmake-args \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

显式指定 `/usr/bin/python3` 是因为历史/本轮验证中 ROSIDL 曾误选 Conda Python，并因
缺少 NumPy 或 `em` 失败。构建成功时仅出现
`PYTHON_EXECUTABLE` 未被项目使用的 CMake 警告。不要在源码仓库中提交 `build/`、
`install/`、`log/`。

### 8.2 离线测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select washbot_base_driver washbot_bringup
colcon test-result --all --verbose
bash -n protocol44_step13_loopback.sh
bash -n protocol44_step21_control_mode_loopback.sh
bash -n protocol44_step22_compat_loopback.sh
```

localhost loopback 需要本机 UDP socket 权限、三个包已安装，并应保持零运动隔离：

```bash
./protocol44_step13_loopback.sh /absolute/path/to/install
./protocol44_step21_control_mode_loopback.sh /absolute/path/to/install
./protocol44_step22_compat_loopback.sh /absolute/path/to/install
```

### 8.3 安全启动入口

- `washbot_protocol44_bench.launch.py` 只允许 loopback，命令话题必须在
  `/protocol44/bench/` 下，不连接上游速度源，gate 输出必须关闭；
- `washbot_protocol44_joint_bench.launch.py` 要求 `hardware_authorized=true` 和
  `mechanical_isolation_confirmed=true`，隔离方式只能是 wheels raised、drive disabled
  或 mechanically disconnected，只启动 base、锁定 gate 和只读 recorder；
- `washbot_protocol44_maintenance_bench.launch.py` 额外要求现场监管、已知好快照、真实
  campaign/hardware/firmware/operator 标识；禁止自动维护写、软件电源控制、上游速度源
  和 gate 输出；
- `washbot_protocol44_base_acceptance.launch.py` 要求七项明确确认、真实 4.1～4.3 报告、
  双端 gate 授权，且禁止连接 navigation；它不创建命令发布者，唯一受控输入是
  `/protocol44/base_acceptance/teleop`。

不要通过直接修改常量或普通 launch 参数绕过拒绝。真实运行前先查看完整参数：

```bash
ros2 launch washbot_bringup washbot_protocol44_joint_bench.launch.py --show-args
ros2 launch washbot_bringup washbot_protocol44_maintenance_bench.launch.py --show-args
ros2 launch washbot_bringup washbot_protocol44_base_acceptance.launch.py --show-args
```

### 8.4 `debug.sh` 模式 35～39

HEAD 中的 `debug.sh` 默认 `ROS2_WS=/home/sunrise/ros2_ws`，但当前共享 worktree 中该文件
被其他工程师删除。本任务不得 restore；需要复跑时，应等待路径所有者完成变更，或在基于
当前 HEAD 的独立 clean clone 中显式指定工作空间：

```bash
cd /absolute/path/to/clean/protocol44/repo
env ROS2_WS="$PWD" bash debug.sh 35
```

| 模式 | 用途与限制 |
|---:|---|
| 35 | Protocol 4.4 前置签署只读检查 |
| 36 | 4.1 local 或获授权的真实零运动 joint bench |
| 37 | 4.2 local/review；入口拒绝 real |
| 38 | 4.3 local/review；入口拒绝 write、power、real |
| 39 | 4.4 local/review；入口拒绝真实 drive、bench、soak |

模式 35 必须对当前 Git HEAD/祖先关系和完整证据执行；当前共享 worktree 因 `debug.sh`
缺失没有复跑结果。不得通过恢复他人文件、篡改 checker、验收 JSON 或 content hash
伪造 PASS。

### 8.5 部署前最低条件

1. 在当前 Git 仓库再次确认远端、分支、HEAD、已解释的共享差异和下位机固件身份；
2. 从该基线在独立 clean clone 重新构建并全量测试，不复用共享工作区残留的 install；
3. 重跑模式 35，确认阶段 0 证据和当前 Git 祖先关系有效；
4. 依次完成并签署真实 4.1、真实运动 4.2、真实掉电/维护 4.3；
5. 再由专用 base-only launch 做 wheels-raised、低速干地、低速湿地的受监督 4.4；
6. 所有阶段均保留原始 JSON/pcap/log、内容哈希、硬件/固件/软件身份和人工签署；
7. 在 base-only 通过之前保持 `FINAL_MOTION_CHAIN_READY=false`、Nav2 关闭和 gate 默认锁定。

## 九、测试与验收方法

### 9.1 分层原则

| 层级 | 能证明什么 | 不能证明什么 |
|---|---|---|
| 静态/单元测试 | 编解码、状态机、边界、launch 拒绝逻辑 | 真实网络、固件、执行器和传感器 |
| localhost fake | UDP 闭环、重试、重启、错误注入的上位机行为 | 下位机真实实现、Flash、电源、刹车 |
| joint bench 零运动 | 真实上下位机链路与状态流 | 地面运动性能、距离/角度标定 |
| maintenance bench | 真实读写、故障和掉电持久化 | 运动链与 Nav2 |
| base-only 低速 | 最终受控速度链与真实底盘 | Nav2/自动任务的整体安全 |

验收报告的 `result=PASS` 必须和 `real_hardware`、`real_motion`、`real_power_cycle` 等范围
字段一起读，不能只看 PASS 字符串。

### 9.2 真机步骤要求摘要

- 4.1：真实硬件零运动 joint bench；记录 session 建立、boot 改变、状态频率、错误帧不续租、
  STOP 和硬超时恢复；轮子必须架空或驱动机械断开；
- 4.2：真实运动/标定；`real_motion=true`，记录 1 m/360°、左右轮方向比例、正常减速和
  quick stop，受监督且物理急停在手；
- 4.3：真实维护；`real_power_cycle=true`，先保存已知好配置，逐项读写与 readback，真实
  掉电验证 Flash，注入可控故障并验证 CLEAR_FAULT，不得自动批量写；
- 4.4：只连接 base-only 低速链，依次 wheels raised → low speed dry → low speed wet；验证
  上游超时、collision、link/safety inhibit、rearm、旧命令不恢复和最终 stop；仍禁止 Nav2。

## 十、现有证据与本轮实际验证

### 10.1 历史/随快照证据

`acceptance/protocol44/prerequisite_latest.json`：

- stage 0.1/0.2/0.3 均为 PASS，stage 0 release 为 GO；
- scope 仅开放离线 4.4 开发和 fake/零运动测试，`protocol44_real_motion=false`；
- 历史上位机基线为 `protocol4.3A` / `90456798...`，且 worktree dirty；
- 下位机使用外部分配身份，`protocol_exposed_build_id=NOT_EXPOSED_BY_CURRENT_PROTOCOL`、
  `binary_sha256=NOT_AVAILABLE`；
- 物理序列号、载荷和地面条件没有在源证据记录。

`acceptance/protocol44/protocol44_step31_acceptance.json`：

- `PASS`，26/26 fake scenarios；
- `real_hardware=false`、`real_motion=false`、`dirty=true`；
- deployment locks 保持 false。

本地步骤报告：

| 文件 | 记录结果 | 必须同时保留的范围限定 |
|---|---|---|
| `acceptance/protocol44/protocol44_step41_local_20260817_142900.json` | PASS | joint bench `NOT_TESTED` |
| `acceptance/protocol44/protocol44_step42_local_20260817_160741.json` | PASS | real calibration `NOT_TESTED`，parameters `NOT_MEASURED` |
| `acceptance/protocol44/protocol44_step43_local_20260817_163815.json` | PASS | fake Flash，无真实掉电/真实维护写 |
| `acceptance/protocol44/protocol44_step43_local_20260817_164956.json` | PASS | fake Flash，无真实故障注入/清除 |
| `acceptance/protocol44/protocol44_step44_local_20260817_180242.json` | PASS | base link accepted=false，P4.4-BASE ready=false，真机/soak 未测试 |

四份 `docs/protocol44_step4*_review_template.json` 仍为 `NOT_TESTED` / `NOT_SIGNED`；模板不是
验收证据。

### 10.2 2026-08-17 本轮构建与测试

为规避中文路径对 ROSIDL 生成器的影响，本轮只在临时 ASCII 工作区副本
`/tmp/protocol44_handover_verify.5cnFNb` 构建，没有编辑当前工作区的生成目录。

构建命令：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select washbot_msgs washbot_base_driver washbot_bringup \
  --cmake-clean-cache \
  --cmake-args \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DPython3_EXECUTABLE=/usr/bin/python3
```

结果：`3 packages finished`。

测试命令：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select washbot_base_driver washbot_bringup
colcon test-result --all --verbose
```

最终结果：`391 tests, 0 errors, 0 failures, 1 skipped`。

第一次临时副本测试因未复制 `debug.sh` 和 `docs/` 导致 fixture 缺失；补齐同一源码快照后
全量重跑通过。该初次失败属于核验环境不完整，不写成实现失败，也不隐去最终命令是在补齐
副本后执行。

三个 shell 脚本均通过 `bash -n`。随后在允许本地 socket 的环境中执行零运动 loopback：

| 脚本 | 结果 | 关键观察 | 本轮日志目录 |
|---|---|---|---|
| `protocol44_step13_loopback.sh` | PASS | READY 2 次；boot 1→2；watchdogs=0；pose/velocity 全零 | `/tmp/protocol44_step13_loopback.YeSvfU` |
| `protocol44_step21_control_mode_loopback.sh` | PASS | STOP/QUICK_STOP/DISABLE/VELOCITY unlock 流程；未发实际 VELOCITY；全零 | `/tmp/protocol44_step21_control_mode.StT1cp` |
| `protocol44_step22_compat_loopback.sh` | PASS | persist/readback/reboot/source=FLASH；维护期拒绝 mode/Twist；全零 | `/tmp/protocol44_step22_compat.yoCVlW` |

以上日志位于临时目录，不能代替应纳入正式 acceptance 的封存证据；也不能代表真机通过。

### 10.3 哈希核验

以下独立清单在 2026-08-17 对对应快照执行 `sha256sum -c` 均 PASS，并于 2026-08-19
在当前上位机工作空间再次逐项复核通过：

```text
acceptance/protocol44/protocol44_step31_SHA256SUMS
acceptance/protocol44/protocol44_step41_local_20260817_142900_SHA256SUMS
acceptance/protocol44/protocol44_step42_local_20260817_160741_SHA256SUMS
acceptance/protocol44/protocol44_step43_local_20260817_163815_SHA256SUMS
acceptance/protocol44/protocol44_step43_local_20260817_164956_SHA256SUMS
acceptance/protocol44/protocol44_step44_local_20260817_180242_SHA256SUMS
```

清单中的相对路径以 `acceptance/protocol44/` 为基准，复核时应先进入该目录：

```bash
cd /home/sunrise/ros2_ws/acceptance/protocol44
sha256sum -c protocol44_step31_SHA256SUMS
sha256sum -c protocol44_step41_local_20260817_142900_SHA256SUMS
sha256sum -c protocol44_step42_local_20260817_160741_SHA256SUMS
sha256sum -c protocol44_step43_local_20260817_163815_SHA256SUMS
sha256sum -c protocol44_step43_local_20260817_164956_SHA256SUMS
sha256sum -c protocol44_step44_local_20260817_180242_SHA256SUMS
```

step31/41/42/43/44 JSON 中带 `content_sha256` 的报告也已按 checker 的“移除该字段、键排序、
紧凑 JSON”规则独立重算一致。

总体清单 `acceptance/protocol44/SHA256SUMS` 在当前上位机工作空间仍为 FAIL：
`debug.sh` 因共享工作区中既有他人删除而无法读取，另有 2 个现存文件与清单不匹配：

| 文件 | 2026-08-19 当前状态/实际 SHA-256 |
|---|---|
| `src/washbot_base_driver/CMakeLists.txt` | `9ad93f036b383e84b70542b7c9577c234bfd4c59ae1a625bd4315a47634ea5c6` |
| `debug.sh` | `MISSING_IN_WORKTREE_PREEXISTING_DELETION` |
| `src/washbot_base_driver/config/base_driver.yaml` | `b99a4d397b413b93083e2b6b38185be5b86934eac216aff172c8af47260caefc` |

因此总体前置证据集合不是当前目录的完整、不可变封存。不得通过直接改总清单掩盖来源或
缺失文件；应先在确认的 Git 基线判断哪些变化是有效 4.4 内容，再重新生成有来源说明的
封存清单。

### 10.4 2026-08-18～19 上位机增量接入与最小验证

本轮实施基线为上位机 `/home/sunrise/ros2_ws`，分支
`fix/protocol44-post-merge-regressions-20260818`，最终 HEAD
`f031bc86ae9c7582372957da14f79e101b9b2510`。整个过程只处理已确认的 Protocol 4.4
增量差异，没有清理、stash、restore 或覆盖共享工作区中其他工程师的修改。

| 步骤 | 结果 | 代码提交/结论 |
|---|---|---|
| 6.1 | PASS | 已签线协议合同无新增差异，三个目标文件无需修改 |
| 6.2 | PASS | `2c6235b`：严格拒绝未知 type、非法 CMD session/validity 和不合法维护 payload |
| 6.3 | PASS | 现有 behavior profile、分 type TX/RX 序号、上下文重置和维护重试满足要求，无新增提交 |
| 6.4 | PASS | `7ba1a11`：拒绝零 boot、错误 session 等无效重臂证据，并验证重启恢复 |
| 6.5 | PASS | `de243e0`：控制 override 确认证据按当前 session 重新获取，收紧 Twist/CMD 发送边界 |
| 6.6 | PASS | `f031bc8`：严格维护报告校验、ACK→PARAM_REPORT 顺序和坏帧 RX 序号防污染 |
| 6.7 | PASS | BASE/ULTRA validator、跨帧一致性、ROS 状态映射和 diagnostics 满足合同，无新增提交 |
| 6.8 | PASS | 节点接线、协议库/CMake、ROS 接口、4.4 配置、默认 4.2 回滚和 motion gate 配置齐全，无新增提交 |

步骤 6.8 的远端隔离构建曾在编译 `base_driver_node` 时因上位机 SSH/系统中断而停止，
该目录没有形成最终 PASS。随后使用五个关键文件 SHA-256 与当前上位机记录逐项一致的
验证机隔离副本 `/tmp/protocol44_step68_local.0EFPYz/repo` 完成软件闭环：

| 项目 | 2026-08-19 结果 |
|---|---|
| 关键文件身份 | `protocol4.hpp=8dcf41d2...89316`、`protocol4.cpp=3cda4b77...0b9d36`、`base_driver_node.cpp=e30f9f8c...15f70c1`、`test_protocol4.cpp=066d6347...c63082`、`test_protocol44_session.cpp=1106fcf4...8a3ef`，与当前上位机逐项一致 |
| 静态 diff | 步骤 7.1 目标范围 `git diff --check` 无输出；隔离副本差异仅为 11 个预期 `washbot_base_driver` 协议/CMake/测试文件 |
| 最小构建 | `washbot_msgs`、`washbot_base_driver` 构建通过；`washbot_protocol4`、`base_driver_node` 和三项 C++ 测试 clean-first 重编译通过 |
| 6.8 接线合同 | `test_protocol4`、`test_protocol44_session`、`test_protocol44_control_mode`、`test_protocol44_launch_config` 为 4/4 通过；motion gate/node/base acceptance/bench 相关 55 项静态测试通过 |
| 第 7 章直接相关协议测试 | `test_protocol4`、`test_protocol44_session`、`test_protocol44_control_mode`、`test_protocol44_maintenance`、`test_protocol44_fake_mcu` 为 5/5 CTest 通过，底层共 99 项用例通过 |
| 第 7 章定向安全用例 | hard timeout 新鲜重臂、状态丢失清旧命令、显式解锁需新命令、DISABLE 前 QUICK_STOP/实际零速、未 READY 保持 STOP 等 6/6 通过 |
| localhost/fake MCU | `protocol44_step13_loopback.sh` 为 `RESULT=PASS`、`READY_TRANSITIONS=2`；模拟 boot 1→2 后重新 STOP-first 进入 READY |
| 回环最终统计 | `rx_total=350`、`valid_frames=350`、`valid_cmd=350`；CRC/长度/version/unknown/session/duplicate/old/jump、watchdog、hard timeout 均为 0；最终 `mode=STOP`、pose/velocity 全零，未出现 VELOCITY |
| 安装边界 | 当前上位机保留 `protocol42_odom_calibrate.py` 及其 CMake 安装声明；验证机重建副本不含该上位机特有脚本，因此不把该副本的完整 install 记为通过 |
| 部署锁 | `base_driver_protocol44.yaml` 的 base authorization=false，`motion_chain_protocol44.yaml` 的 output/authorization 两锁=false，默认 `base_driver.yaml` 仍为 Protocol 4.2 |
| 硬件边界 | 未连接真实下位机或底盘，未启动 Nav2，未向真实 `/cmd_vel_final` 输出，未执行实际运动测试 |

第 7 章五项基本安全行为均有对应通过用例或节点 fail-closed 门控证据：session 未 READY
拒绝新 Twist；boot/link/hard-timeout/safety 异常清旧命令并保持 STOP；维护期间拒绝 Twist
且发送循环强制 STOP；DISABLE 前未确认实际停稳先 QUICK_STOP；恢复后必须接收新命令，
不能恢复旧速度。以上结论只证明当前上位机代码身份一致的离线/localhost 软件行为，不
扩大为当前共享工作区完整安装、真实下位机、真实底盘或产品 READY。

### 10.5 2026-08-19 目标分支隔离集成与推送

本轮在 `git fetch origin` 后记录 `origin/protocol4.4=22edc9424078a0bd75ae79968964e3efa60800f1`，
从该提交创建独立 worktree，未在 dirty 共享工作区切换分支。按依赖顺序精确移植了
`74f4e20` 中唯一属于 Protocol 4.4 的 step42 测试文件，以及 `2c6235b`、`7ba1a11`、
`de243e0`、`f031bc8` 四个完整协议修复补丁；另将共享工作区中经核实的本交接文档
单文件补丁转入。`74f4e20` 中三个目标分支不存在的 4.3A bringup 文件和记录旧基线的
`7448e1d` 哈希快照未集成，其他工程师删除/未跟踪内容也全部保留原状。

隔离构建完成 5 个包；`washbot_base_driver` 6/6 相关 CTest 通过，共 103 个底层用例；
step42 bringup 聚焦测试 4/4 通过，以隔离安装树复跑 bringup 全包为 156 passed、1 skipped、
0 failures。localhost fake MCU 零运动回环为 `RESULT=PASS`、
`READY_TRANSITIONS=2`，最终 `mode=STOP`、pose/velocity 全零，未出现 VELOCITY。推送使用普通
`git push origin HEAD:refs/heads/protocol4.4`，代码与原文档集成后的首轮远端节点为
`c44fbd0a744e2e56728da5c0f6139702d8325e0c`，`git ls-remote` 与当时集成 HEAD 一致；本节状态
同步提交仅在该节点之后更新本文。

## 十一、当前工作区与 Git 状态

### 11.1 指定目录

对当前上位机 `/home/sunrise/ros2_ws` 执行以下只读命令：

```bash
git rev-parse --show-toplevel
git status --short --branch
git log -5 --oneline --decorate
git remote -v
```

2026-08-19 核查结果：

- Git root：`/home/sunrise/ros2_ws`；
- branch：`fix/protocol44-post-merge-regressions-20260818`；
- HEAD：`f031bc86ae9c7582372957da14f79e101b9b2510`；
- origin：`git@github.com:Aatrox114/washbot_ros2.git`；
- 当前共享修复分支没有 upstream；本次集成开始前 `origin/protocol4.4` 指向 `22edc9424078a0bd75ae79968964e3efa60800f1`，随后已普通快进推送；
- 当前工作区 dirty，包含其他工程师的删除和未跟踪 mapping 内容；本轮没有清理或处理；
- 本文修改前 `Protocol4.4开发交接文档.md` 无 worktree/index diff；本轮只更新本文，不修改
  Protocol 4.4 源码、配置、测试或共享生成目录。

当前 HEAD 的直接提交链为 `2c6235b` → `7ba1a11` → `de243e0` → `f031bc8`，分别对应
严格帧解析、session 重臂证据、控制模式 session 绑定和维护响应顺序修复。步骤 6.1、6.3、
6.7、6.8 因现有实现满足要求而没有空提交。

### 11.2 共享工作区中的生成物和其他工程师改动

当前共享工作区存在以下与本文更新无关的状态，本轮全部保留：

- `debug.sh` 及多个 bringup/mapping/decision/description 文件处于删除状态；
- `src/washbot_mapping/` 和 `docs/wash_task_pipeline_progress_20260818.md` 为未跟踪内容；
- `src/washbot_bringup/package.xml`、`setup.py` 是步骤 6.8 范围内可见的既有他人删除，本轮
  没有 restore、stash、clean 或覆盖；
- 顶层 `build/`、`install/`、`log/` 及任何缓存/生成物均未修改，也不作为本轮 PASS 证据。

`src/washbot_msgs`、`src/washbot_base_driver`、motion gate 两个 Python 文件、
`motion_chain_protocol44.yaml` 和两份 wire addendum 在本文修改前均无未提交差异。任何后续
提交都必须只选择明确属于对应任务的路径，禁止对共享工作区执行 `git add .`、
`git restore .`、`git reset --hard` 或 `git clean`。

### 11.3 文档引用现状

`src/washbot_base_driver/README.md` 引用的以下路径在当前上位机均存在：

```text
docs/protocol_4_1_to_4_2_upgrade.md
docs/protocol43b_status_20260731.md
docs/protocol43b_acceptance_template.json
```

2026-08-17 非 Git 快照中的缺失引用在当前上位机仓库已不存在，因此不再作为当前阻塞项。
但 `debug.sh` 当前被其他工程师删除，依赖模式 35～39 的命令在该共享 worktree 中不能直接
执行；应等待路径所有者完成变更或在独立 clean clone 中验证，不能擅自 restore。

## 十二、已知限制、风险与待确认事项

1. **共享工作区与 upstream 风险**：当前 Git root、branch、HEAD、origin 和本次推送目标已确认，
   但共享修复分支没有 upstream，且 worktree 含大量其他工程师未提交删除/新增；PR 流程和
   代码审核负责人仍待确认。
2. **下位机固件待确认**：历史前置证据没有协议暴露 build ID，也没有 binary SHA-256；
   真实联调前必须冻结并记录可唯一追溯的固件身份。
3. **真机 4.1～4.4 待执行**：当前 review templates 均未签署；不得把 local JSON 的 PASS
   升格为真实验收。
4. **总体证据清单不完整**：总 SHA256SUMS 当前有 1 个缺失文件和 2 个漂移文件；独立步骤
   清单虽再次通过，但不能替代与当前 HEAD 对齐的完整封存。
5. **250/300 ms 语义待确认**：配置 `ultrasonic_timeout_ms=300`，而 BASE/ULTRASONIC
   coherence 的 recent 窗口在实现中固定为 250 ms。需由协议/安全负责人确认是有意采用
   更严格窗口，还是配置和实现需要统一；确认前不放宽任一值。
6. **双份附录漂移风险**：顶层与 `docs/` 的 wire addendum 当前逐字一致，但双副本长期
   可能分叉；需要确认唯一权威文件和同步机制。
7. **debug 入口暂不可用**：根目录 `debug.sh` 当前是其他工程师的删除状态；模式 35～39
   不能在该共享 worktree 直接复跑，且本任务无权恢复该文件。
8. **Python 环境风险**：验证环境曾由 Conda Python 3.13 误选并缺少 `em`；ROS 构建应使用
   ASCII Git 工作空间并显式固定 `/usr/bin/python3`。
9. **隔离验证安装边界**：2026-08-19 验证副本缺少上位机特有的
   `protocol42_odom_calibrate.py`，因此当前结论不包含该副本的完整 install PASS；上位机源码
   和 CMake 安装声明已静态确认保留。
10. **生成物污染风险**：当前上位机已有 build/install/log 和共享开发痕迹；后续提交必须按
    精确路径审查，不能全量 `git add .`。
11. **真实物理条件待记录**：历史证据未记录物理序列号、载荷和地面条件；真实验收必须
    写入报告，不能继续只靠 IP 地址识别机器人。
12. **部署状态待确认**：没有证据证明 Protocol 4.4 下位机固件已部署到目标机器人；本文
    只确认上位机快照和随附历史证据，不作猜测。

## 十三、故障排查与安全回退

### 13.1 构建/测试故障

- ROSIDL 报 NumPy 或 Python 解释器错误：确认 ROS 2 Humble 已 source，清 CMake cache，
  显式传 `-DPython3_EXECUTABLE=/usr/bin/python3`；不要向 Conda 环境临时安装包后把该环境
  当作可复现基线；
- 测试报告缺 `debug.sh`、`docs/` 或 acceptance fixture：确认测试的是完整源码快照，不要
  删除断言或改相对路径规避；
- 当前共享工作区 `install` 不能证明本 HEAD 完整通过：在独立 clone/隔离构建目录从确认
  源码重建受影响包，不复用中断的步骤 6.8 远端隔离构建；
- 中文路径或 Conda 解释器导致生成问题：在 ASCII 路径使用 `/usr/bin/python3`；临时副本
  只用于同源验证，不能成为部署基线。

### 13.2 链路/session 故障

- READY 不出现：依次检查合法帧、peer IP、STOP 的 session/seq 回显、实际轮速、BASE 与
  ULTRASONIC 新鲜度和连续健康帧数；
- boot ID 改变或链路硬超时：保持 gate 关闭，不恢复旧命令；按固定 STOP 恢复顺序，最后
  显式 rearm 并发送新命令；
- watchdog 意外延长：确认 CRC 错误、旧包、重复包、错误 session 和错误长度没有刷新 lease；
- mode 服务 accepted 但不 completed：检查 observed mode、mode echo 和实际零速，不要只重试
  服务调用掩盖下位机未执行。

### 13.3 维护故障

- timeout/retry：同一次操作必须复用完全相同的 seq、transaction ID 和请求字节；
- NACK BUSY_RETRYABLE：可同事务退避重试；REJECTED 应修正条件后使用新事务；
- persist ACK 后重启值不一致：立即判失败，保持 STOP/禁用运动，使用已知好快照人工恢复；
- 参数版本异常递增：检查重复执行、写相同值和 Flash 提交逻辑，停止进一步批量写；
- CLEAR_FAULT 后状态位仍在：保持故障锁，不以 ACK 代替新鲜 BASE_STATE 确认；
- 任何维护异常都不得用启用 VELOCITY、绕过急停或关闭 safety check 的方式排障。

### 13.4 运动/超声故障

- BASE 与 ULTRASONIC 持续矛盾、状态陈旧、active fault、stop 或 hard-stop：保持零输出和
  safety lock，先记录原始帧/pcap，再检查传感器、时间戳和下位机状态组合；
- 障碍解除后仍不动：这是 fail-closed 设计；确认状态稳定、rearm 成功且收到新命令；
- 出现非预期运动：立即物理急停/切断驱动使能，停止所有速度发布者并保全日志；不要先
  尝试在线改参数；
- 真机回退优先回到 STOP 或 DISABLE、gate 输出关闭、上游速度源断开。软件回退到历史版本
  必须另行确认 Git/固件兼容基线，禁止直接 reset、覆盖或强推历史。

## 十四、后续维护顺序与明确禁止事项

### 14.1 建议顺序

1. 保持当前 branch/HEAD 可追溯，先协调共享 worktree 中其他工程师的删除和未跟踪路径；
2. 协调共享修复分支的 upstream、PR 目标和审核负责人，后续集成仍不得带入其他工程师改动；
3. 如继续修改 Protocol 4.4，按受影响范围在独立 clone 重跑最小构建、相关测试和至少一次
   localhost/fake MCU 零运动回环，并记录精确源码哈希；
4. 修复或正式解释总体 SHA256SUMS 的 1 个缺失/2 个漂移文件和 250/300 ms 语义差异；
5. 待 `debug.sh` 路径所有者完成变更后，在 clean clone 重跑模式 35，禁止擅自恢复共享文件；
6. 推送并审核后再按 4.1 → 4.2 → 4.3 → 4.4 顺序获取真实签署证据；
7. base-only 低速 PASS 后仍单独评审最终运动链和 Nav2，不自动把 gate 默认值改为 true。

### 14.2 禁止事项

- 不得把 wire `version` 改为 `0x44`；
- 不得让非法/重复/旧帧刷新命令 lease；
- 不得在 boot/session/硬超时恢复后自动恢复旧 Twist；
- 不得把 ACK 当作 SET persist 或 CLEAR_FAULT 的最终成功；
- 不得在维护事务中同时切控制模式或接受 Twist；
- 不得删除/放宽 launch 的授权、机械隔离、监管、急停、前置报告和 Nav2 禁止门禁；
- 不得把 local/fake PASS、review template 或历史 dirty 基线描述为当前真机 PASS；
- 不得在未审查时上传 build/install/log、cache、pyc、bak、凭据、密钥、令牌或个人数据；
- 不得为得到 PASS 而改 checker、验收 JSON、content hash 或总清单；
- 不得清理、回退、覆盖用户现有修改，不得改写历史或强制推送；
- 未经额外授权不得合并其他分支、创建 PR、标签或 Release。

## 十五、接手检查清单

### 文档与协议

- [ ] 已完整阅读本文和 `docs/protocol4_4_wire_addendum.md`
- [ ] 已确认 wire version 是 `0x01`，维护 type/长度/golden vectors 无单边改动
- [ ] 已确认顶层与 docs 附录是否仍一致，并确定唯一权威副本
- [ ] 已把所有未执行测试保留为 `NOT TESTED`

### Git 与工作区

- [x] 已确认真实 Git root、branch、HEAD、remote URL 和基线来源
- [x] 已逐项查看 tracked、untracked、staged 差异，不使用 `git add .` 盲目暂存
- [x] 已确认本地/远端 `protocol4.4` 及推送前后提交号
- [x] 已排除 build/install/log、cache、pyc、bak、临时文件和敏感信息
- [x] 已解释总 SHA256SUMS 的当前缺失/漂移，并确认 README 三个引用在上位机存在

### 构建与离线验证

- [x] 当前 HEAD 五个关键文件与验证副本 SHA-256 逐项一致
- [x] 受影响两包和协议/节点目标完成最小构建及 clean-first 重编译
- [x] 5/5 直接相关协议 CTest、99 项底层用例和 6/6 定向安全用例通过
- [x] step13 localhost/fake MCU 零运动回环通过，最终 STOP、pose/velocity 全零
- [ ] 使用 ROS 2 Humble、ASCII 工作空间和 `/usr/bin/python3` 重新构建三包
- [ ] `colcon test-result --all --verbose` 无 error/failure
- [ ] 三个 loopback 在 localhost、fake MCU、零运动条件下通过
- [ ] 独立步骤清单和 JSON `content_sha256` 重算一致
- [ ] 模式 35 对当前 Git 基线通过，而非通过篡改证据绕过

### 真机 4.1～4.3

- [ ] 已记录硬件 ID、下位机固件唯一身份、软件 SHA、操作者、载荷和场地
- [ ] 轮子架空/驱动断开、现场监管和物理急停均已确认
- [ ] 真实 4.1 joint bench 报告 PASS 并封存原始日志/pcap
- [ ] 真实 4.2 报告包含 `real_motion=true` 和标定/制动证据
- [ ] 真实 4.3 报告包含 `real_power_cycle=true`、真实 Flash readback 和故障验证
- [ ] 每次 SET 前已保存已知好配置，维护写不是自动批量执行

### base-only 与后续部署

- [ ] 七项 base acceptance 确认全部由有权限人员明确给出
- [ ] gate 双端授权仅在专用 launch 内生效，受控输入固定为 acceptance teleop
- [ ] wheels-raised、low-speed dry、low-speed wet 按顺序完成并签署
- [ ] 已验证所有 inhibit、超时、boot、rearm 和旧命令不恢复
- [ ] `FINAL_MOTION_CHAIN_READY` 与 Nav2 在专项验收前保持 false
- [ ] 测试结束后恢复 STOP/DISABLE、gate 关闭、上游速度源断开并保全证据

## 十六、本文核验来源

本文技术结论主要由以下可核验资料交叉确认：

- 当前源码：`src/washbot_base_driver/`、`src/washbot_msgs/`、`src/washbot_bringup/`；
- 当前配置和 launch：`base_driver_protocol44.yaml`、`motion_chain_protocol44.yaml`、
  `protocol44_base_acceptance.yaml` 以及四个 Protocol 4.4 专用 launch；
- 正式协议与 golden vectors：`docs/protocol4_4_wire_addendum.md`、
  `src/washbot_base_driver/test/data/protocol44_golden_frames.yaml`；
- 测试、checker、recorder、fake MCU 和三个 loopback 脚本；
- `acceptance/protocol44/` 内的 prerequisite、step31、step41～44 JSON、pcap 和独立哈希清单；
- 2026-08-17 本轮临时 ASCII 副本构建、391 项测试、脚本语法检查和三个 localhost
  fake 零运动 loopback；
- 2026-08-18～19 上位机步骤 6.1～6.8 的代码审计、四个独立增量修复提交和目标路径状态；
- 2026-08-19 五个关键文件同哈希隔离副本的最小构建、4/4 接线 CTest、55 项 bringup
  静态合同、5/5 直接相关协议 CTest、99 项底层用例、6/6 定向安全用例和 step13 零运动回环；
- 对当前上位机执行的只读 Git 检查、文件清单检查、SHA-256 清单与 content hash 重算；
- Protocol 4.3 交接文档仅用于标题层级、完成度矩阵、证据表达和交接详细程度。

若后续源码、配置、下位机固件、线协议附录、golden vectors 或安全门发生变化，应更新本文
日期、重新执行相应层级验证，并同时保留旧证据作为历史记录，不用新结论覆盖旧失败事实。
