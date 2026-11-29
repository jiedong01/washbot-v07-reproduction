# WashBot Protocol 6.0 — B 范围固件交接规范

> **历史规范，已废弃用于正式运行。** 本文记录 B 范围的连续绝对航向 P6（wire `0x01`，`HEADING_MOTION 0x62`），仅作为历史交接和隔离仿真/测试资料。
> 当前正式入口使用相对动作 P6 RC1（wire `0x06`）。参见 [RC1 开发说明](../src/washbot_base_driver/docs/protocol6_rc1_developer.md)及 [RC1 owner](../src/washbot_base_driver/docs/p6_owner_rc1.md)。

状态：2026-11-04，上位机实现 + 独立 MCU 模拟端；**STM32 未修改、未烧录，真实运动待固件接入**。
基线：现场 `9c9c639dc7ecb9dbf30fe705f4f27209384a9b05`，`docs/protocol5.md`（现场正式规范，对照提供的 `protocol5(1).md` 链接）和现用 `base_driver_node`。P5 历史规范保留。

## 1. 范围与身份

仅改变运动契约，以及直接依赖的协议身份、参考零点、航向状态回显和自动建图运动准入。
相机、IMU、超声、喷头、MODE_COMMAND、SYSTEM_STATE、维护事务的 P5 类型、长度、字段、符号、序号、ACK、CRC 和故障语义不变。实际双工位模式完全不调用喷头接口。

P6 仍使用 `AA 55 01` 信封，**产品 profile 与信封 version 不同**。
DEVICE_INFO (`0x05`,15 B) 的 `profile_major=6, minor=0`，原五字节固件/硬件字段不变；新增 capability bits：

| bit | 含义 | 必需 |
|---|---|---|
| 5 / 0x20 | 绝对连续航向闭环 + 硬角速度上限 | 是 |
| 6 / 0x40 | boot/session/epoch 绑定的 HOME 零点 | 是 |
| 7 / 0x80 | AUTO_MAPPING + ACK + RUNNING 可运动 | 是 |

保留 P5 原 capability bits0~4。双工位采用 full_product，基础 mask=11，加 P6 mask=224，合计235/0xEB。具体固件版本仍必须匹配驱动配置（交接模拟版本0.0.1）。P6 驱动明确拒绝 profile5、缺少任一新增能力、过期身份、对端地址/端口不符。P5 驱动原样拒绝 profile6。

**P6 禁止发送或接受 `0x01 CMD_VEL`。不允许将旧 `wz` 字段解释为航向。不允许 P5 降级。**
上位机共用 P5 的解码器、惯性桥、里程计校验、会话、安全状态机；只在内部兼容视图中投影 profile=5。公开 DEVICE_INFO 和 `/base/p6_status` 必须反映 profile=6。这不是 wire 协商或 P5 运动通道。

## 2. 通用字节规则

| 绝对 offset | 类型 | 内容 |
|---|---|---|
| 0,1 | uint8,uint8 | AA,55 |
| 2 | uint8 | 信封 version=01 |
| 3 | uint8 | type |
| 4 | uint16 LE | 每 type 独立 seq |
| 6 | uint16 LE | payload 字节数 N，N<=64 |
| 8 | N bytes | payload |
| 8+N | uint16 LE | CRC16-MODBUS |

总长 N+10，UDP 每包一帧，不接受尾随字节。有符号数均为二进制补码、小端。
CRC 初值FFFF，反射多项式A001，无最终异或；覆盖 AA 起至 payload 末尾，不含CRC，低字节先发。
新 seq 判断 `0 < uint16(new-old) < 32768`，跨FFFF→0000合法。重复或旧 seq 不刷新运动有效期；乱序包拒绝。boot/session 变化重置接收序列上下文。超过半序列空间的掉线重新建会话，不猜测旧目标有效性。

## 3. HOME_ZERO (`0x61`, Host→MCU,9 B)

| payload offset | 类型 | 内容 |
|---|---|---|
| 0 | uint16 | 当前 session，非0 |
| 2 | uint16 | 已识别的 boot_id，非0 |
| 4 | uint32 | 本轮 epoch，非0随机/单调 nonce |
| 8 | uint8 | operation=1，绑定当前位置航向为0 |

只在显式 STOP 已回显且实际线速<=10 mm/s、角速<=15 mrad/s、连续至少3反馈周期时接受。MCU 保存当前**连续底盘 yaw**为零点，不重置里程计位置或 IMU 原始 yaw。正方向为逆时针，单位弧度。
相同 session/boot/epoch 的重传必须幂等，不能再次清零；同轮不重新绑定零点。上位机只在操作者 START 后请求，并等待 HEADING_STATE 中匹配 boot/session/epoch 和 zero_valid。

HOME 的平面位置和最初朝向由上位机实际里程计位姿记录，并绑定 RTAB keyframe；返航每次解析当前地图中的 HOME。MCU 航向参考使用本地连续 yaw，不使用会回环跳变的 map yaw。

## 4. HEADING_MOTION (`0x62`, Host→MCU,20 B)

| payload offset | 类型 | 单位/范围 | 内容 |
|---|---|---|---|
| 0 | uint16 | 1..65535 | session |
| 2 | uint16 | 1..65535，STOP可0 | boot_id |
| 4 | uint32 | 非0，STOP可0 | HOME epoch |
| 8 | int16 | mm/s，-1000..1000 | 目标线速度，负值倒车 |
| 10 | int32 | mrad，±100000000 | 本地连续绝对目标航向 |
| 14 | uint16 | ms，50..300 | 有效期，默认100 |
| 16 | uint16 | mrad/s，0..600 | MCU 航向闭环的硬角速度上限 |
| 18 | uint8 | 0..3 | 0 STOP，1 TRACK，2 QUICK_STOP，3 DISABLE |
| 19 | uint8 | bit0有效，bit1自主，bit2主动制动，其余0 | flags |

STOP/QUICK_STOP/DISABLE 的 v 与 rate_limit 必须0，立即撤销航向控制、清除旧目标、制动/禁用，不再向旧航向旋转。它们允许 epoch=0，用于建立安全会话；仍须满足源端点、session和更新seq规则。字段 heading 在 STOP 下忽略。
TRACK 必须满足全部身份、零点、mode、底盘/超声/惯性/通信安全门；硬角速度限制与下位机障碍/急停限制取更保守值。rate_limit=0 意味着禁止旋转。

**`v=0` + 航向误差可原地转动，永远不是停车证明。** 重复绝对目标只跟踪同一个角度，不能累加。连续目标如0→1571→3142→4712→6363实现完整一圈；单独发6283并不代替实测转足一圈的验收。

## 5. HEADING_STATE (`0x63`, MCU→Host,28 B,50Hz)

| payload offset | 类型 | 内容 |
|---|---|---|
| 0 | uint16 | boot_id |
| 2 | uint16 | session_id_echo |
| 4 | uint32 | epoch_echo，未绑定0 |
| 8 | uint32 | MCU stamp_ms，沿用P5时间基准 |
| 12 | int32 | 当前目标 heading_mrad |
| 16 | int32 | 实测连续 local_yaw_mrad |
| 20 | uint16 | motion cmd_seq_echo |
| 22 | uint16 | cmd_age_ms |
| 24 | uint8 | tracking_active=0/1 |
| 25 | uint8 | zero_valid=0/1 |
| 26 | uint16 | 保留0，非0拒绝 |

继续发送 P5 BASE_STATE (`0x02`,64 B)、SYSTEM_STATE、ULTRASONIC_STATE、IMU_STATE。
BASE_STATE 的 yaw、vx_actual、wz_actual、轮速、ticks仍是实测反馈；其 wz_command 槽位在 P6 固定0（保留），不得塞入目标角。目标角只放0x63。base cmd_seq_echo 回显0x62序号，control_mode=1表示TRACK，其他值语义不变。
0x63与0x02必须属于同boot/session、同MCU时基，采样偏差<=50ms。停车要求两者新鲜、tracking_active=0、显式停车control_mode，以及实际双轮/底盘线角速连续满足阈值。不能只看控制字段。

## 6. 模式运动许可

| RobotMode | state | TRACK许可 |
|---|---|---|
| IDLE0 | 任意 | 否 |
| MANUAL_MAPPING1 | ACK+RUNNING | 人工flags |
| MANUAL_NAVIGATION2 | ACK+RUNNING | 沿用P5现有准入 |
| AUTO_MAPPING3 | **P6能力位7 + ACK + RUNNING** | 自主flags，允许空场探索 |
| AUTO_NAVIGATION4 | ACK+RUNNING | 自主flags |
| AUTO_WORK5 | ACK+RUNNING | 自主flags；双工位无水 |
| 任意 | STARTING/PAUSED/ERROR/NOT_IMPLEMENTED | 否 |

P5 AUTO_MAPPING 的 NOT_IMPLEMENTED 原样保留作对照。P6 若仍回显 NOT_IMPLEMENTED，即使 MODE ACK，也必须阻断，不将事务结束当作可运动。全模式共享同一0x62出口，双工位内部阶段不另建底盘控制者。

## 7. 主机 Nav2 转换与限幅

实际位置：`base_driver_node.cpp::send_control_frame → send_protocol6_motion`；计算函数 `protocol6.hpp::from_twist`。
`/cmd_vel_nav` 和 `/cmd_vel_task` → 现有 CmdVelArbiter → VelocitySmoother → CollisionMonitor → MotionGate → `/cmd_vel_dual_final` → P6驱动。
内部 Twist 的 angular.z 单位 **rad/s**，禁止直接写入航向字段。

驱动先执行已有通信、mode、急停、watchdog、超声方向门、速度/加速度限幅，再在最新0x63实测连续 local_yaw基础上计算：

```
w = 最终安全限幅的angular.z
heading_target = actual_local_yaw + w * 0.25s
heading_mrad = round(heading_target * 1000)
rate_limit_mrad_s = round(abs(w) * 1000)
v_mm_s = round(final_v * 1000)
```

这是短时绝对航向参考；每次用新的实测姿态重新评估。MCU闭环跟踪并严格遵守rate_limit。主机Nav2仍通过实时TF/里程计闭环修正轨迹，主机碰撞与限转仍有效。
所有零Twist转为显式STOP。w被限为0时，目标等于最新实际角且rate_limit=0，禁止陈旧目标引发额外旋转。MCU必须限制角加速度、制动，并给出实测反馈；上位机测试模拟采用受限P航向控制，不宣称模拟即实际MCU动态。

跨±π：MCU连续yaw不wrap，host使用其连续本地值；map/odom导航意图由Nav2在当前TF下计算，不把map角跳变积分进参考。HOME扫描与整圈分段由实测yaw验证。倒车v<0，heading仍是底盘朝向，不自动加π。

## 8. 失效、重连、停止

- 新鲜度：base/heading最长200ms，命令默认100ms；不合法帧、旧seq和重复帧不续期。
- valid_ms到期：MCU快停并撤销tracking。500ms硬通信超时：零点失效，必须新会话/人工重新授权，不能凭旧epoch复跑。
- 主机重启、MCU boot变化、session重建、stamp回退、0x63断流、zero_valid清零或epoch不匹配：host清除零点，STOP，暂停本轮；禁止自动重设HOME、禁止旧任务恢复。
- 急停/禁用/超声硬停优先于航向闭环，清理目标；安全门解除不自动恢复旧目标。沿用现有显式rearm/START流程。
- 退出/故障：先请求快停并核实实际反馈，再由现有Supervisor回收本会话所有进程；不杀外部节点。无法确认停车须明确记录，不报告已停。

## 9. 模拟与字节级向量

独立端：`src/washbot_base_driver/tools/protocol6_sim.py`，硬绑定127.0.0.1、高位端口，拒绝端口20001，无真实串口选项。
共用P5信封CRC和非运动帧生成器；P6运动、零点、序号、有效期、目标跟踪和反馈单独实现。姿态仅由接收并接受的P6运动命令积分产生，禁止传送目标点/直接设置路径进度。

向量：`src/washbot_base_driver/test/data/protocol6_vectors.json`，含完整信封、期望解码/接收结论、坏CRC与P5拒配。C++ `test_protocol6.cpp` 和Python测试交叉验证。固件团队需逐字节复测CRC、符号、seq、epoch、重复目标、watchdog、STOP撤销、mode准入后再接入真实MCU。模拟不会修改或烧录STM32。

## 10. ROS 状态与会话适配

`washbot_msgs/msg/HeadingState.msg` 对应 `/base/p6_heading_state`。由接收线程验证
0x63 的长度、保留位、序号、boot/session、与 BASE_STATE 的时基偏差后直接发布。
Header 使用现有 MCU 时钟映射；同时保留原始 `stamp_ms`、frame_seq、cmd_seq_echo、
MCU zero_valid，以及独立的 host_zero_valid / identity_admitted。
双工位使用此带采集时间的状态与 BaseState 证明停稳；`/base/p6_status` JSON 仅供诊断，
不能当作航向新鲜度或停车证明。STOP 后还必须出现至少60ms的新反馈和至少3帧停稳确认。
MCU 毫秒量化及首次时钟映射允许 Header 领先主机至多20ms；过期上限仍为200ms。
每次检查重新计算采集年龄，不能用接收时缓存的 fresh 标志代替。boot/session/epoch、
序号与 MCU stamp 校验不因这个映射容差而放宽。关键 BaseState/HeadingState 接收队列仅保留最新帧。

本流程 MCU 全程保持 P6 AUTO_MAPPING / RUNNING；主机区分覆盖、值守、六点、返航。
不在阶段间切换 MCU mode、重建 session 或再次设零。相机档位命令仍为 P5 相机事务。
Nav2 负责全局/局部/BT 到点，末端使用同一仲裁与安全链的实测原地转向组件校正航向；
六点到位、航向、连续10秒和真实反馈阈值均独立验算，不依赖 action 返回“成功”。
本模式直接使用已安装的 Nav2 Regulated Pure Pursuit 控制插件、现有 Navfn 与行为树。
安全门的意图监听点为 `/cmd_vel_smoothed`，与碰撞检查输入相同，保证检查结果与意图时序对应；
仲裁、平滑、碰撞、安全门以及驱动最后限幅均在实际发送路径上。

关键 ROS 状态通过同会话 Supervisor 所有的只读反馈接收进程获取。
传递原始 CDR、采集 Header 与实际接收单调时间；私有 RAM 快照使用代次、长度和 SHA256 校验。
快照重读不续新鲜度，损坏或旧数据不能用于证明停车；MCU 字节和200ms门限不变。

P6 的模式确认序号基准随每个有效匹配的 SYSTEM_STATE 回显推进，保留 ACK、boot/session、请求代次及新序号要求。
不能永久与本轮初始帧比较：50Hz 时约655秒就会超过16位半序列空间。P6上位机已测试连续70000帧及完整回绕、旧帧/重复帧/错会话拒绝。
该调整仅在P6内部模式准入中启用；P5默认配置和所有非运动帧的字节契约保持。
