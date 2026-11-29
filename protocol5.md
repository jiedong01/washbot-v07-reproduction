# 洗车机器人上下位机通信协议 Protocol 5

文档状态：Protocol 5.0 规范稿  
修订日期：2026-09-01

---

## 1. 适用范围、规范基线与优先级

Protocol 5 用于洗车机器人 Host（ROS2 上位机）与 MCU（下位机）之间的：

- 差分底盘运动控制；
- 底盘、编码器与轮式里程计状态；
- 四路超声波近距离安全；
- Robot Mode 与 MCU Mode State；
- Camera 俯仰语义控制；
- MCU 直连 IMU 的完整 RPY、角速度和加速度；
- 设备身份、能力、参数和故障状态。

### 1.1 Protocol 4.4 normative parent

Protocol 5 的正式父规范为以下不可变文档内容：

```text
document: 洗车机器人差分底盘上下位机通信与控制协议 v1.0
artifact filename: protocol4
role: Protocol 4.4 normative parent
SHA-256: fb645c6c4a825c407b890f71ea37f38541f5003b31bfcdf1bb7d7abc76fe37a5
```

Protocol 5 继承父规范的基础 envelope、`CMD_VEL`、`BASE_STATE`、差分运动学、
底盘 status flags、物理安全优先级和既有参数含义。

出现冲突时，优先级为：

```text
本 Protocol 5 文档的明确 P5 delta
>
上述 SHA-256 锁定的 Protocol 4.4 parent
>
实现代码、测试工具或历史草稿
```

不得使用未锁定的“最新 Protocol 4”或其他同名文件替代上述 parent。

### 1.2 P5 的兼容性边界

Protocol 5 的 wire `version` 继续固定为 `0x01`，产品名称 Protocol 5 不编码为
wire `0x05`。P4/P5 的产品 profile 通过 `DEVICE_INFO` 区分。

以下两项是明确的二进制布局变化：

```text
ULTRASONIC_STATE:
P4.4 = 6 路 / 29 B payload
P5   = 4 路 / 25 B payload

IMU_STATE:
P5   = 完整 RPY / 44 B payload
```

因此 P5 的 `ULTRASONIC_STATE` 不是 P4.4 的 wire-compatible layout。P5 接收端必须
严格核对 type 和 payload 长度，不能用 P4.4 的 29 B codec 解析 P5 的 25 B 帧。
即使 payload 长度未变，CMD session/mode gate、BASE status bit6 与新增 fault bits、
SET/GET 的派生 transaction_id，以及 CLEAR_FAULT mask/confirm 也有 P5 语义 delta；
只有 DEVICE_INFO admission 通过后才能按本文解释。

### 1.3 规范用语

- “必须/不得”是强制要求；
- “应/不应”是正常实现要求，偏离时必须留下评审记录；
- “可”表示可选行为；
- “默认值”必须可被双方测试，但标定参数可通过正式参数事务修改。

除非某处明确规定其他比较方式，所有 timeout 在内部 elapsed time
`>= timeout` 时触发；“相邻间隔不得超过 T”则允许 `interval<=T`。实现不得先把
高分辨率 elapsed 向下取整到整毫秒，从而把 fail-safe 触发无意延后一个 tick。

---

## 2. UDP Transport Profile

### 2.1 固定端点

正式网络配置为：

| 角色 | IPv4 | 本地 UDP 端口 | 对端 |
|---|---|---:|---|
| Host | `192.168.10.2` | `20001` | `192.168.10.5:20001` |
| MCU | `192.168.10.5` | `20001` | `192.168.10.2:20001` |

双方必须从表中的固定本地端口发包。Host 应使用同一个 UDP socket 完成收发。

MCU 只接受源端点为 `192.168.10.2:20001` 的 Host→MCU 帧。Host 只接受源端点为
`192.168.10.5:20001` 的 MCU→Host 帧。其他来源的 datagram：

```text
丢弃
增加 wrong-peer 计数
不得改变 telemetry destination
不得建立 candidate/active session
不得刷新任何 watchdog
```

MCU telemetry destination 在网络初始化后即固定为 `192.168.10.2:20001`，不依赖
Host 第一帧、control session、三帧 STOP 或非零运动命令。禁止运行时隐式 peer learning。

### 2.2 信任模型

正式产品只允许一个 Host。网络被视为隔离、可信的机器人内部网络。
`session_id` 用于重启、顺序和旧 UDP 包隔离，不是身份认证、加密或防攻击机制。
P5 wire 中没有 Host profile/challenge 字段，因此 MCU 不能仅凭固定源端点证明对端是
P5 Host；部署必须保证该端点不运行 P4/未知实现，Host 必须执行第 6.2 节 admission。
若需要抵抗恶意伪造或跨长期存储的 replay，必须在本 profile 之外增加认证传输，
不得把三帧 STOP/session 误称为安全认证。

### 2.3 Datagram 边界

```text
一个 UDP datagram 恰好包含一个完整 Protocol 5 frame。
```

禁止：

- 一个 datagram 拼接多个 frame；
- 把一个 frame 分割到多个 datagram；
- 在完整 frame 后附加额外字节。

datagram 实际长度必须严格等于 `10 + len`。过短、过长或 `len > 64` 均丢弃。

### 2.4 Telemetry 与 control session 分离

```text
UDP telemetry endpoint != control session
```

没有 active control session 时，MCU 仍按固定端点周期发送 telemetry；此时所有包含
session echo 的状态必须回报 `0`。

---

## 3. 基础 wire envelope

```text
AA 55 | version | type | seq | len | payload | CRC16-MODBUS
```

| 绝对 offset | 长度 | 字段 | 类型 | 规则 |
|---:|---:|---|---|---|
| 0 | 1 B | `head[0]` | uint8 | 固定 `0xAA` |
| 1 | 1 B | `head[1]` | uint8 | 固定 `0x55` |
| 2 | 1 B | `version` | uint8 | P5 固定 `0x01` |
| 3 | 1 B | `type` | uint8 | 消息类型 |
| 4 | 2 B | `seq` | uint16 LE | 帧序号 |
| 6 | 2 B | `len` | uint16 LE | payload 字节数，最大 64 B |
| 8 | N B | `payload` | bytes | `N=len` |
| 8+N | 2 B | `crc` | uint16 LE | CRC 低字节先发 |

完整帧长度为：

```text
10 + len
```

所有多字节整数均为 little-endian。有符号整数使用二进制补码。除非字段明确声明为
IEEE-754，禁止依赖编译器结构体 padding、位域布局或 native endian 直接收发结构体。

### 3.1 CRC

| 项目 | 值 |
|---|---|
| 算法 | CRC16-MODBUS |
| init | `0xFFFF` |
| polynomial | `0xA001` |
| 范围 | 从第一个 `0xAA` 到 payload 最后一字节，不包含 CRC |
| wire 顺序 | `crc_low`，然后 `crc_high` |
| 标准校验 | ASCII `123456789` → `0x4B37`，wire 为 `37 4B` |

### 3.2 每 type 独立 seq stream

每个发送端对每个消息 type 维护独立的 uint16 seq stream。通常每发送一帧加 1，
并按 uint16 自然回绕。为避开第 14 节派生 `transaction_id=0`/已使用 ID，或第 15 节
派生 CLEAR confirm 落入 P4 legacy 保留值，SET/GET/CLEAR 发送端可跳过未发送的 seq，
但下一帧相对上一已发帧仍必须满足
`delta=1..32767`。其他 type 不应无故跳号。

已有 `old_seq` 时，定义：

```text
delta = (uint16)(new_seq - old_seq)
```

| delta | 判定 |
|---:|---|
| `0` | duplicate |
| `1..32767` | newer |
| `32768..65535` | old/ambiguous |

`delta=32768` 不视为更新。实现必须先转换为 uint16，再进行范围判断。

### 3.3 seq 初始化与重置

- 接收端尚无该 stream 基线时，第一帧在通过其他校验后无条件建立基线；
- Host→MCU 的 `CMD_VEL/MODE_COMMAND/CAMERA_COMMAND` seq 基线按
  `(session_id, type)` 隔离，新 candidate/active session 不继承旧 session 的 seq；
- `SET_PARAM/GET_PARAM/CLEAR_FAULT` 只在 active session 存在时接受；它们的 payload
  不含显式 session_id，因此必须分别按第 14 节的 `transaction_id` 公式和第 15 节的
  `confirm_code` 公式绑定当前 active session；MCU 在 active session 变化时同时清除
  这三个 type 的 seq 基线和事务缓存；新 active session 下第一个通过
  其他校验及绑定公式的请求建立新基线；
- MCU reboot 或 `boot_id` 变化后，Host 清除全部 MCU→Host seq 基线；
- telemetry 长时间 stale 后重新出现时，Host 将第一帧作为新诊断基线，但仍要结合
  `boot_id/stamp_ms` 防止旧包伪装成新启动；
- duplicate/old 命令不得重新执行，也不得刷新 control watchdog。

对需要 ACK/NACK 的已知低频命令，校验顺序在 type/固定长度之后固定为：先验证
active session 的显式或派生绑定，再验证该 session/type 的 seq，最后验证业务字段和
state。session/binding 失败不得推进 active-session seq 基线，也不得污染其事务缓存。
一旦绑定正确且 newer seq 通过，该 request seq 即被消费，最终 ACK 或业务 NACK 都进入
缓存；若要修正被 NACK 的 payload，Host 必须使用新的 seq，不能改 payload 后复用旧 seq。

### 3.4 事务重发

需要 ACK/NACK 的同一事务重发时，发送端必须复用完全相同的 `type/seq/payload`。
接收端识别 duplicate 后不得重复执行业动作，但必须使用 ACK/NACK type
的下一个新 envelope seq 重发缓存的相同响应 payload。禁止重发旧响应
envelope seq，否则在其他事务响应已推进 ACK/NACK stream 时，Host 可能把它当作旧帧。
同一 active session 内，若收到相同 `type/seq` 但 payload 不同的请求，这是
`SEQ_CONFLICT`：不执行，并返回 NACK。已经无缓存结果可重放的 duplicate 与
old/ambiguous seq 均返回 `STALE_SEQUENCE`。

周期 `CMD_VEL` 不是事务重发：每一周期帧使用更新的 seq。

---

## 4. 消息类型表

| Type | 方向 | 名称 | Payload | 完整帧 | P5 定义 |
|---:|---|---|---:|---:|---|
| `0x01` | Host→MCU | `CMD_VEL` | 10 B | 20 B | layout 继承 P4.4；P5 收紧 session/mode gate |
| `0x02` | MCU→Host | `BASE_STATE` | 64 B | 74 B | layout 继承 P4.4 |
| `0x03` | MCU→Host | `ULTRASONIC_STATE` | 25 B | 35 B | P5 四路紧凑布局 |
| `0x05` | MCU→Host | `DEVICE_INFO` | 15 B | 25 B | P5 |
| `0x06` | MCU→Host | `SYSTEM_STATE` | 14 B | 24 B | P5 |
| `0x07` | MCU→Host | `IMU_STATE` | 44 B | 54 B | P5 完整 RPY |
| `0x10` | Host→MCU | `SET_PARAM` | 10 B | 20 B | layout 继承并明确事务语义 |
| `0x11` | MCU→Host | `PARAM_REPORT` | 10 B | 20 B | P5 明确 payload |
| `0x12` | Host→MCU | `CLEAR_FAULT` | 6 B | 16 B | 长度继承；P5 mask/confirm 语义 |
| `0x13` | Host→MCU | `GET_PARAM` | 4 B | 14 B | P5 新增 |
| `0x14` | Host→MCU | `MODE_COMMAND` | 3 B | 13 B | P5 |
| `0x16` | Host→MCU | `CAMERA_COMMAND` | 3 B | 13 B | P5 |
| `0x7E` | MCU→Host | `ACK` | 8 B | 18 B | P5 明确 payload |
| `0x7F` | MCU→Host | `NACK` | 8 B | 18 B | P5 明确 payload |

未列出的 type 当前未分配。发送端不得使用未分配 type；接收端按第 11 节处理未知 type。

---

## 5. CMD_VEL、BASE_STATE 与 control session

### 5.1 CMD_VEL (`0x01`)

`CMD_VEL` layout 继承 P4.4，重列如下以避免运动实现依赖猜测：

| Payload offset | 长度 | 字段 | 类型 | 单位 |
|---:|---:|---|---|---|
| 0 | 2 | `session_id` | uint16 LE | — |
| 2 | 2 | `vx` | int16 LE | mm/s |
| 4 | 2 | `wz` | int16 LE | mrad/s |
| 6 | 2 | `valid_ms` | uint16 LE | ms |
| 8 | 1 | `control_mode` | uint8 enum | — |
| 9 | 1 | `flags` | uint8 mask | — |

`control_mode`：

| 值 | 名称 | 约束 |
|---:|---|---|
| `0x00` | `STOP` | `vx=0 && wz=0`，正常减速度停车 |
| `0x01` | `VELOCITY` | 执行经过全部 gate/限幅后的 `vx/wz` |
| `0x02` | `QUICK_STOP` | `vx=0 && wz=0`，最大安全减速度停车 |
| `0x03` | `DISABLE` | `vx=0 && wz=0`，停稳后关闭电机输出 |
| 其他 | invalid | 拒绝，不刷新 watchdog |

`flags`：

| Bit | 名称 | 语义 |
|---:|---|---|
| 0 | `COMMAND_VALID` | 必须为 1，否则命令不执行、不刷新 watchdog |
| 1 | `AUTONOMOUS_MODE` | 实际速度来源是 Nav2 或自主任务 |
| 2 | `ACTIVE_BRAKE_REQUEST` | 停车时请求主动制动 |
| 3..7 | Reserved | 发送端 0；MCU 收到非 0 时拒绝命令 |

`AUTONOMOUS_MODE` 的强制判定是：

| control_mode | mode | 要求 |
|---|---|---|
| `VELOCITY` | `MANUAL_MAPPING` | `state=RUNNING`，bit1 必须为 0 |
| `VELOCITY` | `MANUAL_NAVIGATION/AUTO_NAVIGATION/AUTO_WORK` | `state=RUNNING`，bit1 必须为 1 |
| `VELOCITY` | `IDLE/AUTO_MAPPING` | 拒绝，不论速度是否为 0 |
| `STOP/QUICK_STOP/DISABLE` | 任意 mode | bit1 不参与授权；Host 应填当前命令来源 |

`ACTIVE_BRAKE_REQUEST` 只在 `vx=0 && wz=0` 时有效。非零速度与该 bit 同时
出现属于 schema 错误，MCU 拒绝整帧。
`state!=RUNNING` 时即使 `VELOCITY` 的 `vx=wz=0` 也拒绝且不刷新 watchdog；
Host 在 STARTING/PAUSED/ERROR/NOT_IMPLEMENTED 中必须发送 STOP/zero。

对合法 VELOCITY，超过当前 `MAX_LINEAR_SPEED/MAX_ANGULAR_SPEED` 的 int16 raw 不是
schema 错误；MCU 必须先按配置的正负幅值对称限幅，再进入加减速与安全仲裁，并在
`vx_command/wz_command` 保留收到的 raw、在 `vx_applied/wz_applied` 回报仲裁结果。

Host 默认发送 `valid_ms=100 ms`。wire 字段的任意 uint16 raw 均按下式得到实际有效期：

```text
effective_valid_ms = clamp(valid_ms_raw, 50, 300)
```

raw 小于 50 或大于 300 不是 schema 错误，不得因此拒绝命令；MCU 分别按 50 或
300 ms 处理并记录 diagnostics。有效期从 MCU 完整接收该帧时开始计时。本文后续
出现的 `valid_ms` timeout，除非明确写 raw，均指 `effective_valid_ms`。

### 5.2 BASE_STATE (`0x02`)

P5 不修改 64 B BASE_STATE layout：

| Offset | 长度 | 字段 | 类型 | 单位 |
|---:|---:|---|---|---|
| 0 | 2 | `boot_id` | uint16 LE | — |
| 2 | 2 | `session_id_echo` | uint16 LE | — |
| 4 | 2 | `cmd_seq_echo` | uint16 LE | — |
| 6 | 4 | `stamp_ms` | uint32 LE | ms |
| 10 | 2 | `cmd_age_ms` | uint16 LE | ms |
| 12 | 4 | `x` | int32 LE | mm |
| 16 | 4 | `y` | int32 LE | mm |
| 20 | 4 | `yaw` | int32 LE | mrad，wheel odom 连续累计角 |
| 24 | 2 | `vx_command` | int16 LE | mm/s |
| 26 | 2 | `wz_command` | int16 LE | mrad/s |
| 28 | 2 | `vx_applied` | int16 LE | mm/s |
| 30 | 2 | `wz_applied` | int16 LE | mrad/s |
| 32 | 2 | `vx_actual` | int16 LE | mm/s |
| 34 | 2 | `wz_actual` | int16 LE | mrad/s |
| 36 | 2 | `left_velocity` | int16 LE | mm/s |
| 38 | 2 | `right_velocity` | int16 LE | mm/s |
| 40 | 8 | `left_ticks` | int64 LE | tick |
| 48 | 8 | `right_ticks` | int64 LE | tick |
| 56 | 1 | `control_mode` | uint8 | — |
| 57 | 1 | `safety_state` | uint8 | — |
| 58 | 4 | `status_flags` | uint32 LE | mask |
| 62 | 2 | `battery_mv` | uint16 LE | mV |

BASE_STATE 的 `session_id_echo` 在同一 MCU 采样时刻必须与 SYSTEM_STATE 一致；无 active
session 时二者均为 0。由于两个 stream 独立采样、发送且 UDP 可乱序，session 切换附近
Host 可短暂观察到新旧值交错；Host 必须结合各自 seq/stamp 等待两个 stream 都更新，
不得把跨时刻的暂时差异当成 frame semantic-invalid。
`cmd_seq_echo` 只回显当前 active session 最近接受的、更新且合法的 CMD_VEL seq；被
session/mode/seq/schema 拒绝的帧不得覆盖 echo。

无 active session 或 active session 尚未接受 CMD_VEL 时，`cmd_seq_echo=0` 且
`cmd_age_ms=0xFFFF`；清 session 时同时将 `vx_command=wz_command=0`。有命令时
`cmd_age_ms` 从接收时刻起计算，超过 65534 ms
后饱和为 `0xFFFE`；`0xFFFF` 只作“无命令”哨兵值。因此 active session 下
`cmd_seq_echo=0` 仍可以是 seq 回绕后的真实值，Host 必须结合 `cmd_age_ms`
和 session echo 解读。

通过 schema/session/seq 校验、但被超声或其他安全层限速/停车的 CMD_VEL
仍更新 `vx_command/wz_command/cmd_seq_echo/cmd_age_ms`；`vx_applied/wz_applied`
反映安全仲裁结果。
BASE_STATE `control_mode` 回报 active session 最近接受的 CMD_VEL `control_mode`，
不因超声/故障在内部请求 QUICK_STOP 就把 VELOCITY 暗改为 QUICK_STOP；这类仲裁
由 `safety_state/status_flags/vx_applied/wz_applied` 表示。无 active session 时，电机仍保持
使能则填 STOP，电机输出已关闭则填 DISABLE。

#### 5.2.1 P5 对 safety_state/status_flags 的明确 delta

P4.4 已分配的 status bit 编号保持不变；P5 收紧部分既有位的判定，并从父规范的
reserved 区分配并发故障位。相关位按下表判定：

| Bit | 名称 | P5 置位条件 |
|---:|---|---|
| 1 | `CMD_TIMEOUT` | soft timeout 当前活动；下一帧合法新 CMD_VEL 后清除 |
| 2 | `COMM_HARD_TIMEOUT` | `FAULT_HOST_TIMEOUT` 当前活动；按第 7.6 节健康 debounce 后清除 |
| 4 | `ULTRASONIC_LIMITED` | 超声仲裁使实际输出严于其他层已限幅目标 |
| 5 | `ULTRASONIC_STOP` | 动态/硬停车锁存，或所需超声通道不健康而禁止该运动 |
| 6 | `ULTRASONIC_FAULT` | `fault_mask != 0`；单次 current-invalid 不直接置位 |
| 14 | `CRC_ERROR_RECENT` | 最近 1000 ms 内至少一帧 CRC 错误；新事件重启计时 |
| 15 | `FRAME_ERROR_RECENT` | 最近 1000 ms 内至少一帧长度/schema 错误；新事件重启计时 |
| 18 | `LOWER_RESTARTED` | MCU 启动后的前 3000 ms 置 1，之后清 0 |
| 19 | `COMMAND_REJECTED` | 最近 1000 ms 内至少一帧已知 Host 命令被拒绝；新事件重启计时 |
| 20 | `CONTROL_LOOP_OVERRUN` | 最近 1000 ms 内至少一次 control-loop deadline miss；新事件重启计时 |
| 21 | `ULTRASONIC_STALE` | 至少一路年龄超过 `US_VALID_TIMEOUT` |
| 22 | `ULTRASONIC_CROSSTALK` | 至少一路当前被 MCU 诊断为串扰/异常回波 |
| 23 | `SESSION_INVALID` | `FAULT_SESSION_INVALID` 当前活动 |
| 24 | `IMU_FAULT` | `FAULT_IMU` 当前活动 |
| 25 | `SERVO_FAULT` | `FAULT_SERVO` 当前活动 |
| 26 | `OVERVOLTAGE` | `FAULT_OVERVOLTAGE` 当前活动 |
| 27 | `SAFETY_SENSOR_FAULT` | `FAULT_SAFETY_SENSOR` 当前活动 |
| 28 | `INTERNAL_FAULT` | `FAULT_INTERNAL` 当前活动 |
| 29 | `WATCHDOG_RESET_LATCHED` | `FAULT_WATCHDOG_RESET` 当前活动 |
| 30..31 | Reserved | 发送端 0；Host 忽略并诊断非 0 |

bit 23..29 是 P5 对 P4.4 reserved 区的正式分配，只有通过 P5 DEVICE_INFO admission
后才允许按本表解释。结合既有 bit 2/3/6..13 与上述新位，BASE_STATE 必须能同时
表示本文定义的全部活动 fault；`fault_code` 的单值优先级不得导致其他活动位消失。

`safety_state` 是单值摘要，状态同时存在时必须使用以下固定优先级：

```text
ESTOP
> FAULT_STOP
> OBSTACLE_STOP
> CMD_TIMEOUT_STOP
> DISABLED
> SPEED_LIMITED
> NORMAL
```

各候选状态的置位条件固定为：

- `ESTOP`：物理急停当前活动；
- `FAULT_STOP`：`SESSION_INVALID`、`SAFETY_SENSOR` 或第 7.4 节任一强制 ERROR 故障
  造成全局运动禁止；
- `OBSTACLE_STOP`：超声 stop/hard-stop latch，或当前所需超声通道不健康；
- `CMD_TIMEOUT_STOP`：soft command timeout 或 `HOST_TIMEOUT` 当前活动；
- `DISABLED`：没有更高项且电机输出已关闭；
- `SPEED_LIMITED`：没有更高项，且安全层或稳态幅值上限使目标严格小于已接受的
  VELOCITY；普通加减速 slew 仅因尚未追上目标时不置该状态；
- `NORMAL`：以上均不成立。

单独 IMU、SERVO 或当前运动不需要的 ULTRASONIC fault 不产生 `FAULT_STOP`；它们按
第 7.7 节处理。没有 active session 本身也不等于 `CMD_TIMEOUT_STOP`，是否显示
`DISABLED` 只取决于电机输出状态。

BASE_STATE 和 ULTRASONIC_STATE 均填发送时刻的同一个 MCU 仲裁状态。两帧采样/
发送时刻不同时可暂时不同，Host 不得把这种时序差异误判为帧格式错误。

### 5.3 session_id 生成

Host 在以下事件生成新的非零 uint16 `session_id`：

- 底盘控制节点启动；
- Robot Mode 真正变化；
- communication hard timeout 后恢复；
- MCU reboot 后重新取得控制权；
- Host 明确重新接管。

新值必须不同于当前 `session_id_echo` 和 Host 保存的近期 session。推荐使用可靠随机源，
在同一 MCU boot_id 内不复用任何已尝试的值，并跨 boot 避免复用 Host
持久化保存的最近 256 个值；也可使用持久化单调计数器。
值 0 永远无效。

MCU 在当前 boot_id 内维护 `retired_session_set`。被取代的 active session 和被
另一 candidate 取代的 candidate 立即加入该集合，在下次 MCU reboot 前不得
再成为 candidate。这条规则防止旧 UDP STOP 延迟到达后抢占新 session。
该集合的 membership 判断不得出现 false negative，也不得因 LRU/容量压力提前淘汰；
可使用覆盖全部 uint16 值的 bitmap 或等价精确结构。若非零 session 空间被耗尽，MCU
保持停车并要求受控 reboot，不得复用 retired 值。

### 5.4 candidate session 与三帧 STOP handshake

合法 handshake STOP 必须同时满足：

```text
source endpoint 正确
framing/version/type/len/CRC 正确
session_id != 0
session_id 不在 retired_session_set
seq 对该 candidate session 更新
COMMAND_VALID = 1
control_mode = STOP
vx = 0
wz = 0
reserved flags = 0
valid_ms 按第 5.1 节计算 effective 值
```

正式流程：

1. MCU 收到不同于 active session 的第一帧合法 handshake STOP；
2. MCU 立即使当前运动命令失效并停车；
3. MCU 把旧 active session 加入 retired set，清 active session，`session_id_echo=0`；
   若第 7.4 节定义的强制 ERROR 故障活动，`state` 保持/进入 ERROR；否则当前 mode
   非 IDLE 时立即转为 PAUSED，IDLE 则保持 IDLE；
4. 该新值成为 candidate session，计数为 1；
5. MCU 必须收到同一 candidate 的三帧、seq 均更新的连续 STOP；
6. 相邻有效 STOP 间隔不得超过 100 ms；超时或 candidate 的非 STOP 帧使计数归零，
   但已接受的 seq 基线不回退；后续同 candidate 的新 STOP 从计数 1 重新开始；
7. 第三帧后 candidate 成为 active session，两个状态帧回显该 session；第三帧
   同时成为该 active session 的首个 CMD watchdog/echo baseline。

candidate 期间若收到另一个未 retired 新 session 的合法 STOP，则把原
candidate 加入 retired set，保持停车并从新 candidate 的第 1 帧重新计数。
retired/old session 帧、duplicate/old seq、坏帧均不计数，也不恢复任何旧授权。

握手失败时 MCU 保持 STOP；旧 session、旧速度和旧 mode 授权不得自动恢复。

### 5.5 session active 不等于 motion authorized

三帧握手只建立 Host 控制身份和 STOP baseline。非零运动还必须同时满足：

```text
active session 存在
SYSTEM_STATE.state = RUNNING
CMD_VEL session 匹配且 seq 更新
control_mode = VELOCITY
AUTONOMOUS_MODE 与实际速度来源/当前 mode 一致
没有按第 7.7 节会阻止该运动的 watchdog、fault、estop 或 safety inhibit
超声与 Host 外部 motion gate 均允许
```

任何一项不满足时，MCU 不得执行非零速度。

每个 active session 最多绑定一个 Robot Mode target。新 session 完成 STOP handshake
时处于“尚未绑定”状态；第一个合法 MODE_COMMAND 将其绑定到目标 mode。
同 session 内只能重发或幂等地再次请求该 mode；请求另一 mode 必须 NACK
`INVALID_STATE`。这使“任何真实 mode 变化都使用新 session”成为 MCU 可执行规则，
而不只是 Host 约定。

### 5.6 Robot Mode 切换

任何 A→B 且 `A != B` 的 Robot Mode 变化必须使用新 session：

```text
旧 session 周期发送 STOP
→ BASE_STATE 连续 3 帧满足 |vx_actual|<=20 mm/s 且 |wz_actual|<=20 mrad/s
→ 生成 new_session_id
→ new session 三帧 STOP handshake
→ 确认 session_id_echo=new_session_id
→ MODE_COMMAND(new_session_id, target_mode)
→ MCU target mode + STARTING
→ 终态确认
→ 只有 RUNNING 才允许非零 CMD_VEL
```

模式切换不改变 UDP endpoint。旧 session 的任何迟到帧必须拒绝且不刷新 watchdog。

---

## 6. DEVICE_INFO 与 P5 admission

### 6.1 DEVICE_INFO (`0x05`)

| 项目 | 定义 |
|---|---|
| 方向 | MCU→Host |
| Payload | 15 B |
| 完整帧 | 25 B |
| 发送 | 网络和 P5 TX 就绪后立即发送；之后 1 Hz |
| 立即补发 | MCU reboot、固件/硬件身份或 capability 变化 |
| ACK | 不需要 |

Payload：

| Offset | 长度 | 字段 | 类型 | 规则 |
|---:|---:|---|---|---|
| 0 | 1 | `protocol_profile_major` | uint8 | 固定 `5` |
| 1 | 1 | `protocol_profile_minor` | uint8 | 本文固定 `0` |
| 2 | 1 | `firmware_major` | uint8 | 0..255 |
| 3 | 1 | `firmware_minor` | uint8 | 0..255 |
| 4 | 1 | `firmware_patch` | uint8 | 0..255 |
| 5 | 2 | `hardware_revision` | uint16 LE | 0=未分配；非 0 为配置管理编号 |
| 7 | 4 | `capability_bits` | uint32 LE | 能力位 |
| 11 | 4 | `build_id` | uint32 LE | 可复现固件 build 标识；0=未知 |

协议不增加文本“协议名称”字段。

Capability bits：

| Bit | Mask | 名称 | 置 1 含义 |
|---:|---:|---|---|
| 0 | `0x00000001` | `ULTRASONIC` | 支持本 P5 四路 25 B profile |
| 1 | `0x00000002` | `CAMERA_SERVO` | MCU 接受 Camera semantic command |
| 2 | `0x00000004` | `CAMERA_FEEDBACK` | 有可靠实际位置反馈 |
| 3 | `0x00000008` | `IMU_ON_MCU` | MCU 上报本 P5 44 B IMU_STATE |
| 4..31 | — | Reserved | 发送端 0；接收端忽略未知位 |

本产品正式要求：

```text
protocol_profile_major = 5
protocol_profile_minor = 0
ULTRASONIC = 1
CAMERA_SERVO = 1
CAMERA_FEEDBACK = 0
IMU_ON_MCU = 1
```

即正式 capability 低 4 bit 为 `0b1011`（`0x0000000B`）。Capability 表示固件和
已配置硬件能力，不表示当前健康状态。

### 6.2 Host admission gate

Host 启动后可立即发送 candidate STOP，但在收到并验证上述 DEVICE_INFO 前不得发送
非零运动，也不得发送 MODE/CAMERA/SET/GET/CLEAR 等 P5 低频命令。这是
Host 出站规则；MCU 仍必须独立验证每个命令。DEVICE_INFO 超过 3000 ms
未更新、profile 不匹配或必需 capability 不满足时：

```text
task admission = false
motion gate = closed
持续发送 STOP
发布明确 diagnostics
```

不得静默降级成 P4 控制。

---

## 7. SYSTEM_STATE、Robot Mode 与 fault_code

### 7.1 SYSTEM_STATE (`0x06`)

| 项目 | 定义 |
|---|---|
| 方向 | MCU→Host |
| Payload | 14 B |
| 完整帧 | 24 B |
| 周期 | 10 Hz；关键状态变化后立即补发 |
| session 依赖 | 无 |
| ACK | 不需要 |

| Offset | 长度 | 字段 | 类型 | 含义 |
|---:|---:|---|---|---|
| 0 | 2 | `boot_id` | uint16 LE | 与 BASE_STATE 相同，必须非 0 |
| 2 | 2 | `session_id_echo` | uint16 LE | active session；无则 0 |
| 4 | 4 | `stamp_ms` | uint32 LE | MCU 启动后单调毫秒时钟 |
| 8 | 1 | `mode` | uint8 enum | 当前 MCU Robot Mode |
| 9 | 1 | `state` | uint8 enum | MCU Mode State |
| 10 | 1 | `camera_target` | uint8 enum | 已接受的 Camera target |
| 11 | 1 | `camera_state` | uint8 enum | Camera 执行状态 |
| 12 | 2 | `fault_code` | uint16 LE | 当前最高优先级活动故障 |

SYSTEM_STATE 不包含 command seq echo。Mode/Camera 使用 ACK/NACK、唯一 active session、
单一未完成事务和 SYSTEM_STATE seq 基线共同确认。

### 7.2 boot_id

`boot_id` 必须非 0，并在每次 MCU boot（包括完全断电后重启）变化。它不要求永久全局
唯一，但不得等于 MCU 持久化保存的最近 256 个 boot_id；可使用非易失单调计数器或
经启动碰撞检查的可靠随机值。达到 uint16 空间边界时仍必须避开该 recent set。

Host 结合以下信号识别 reboot：

- `boot_id` 变化；
- `stamp_ms` 出现无法由 uint32 正常回绕、UDP 重排或 duplicate 解释的回退；
- telemetry 失联后重新出现；
- `session_id_echo` 清零；
- DEVICE_INFO 立即补发。

任一明确 reboot 证据出现后，Host 清 MCU seq/time 基线，关闭 motion gate 并建立新 session。

### 7.3 Robot Mode

| 值 | 名称 | 含义 | 非零速度来源 |
|---:|---|---|---|
| `0x00` | `IDLE` | 不执行建图、导航或作业 | 不允许 |
| `0x01` | `MANUAL_MAPPING` | 人工遥控运动并建图 | 人工，flag=0 |
| `0x02` | `MANUAL_NAVIGATION` | 人工指定目标，Nav2 产生速度 | Nav2，flag=1 |
| `0x03` | `AUTO_MAPPING` | 自主探索建图接口，当前未实现 | 当前不允许 |
| `0x04` | `AUTO_NAVIGATION` | 系统生成目标/路径，Nav2 产生速度 | 自动，flag=1 |
| `0x05` | `AUTO_WORK` | 自动洗车作业 | 自动，flag=1 |

`AUTONOMOUS_MODE` 表示实际速度来源，不按 mode 名称中的 MANUAL/AUTO 字样机械判断。

### 7.4 MCU Mode State 与运动矩阵

| 值 | 名称 | 语义 | 非零 VELOCITY |
|---:|---|---|---|
| `0x00` | `IDLE` | `mode=IDLE` 的成功终态 | 禁止 |
| `0x01` | `STARTING` | 已接受目标 mode，正在应用 | 禁止 |
| `0x02` | `RUNNING` | 已成功应用并维持非 IDLE mode | 允许，但仍受全部 gate |
| `0x03` | `PAUSED` | mode 保留，当前控制条件不允许运动 | 禁止 |
| `0x04` | `ERROR` | 无法应用或维持 mode | 禁止 |
| `0x05` | `NOT_IMPLEMENTED` | enum 合法但功能未实现 | 禁止 |

强制组合规则：

- 成功切换到 `IDLE` 的终态是 `mode=IDLE,state=IDLE`，不是 RUNNING；
- 已实现的非 IDLE mode 成功终态是 RUNNING；
- 当前 `AUTO_MAPPING` 终态固定为 `mode=AUTO_MAPPING,state=NOT_IMPLEMENTED`；
- MCU 接受需要新 transition 的 MODE_COMMAND 后立即把 `mode` 更新为目标值并进入
  STARTING；目标 IDLE 已在 IDLE 终态和已绑定相同 mode 的幂等命令是第 8 节定义的例外；
- transition 失败时保留目标 mode，并进入 ERROR 或 NOT_IMPLEMENTED；
- 非 IDLE mode 发生 hard timeout 时保留 mode 并进入 PAUSED；
- IDLE 下 hard timeout 仍保持 IDLE，但 `session_id_echo=0` 和 fault/flags 表示超时；
- 下列关键锁存故障使任意 mode 进入 ERROR；清除后若要恢复非 IDLE mode，
  Host 必须生成新 session 并重新发送 MODE_COMMAND。

为避免实现对“可使”作不同解释，以下任一锁存故障活动时，`state` 必须为 ERROR：

```text
FAULT_MOTOR_LEFT / FAULT_MOTOR_RIGHT
FAULT_ENCODER_LEFT / FAULT_ENCODER_RIGHT
FAULT_OVERCURRENT
FAULT_UNDERVOLTAGE / FAULT_OVERVOLTAGE / FAULT_OVERTEMP
FAULT_ESTOP
FAULT_INTERNAL
FAULT_WATCHDOG_RESET
```

这一强制 ERROR 优先于 session takeover、hard timeout、STARTING 和 PAUSED 的状态转移；
这些事件仍按各节更新 session/fault/timer，但不得把 ERROR 降级成 PAUSED/IDLE。
`FAULT_SAFETY_SENSOR` 虽全局禁止运动，但属于自动恢复 safety gate，不强制改变
Robot Mode State；恢复前仍不得执行非零速度。

Host 产品业务 `TaskState` 与本状态机不同，禁止互相复用 enum。

### 7.5 fault_code

`fault_code=0x0000` 表示没有 P5 活动故障。其余编码：

| Code | 名称 | 恢复类型 |
|---:|---|---|
| `0x0101` | `FAULT_HOST_TIMEOUT` | 新 session 健康后自动恢复 |
| `0x0102` | `FAULT_SESSION_INVALID` | 合法 session 稳定后自动恢复 |
| `0x0201` | `FAULT_MOTOR_LEFT` | 左电机/左驱动通道，锁存 |
| `0x0202` | `FAULT_MOTOR_RIGHT` | 右电机/右驱动通道，锁存 |
| `0x0203` | `FAULT_ENCODER_LEFT` | 锁存 |
| `0x0204` | `FAULT_ENCODER_RIGHT` | 锁存 |
| `0x0205` | `FAULT_OVERCURRENT` | 电机/驱动过流，锁存 |
| `0x0301` | `FAULT_IMU` | 连续健康后自动恢复 |
| `0x0302` | `FAULT_ULTRASONIC` | 连续健康后自动恢复 |
| `0x0401` | `FAULT_SERVO` | 连续健康后自动恢复 |
| `0x0501` | `FAULT_UNDERVOLTAGE` | 锁存 |
| `0x0502` | `FAULT_OVERVOLTAGE` | 锁存 |
| `0x0503` | `FAULT_OVERTEMP` | 锁存 |
| `0x0601` | `FAULT_ESTOP` | 物理释放后仍需明确清除 |
| `0x0602` | `FAULT_SAFETY_SENSOR` | 安全覆盖连续恢复后自动恢复 |
| `0x0701` | `FAULT_INTERNAL` | 锁存 |
| `0x0702` | `FAULT_WATCHDOG_RESET` | 历史事实锁存，明确清除 |

同时存在多个故障时，SYSTEM_STATE 只报告以下列表中最靠前的一项：

```text
ESTOP
SAFETY_SENSOR
INTERNAL
WATCHDOG_RESET
OVERCURRENT
OVERVOLTAGE
UNDERVOLTAGE
OVERTEMP
MOTOR_LEFT
MOTOR_RIGHT
ENCODER_LEFT
ENCODER_RIGHT
IMU
ULTRASONIC
HOST_TIMEOUT
SESSION_INVALID
SERVO
```

完整并发故障必须同时保留在 MCU active-fault set，并通过 BASE_STATE status flags
（含 P5 bit 23..29）、ULTRASONIC_STATE masks、IMU status 和 Camera state 中适用的
wire 状态并发上报。SYSTEM_STATE `fault_code` 只做最高优先级摘要，不得清掉或隐藏
这些并发位。未知非零 fault_code
不使整帧 invalid；Host 保留原值、
关闭基于该状态的运动授权并报告 unsupported fault。

锁存故障只有在物理条件已经消失后才能由 `CLEAR_FAULT` 清除。命令不得绕过仍存在的
急停、驱动、电机、编码器、电源、温度或内部故障。

`FAULT_WATCHDOG_RESET` 专指 MCU 被硬件/软件监督看门狗复位的历史事实，
不是 CMD soft timeout 或 500 ms communication hard timeout。

### 7.6 自动恢复 debounce

自动恢复不能由单个好样本触发，默认规则为：

| 故障 | 置位 | 自动清除 |
|---|---|---|
| `HOST_TIMEOUT` | 500 ms hard timeout | 新 session 激活后连续 5 帧合法、seq 更新的 CMD_VEL，相邻不超过 100 ms；第三帧 handshake STOP 可作为第 1 帧 |
| `SESSION_INVALID` | 连续 3 帧 envelope/schema 合法但因 zero 或非 retired mismatch session 被拒绝的 session-bearing 命令 | 同 `HOST_TIMEOUT` 的 5 帧健康条件 |
| `IMU` | 连续 3 个样本自检/链路异常，或全部 component 超过 `IMU_COMPONENT_TIMEOUT` 不可用 | 连续 5 个采集样本至少 gyro 和 accel 有效且无 SENSOR_FAULT |
| `ULTRASONIC` | `fault_mask != 0` | 每通道按第 13 节的 5 个新测量恢复；所有 fault bit 清零后清除 |
| `SERVO` | 连续 3 次可检测的电气/控制链异常 | 连续 5 次电气/控制链健康；不代表机械到位 |
| `SAFETY_SENSOR` | MCU 上其他本地安全输入连续 3 次异常或超过 200 ms stale | 连续 5 次新健康样本 |

上表“连续”只按新的底层采集/命令事件计数，重复发送 telemetry 不增加计数。
任一个不健康事件使对应恢复计数归零。上表只覆盖“自动恢复”类；
锁存类必须按第 15 节明确清除。

SESSION_INVALID 的 reject counter 在收到一帧当前 active session 的合法新命令，或
一帧可开始 takeover 的合法新-session STOP 时清零。retired session 的延迟帧只记
diagnostics，不计入该 counter，也不得影响当前 active session。计数达到 3 时，
MCU 使当前命令失效并停车，将旧 active 和当前 candidate（如有）加入 retired set，
清 active/candidate，
若有第 7.4 节强制 ERROR 故障则保持 ERROR；否则非 IDLE mode 转 PAUSED，随后只能
通过新 session STOP handshake 恢复。

### 7.7 故障对底盘运动的影响

`fault_code != 0` 本身不是“所有故障一刀切全局停车”的判定式；它只是最高优先级
摘要。MCU/Host 必须按 active-fault set 和以下固定矩阵处理：

| 故障类 | MCU 底盘动作 | Host 动作 |
|---|---|---|
| `HOST_TIMEOUT/SESSION_INVALID` | 由 session/watchdog/state gate 禁止，非 IDLE 保持 PAUSED | 建立新 session，持续 STOP |
| Motor/driver/encoder/overcurrent/power/temp/ESTOP/SAFETY_SENSOR/INTERNAL/WATCHDOG_RESET | 全局禁止非零运动 | 持续 STOP，按锁存规则处理 |
| `ULTRASONIC` | 任一需要故障通道的运动 fail-closed；其他运动仍受正常超声规则 | 可更保守，不得放宽 |
| `IMU` | 不单独触发 MCU 底盘 hard stop | 停止使用无效 component，定位质量策略决定任务是否暂停 |
| `SERVO` | 不单独禁止底盘运动；Camera 命令进入 FAULT/拒绝 | Host 阻止依赖 Camera 的任务阶段 |

未知故障码由 Host fail-closed 关闭 motion gate。上表允许“单独 IMU/SERVO 故障时 MCU
仍保持 RUNNING”，不允许它们覆盖同时存在的更高优先级禁止。

---

## 8. MODE_COMMAND (`0x14`)

| 项目 | 定义 |
|---|---|
| 方向 | Host→MCU |
| Payload | 3 B |
| 完整帧 | 13 B |
| 接受结果 | ACK/NACK |
| 完成结果 | SYSTEM_STATE |

| Offset | 长度 | 字段 | 类型 | 规则 |
|---:|---:|---|---|---|
| 0 | 2 | `session_id` | uint16 LE | 必须等于 active session |
| 2 | 1 | `mode` | uint8 | `0x00..0x05` |

MCU 只在 active session 尚未绑定 mode，或命令与已绑定 mode 相同时接受。
第 7.4 节任一强制 ERROR 故障活动时，所有 MODE_COMMAND 均 NACK `FAULT_ACTIVE`，
且不得绑定 session 或改变 mode/state。
对尚未绑定的 session，接受合法命令后立即 ACK 并绑定目标：若目标和当前
都是成功终态 `IDLE`，保持 `IDLE/IDLE`；其余情况把 `mode` 设为目标、
`state=STARTING` 并立即补发状态。对已绑定 session 的相同 mode 新 seq，ACK
但不重启 transition/timer，保持当前 STARTING 或终态。从 ERROR/NOT_IMPLEMENTED
重试，或改变为其他 mode，均必须使用新 session。拒绝时发送 NACK，
不得改变现有 mode/state，不得刷新 CMD watchdog。

Host 同一时刻只允许一个未完成 mode transition。确认流程：

1. 发送前记录最近有效 SYSTEM_STATE seq；
2. 发送 MODE_COMMAND，并按事务规则等待 ACK；
3. 只把 seq 晚于基线、session echo 匹配、mode 等于目标的状态作为候选；
4. 目标 IDLE + state IDLE：成功；
5. 已实现的非 IDLE mode + RUNNING：成功；
6. AUTO_MAPPING + NOT_IMPLEMENTED：明确“不支持”，事务结束但不成功运行；
7. ERROR：明确失败；PAUSED：尚未成功；
8. 默认 5000 ms 未进入终态：Host 保持 STOP 并报告 transition timeout。

UDP 不保证 ACK 与 SYSTEM_STATE 到达顺序。Host 必须暂存发送基线之后的匹配
状态；即使状态先于 ACK 到达，只要后续收到匹配 ACK，仍可共同完成确认。
NACK 一旦到达，该事务失败，不得用已暂存状态覆盖 NACK。

相同 mode 在正常终态下的重复命令是幂等操作。hard timeout 恢复非 IDLE mode 时，即使
mode 数值未变化，也必须经过 `PAUSED→STARTING→RUNNING`。恢复 IDLE 只需 active session
建立成功，终态保持 IDLE。

---

## 9. CAMERA_COMMAND 与 Camera state

### 9.1 CAMERA_COMMAND (`0x16`)

| 项目 | 定义 |
|---|---|
| 方向 | Host→MCU |
| Payload | 3 B |
| 完整帧 | 13 B |
| 接受结果 | ACK/NACK |
| 完成结果 | SYSTEM_STATE `camera_target/camera_state` |

| Offset | 长度 | 字段 | 类型 | 规则 |
|---:|---:|---|---|---|
| 0 | 2 | `session_id` | uint16 LE | 必须等于 active session |
| 2 | 1 | `target` | uint8 | LEVEL 或 DOWN |

Camera target：

| 值 | 名称 | 命令允许 |
|---:|---|---|
| `0x00` | `UNKNOWN` | 否，仅状态使用 |
| `0x01` | `LEVEL` | 是 |
| `0x02` | `DOWN` | 是 |

Camera state：

| 值 | 名称 | 语义 |
|---:|---|---|
| `0x00` | `UNKNOWN` | 无已接受目标或能力不可用 |
| `0x01` | `MOVING` | 正在执行到目标的定时输出 |
| `0x02` | `READY` | 可靠反馈确认到位；本产品禁止上报 |
| `0x03` | `FAULT` | 舵机或控制链故障 |
| `0x04` | `ACCEPTED_UNVERIFIED` | 已完成预定输出时间，但不能证明机械到位 |

正式能力固定为：

```text
CAMERA_SERVO = 1
CAMERA_FEEDBACK = 0
```

因此 MCU 永远不得上报 READY。合法命令的状态流程为：

```text
接受并 ACK
→ camera_target 立即更新
→ camera_state=MOVING
→ 持续 camera_settle_ms
→ camera_state=ACCEPTED_UNVERIFIED
```

`camera_settle_ms` 默认 1000 ms，可配置范围 100..10000 ms。它只是输出时间，不是到位证据。
LEVEL/DOWN 的 PWM pulse、安装方向和机械限位属于 MCU 硬件配置；配置缺失或越界时
`CAMERA_SERVO` 必须置 0，命令返回 NACK，`result_code=UNSUPPORTED_CAPABILITY`。
能力因启动配置无效而为 0 时，`camera_target=UNKNOWN,camera_state=UNKNOWN`。
运行期可检测故障不改变 capability bit，而是置 `camera_state=FAULT` 和
`FAULT_SERVO`；capability 表示固件/硬件能力，不是瞬时健康。
在无位置反馈配置下，`FAULT/FAULT_SERVO` 只能表示 MCU 能实际检测的 PWM、
供电、驱动或控制链异常；不得声称已检测卡死、脱落或真实角度未到位。

Host 对 Camera 只保留一个“当前待完成”事务，并使用发送前 SYSTEM_STATE seq 基线、ACK、
匹配 session、目标值及终态共同确认，防止 `LEVEL→DOWN→LEVEL` 的旧状态误确认。
它同样按第 8 节的 UDP 乱序规则缓存“先到的新状态”。
当 `FAULT_SERVO` 活动时，新 Camera 命令 NACK `FAULT_ACTIVE`。

Host 若在 MOVING 中发送不同 target，必须先在本地把旧事务标记为 superseded；新事务
成为唯一当前事务，旧 ACK/状态之后只能用于诊断，不得完成新事务。新合法 target
可中断当前 MOVING：MCU 更新输出、重启 settle timer 并产生新的状态序列。
相同 target 的 duplicate seq 只重发缓存 ACK，不重启 timer。
相同 target 但 seq 更新的命令在 `MOVING/ACCEPTED_UNVERIFIED` 中也是业务幂等：
若正在 MOVING，保留原 settle deadline；若已是 ACCEPTED_UNVERIFIED，不再触发
一次机械输出。电气/控制链故障恢复后，MCU 保留最后的 target 但把
`camera_state` 转为 UNKNOWN；此时相同 target 的新 seq 是一次新执行，重新进入
MOVING。若产品需要在正常终态
“强制重做同一目标”，必须在未来分配独立命令/flag，不得暗中重解释本命令。

MODE_COMMAND 不暗中驱动 Camera。推荐任务显式发送：

```text
MAPPING   → LEVEL
AUTO_WORK → DOWN
```

control session 丢失时不接受新 Camera 命令；已经开始的舵机输出可完成当前目标，不恢复或
触发其他目标。

---

## 10. 上电、主动 TX 与 watchdog

### 10.1 MCU 上电默认状态

```text
mode             = IDLE
state            = IDLE
vx_applied       = 0
wz_applied       = 0
camera_target    = UNKNOWN
camera_state     = UNKNOWN
fault_code       = FAULT_NONE（若自检发现故障则立即更新）
session_id_echo  = 0
```

若启动原因或上电自检激活第 7.4 节的强制 ERROR 故障，则该节覆盖上述正常默认值，
`state=ERROR`；`mode` 仍为 IDLE，底盘保持零速。

设备不得自动开始建图、导航、AUTO_WORK、舵机动作或非零底盘运动。

### 10.2 主动发送频率

双方发送器独立启动，不等待对端第一帧。

| Frame | 默认频率 |
|---|---:|
| Host `CMD_VEL` | 50 Hz |
| MCU `BASE_STATE` | 50 Hz |
| MCU `ULTRASONIC_STATE` | 20 Hz |
| MCU `DEVICE_INFO` | 1 Hz |
| MCU `SYSTEM_STATE` | 10 Hz |
| MCU `IMU_STATE` | 50 Hz |

Host 没有合法运动请求或任一 gate 关闭时仍以 50 Hz 发送 STOP/zero。

### 10.3 soft command timeout

active session 下，从最近合法新 CMD_VEL 接收时刻算起，
`elapsed_ms >= effective_valid_ms` 时：

```text
立即 QUICK_STOP
当前运动命令失效
CMD_TIMEOUT=1
session 暂时保留
```

在 500 ms hard timeout 之前收到下一帧合法、seq 更新的 CMD_VEL 时，清除
`CMD_TIMEOUT`，该新帧可经全部 gate 重新生效，不需要 session handshake。MCU
不得在新帧到达前恢复超时前的缓存速度。

### 10.4 communication hard timeout

从 active watchdog baseline 算起，`elapsed_ms >= 500 ms` 且没有收到 active session 下
合法、seq 更新的 CMD_VEL 时：

```text
保持停车/制动
当前命令失效
清 active/candidate session
session_id_echo=0
保留 Robot Mode
存在第 7.4 节强制 ERROR 故障 → state=ERROR
否则非 IDLE mode → state=PAUSED
否则 IDLE mode     → state=IDLE
激活 FAULT_HOST_TIMEOUT（若存在更高优先级故障，fault_code 显示更高项）
telemetry 继续发送
```

hard-timeout timer 只在 active session 成立后武装，其 baseline 是第三帧 handshake STOP。
MCU 刚上电从未建立 active session，或新 candidate 已按第 5.4 节主动使旧 session
失效时，不会仅因“当前无 active session”而不断重触发 HOST_TIMEOUT；机器人仍
保持停车，并由 session/state gate 禁止运动。

满足 framing、CRC、schema、active session、更新 seq、合法 control_mode/flags 的 CMD_VEL
会刷新 watchdog，包括因 MCU 超声安全而被限速或停车的命令。以下不刷新：

- wrong peer；
- CRC/长度/schema 错误；
- session 不匹配；
- duplicate/old seq；
- `COMMAND_VALID=0`；
- 非法 control_mode 或 reserved flag；
- `VELOCITY` 在 `state!=RUNNING`；
- Robot Mode 与 VELOCITY 的来源 flag 不一致。

恢复时 Host 必须生成新 session 并完成三帧 STOP。非 IDLE mode 还必须重新发送当前
MODE_COMMAND 并等到 RUNNING。任何 hard-timeout 前速度不得自动恢复。

### 10.5 Host telemetry stale gate

Host 默认 stale 阈值：

| Stream | stale timeout | 主要动作 |
|---|---:|---|
| BASE_STATE | 200 ms | motion gate 关闭，持续 STOP |
| SYSTEM_STATE | 300 ms | mode admission/确认关闭，持续 STOP |
| ULTRASONIC_STATE | 200 ms | motion gate 关闭，持续 STOP |
| DEVICE_INFO | 3000 ms | P5 admission 关闭，持续 STOP |
| IMU_STATE | 200 ms | 停止向 EKF 提供 IMU；是否暂停导航由定位质量策略决定 |

stale 阈值可作为 Host 参数调整，但不得超过安全验收批准值。

---

## 11. 异常帧、未知值与状态组合

单个 CRC、长度、schema 或 payload 错误：

```text
丢弃当前帧
增加对应错误计数
不刷新相关 watchdog/last-valid
不改变 UDP endpoint
不清 active session（除非之后自然达到 watchdog timeout）
不自动重置 mode
继续解析后续 datagram
```

接收校验顺序固定为：

```text
source endpoint
→ datagram 最小长度与 magic
→ len<=64 且 datagram_length=10+len
→ CRC
→ version
→ type 及该 type 的固定 len
→ payload schema/session/state
```

只有前置步骤已证明 request type/seq 可信时才能 NACK。对长度和 CRC 均合法但
`version!=0x01` 的 Host→MCU 帧，MCU NACK `UNSUPPORTED_VERSION`；对 version 合法
但 type 未分配的 Host→MCU 帧，NACK `UNSUPPORTED_TYPE`。Host 收到未知 MCU→Host
type 时只保留原始诊断，不回复 NACK。

上述两种协议层 NACK 的响应 envelope 必须使用 MCU 支持的 `version=0x01`；
`request_type/request_seq` 回显请求中的 raw 值，`context_id=0`。`UNSUPPORTED_TYPE`
的 `detail=0`，`UNSUPPORTED_VERSION` 的 `detail` 为请求 version raw。不得用请求中
不支持的 version 生成响应 envelope。

CRC 错误、无法确定 request identity 的帧不得回复 NACK。已通过 envelope/CRC、
但第 16.3 节列出的低频命令字段/状态非法时发送 NACK。CMD_VEL 无论成功或
失败都不回复 ACK/NACK；失败通过 `COMMAND_REJECTED`、计数器和 diagnostics 表示。

Host→MCU 未知 enum/type：不执行、不刷新 watchdog；未知 type 按上述规则 NACK，
低频命令的未知 enum NACK，CMD_VEL 的未知 enum 只拒绝并计数。

MCU→Host 未知 enum/fault/capability：

- 保留 raw value；
- 已知字段继续解析；
- 标记 UNKNOWN/UNSUPPORTED；
- 不因单一未知值销毁 link/session；
- 不基于未知状态授权运动。

发送端所有 reserved 位必须为 0。接收 MCU 对 Host 命令中的非零 reserved 位拒绝命令；
Host 对 MCU 状态中未来未知 reserved 位忽略并诊断，以支持同 major 内只增不改的扩展。

---

## 12. IMU_STATE (`0x07`)

### 12.1 数据链与坐标

正式链路：

```text
IMU → MCU 安装轴映射 → P5 IMU_STATE → Host ROS2
```

MCU 必须先把姿态、角速度和加速度统一转换到 ROS `base_link`：

```text
+x：前
+y：左
+z：上
右手系
```

wire 数据已经位于 base_link，Host 不得再用 `imu_link` 外参重复旋转。`imu_link` 可保留为
机械 URDF link。

### 12.2 Payload

```text
type = 0x07
len  = 0x002C
payload = 44 B
完整帧 = 54 B
默认发送频率 = 50 Hz
```

| Offset | 长度 | 字段 | 类型 | 单位 |
|---:|---:|---|---|---|
| 0 | 4 | `stamp_ms` | uint32 LE | ms |
| 4 | 4 | `roll` | int32 LE | mrad |
| 8 | 4 | `pitch` | int32 LE | mrad |
| 12 | 4 | `yaw` | int32 LE | mrad |
| 16 | 4 | `gyro_x` | int32 LE | mrad/s |
| 20 | 4 | `gyro_y` | int32 LE | mrad/s |
| 24 | 4 | `gyro_z` | int32 LE | mrad/s |
| 28 | 4 | `accel_x` | int32 LE | mm/s² |
| 32 | 4 | `accel_y` | int32 LE | mm/s² |
| 36 | 4 | `accel_z` | int32 LE | mm/s² |
| 40 | 1 | `status` | uint8 mask | — |
| 41 | 1 | `calib_state` | uint8 enum | — |
| 42 | 2 | `temperature_cdeg` | int16 LE | 0.01 °C |

无温度数据时 `temperature_cdeg=INT16_MIN (-32768)`。

### 12.3 RPY 约定

姿态采用：

```text
q = Rz(yaw) × Ry(pitch) × Rx(roll)
```

即固定轴 XYZ roll-pitch-yaw，等价于机体系内禀 ZYX。范围：

```text
roll  ∈ [-π, π)
pitch ∈ [-π/2, π/2]
yaw   ∈ [-π, π)
```

在精确 gimbal-lock `pitch=±π/2` 处，发送端使用唯一 canonical 表示：`roll=0`，
`yaw=atan2(-R[0,1], R[1,1])` 后归一化到 `[-π,π)`；不得由不同固件任意选择另一组
等价 Euler 值。这里 `R` 是上述 quaternion/姿态对应的 base_link 旋转矩阵。

上述是量化前的实数域范围，wire 为整数 mrad。为避免 π 边界的 1 mrad 量化差异，
发送端必须先在实数域归一化，再四舍五入到
最近整数 mrad。接收端允许的量化整数范围为：

```text
roll/yaw: -3142..+3142 mrad
pitch:    -1571..+1571 mrad
```

生成 quaternion 前先将整数除以 1000.0，并将量化导致的边界越界 clamp
回上述实数范围。真实 `+π` 仍必须在量化前 wrap 到 `-π`；允许 `+3142`
只是容纳靠近但小于 `+π` 的量化结果。
VALID 位置 1 时超出上述整数范围才属于该姿态分量 semantic-invalid；Host
不使用该帧 orientation，但仍可使用通过独立 VALID 检查的 gyro/accel。

roll/pitch 以重力方向为参考。yaw=0 是 MCU 启动或完成 IMU 标定时的机器人朝向，不表示
磁北、地图北或 map frame 永久绝对方向；允许随时间漂移。正 yaw 从上方看为逆时针。
运行期重新标定/归零只允许在 `mode=IDLE,state=IDLE` 且底盘连续停稳 100 ms 时发生；
CALIBRATING 期间必须清 `TILT_VALID/YAW_VALID`。首次重新置 VALID 的 yaw 可发生不连续，
Host 必须重新初始化依赖绝对 yaw 连续性的融合状态，不得把跳变当作真实瞬时角速度。

### 12.4 status 与 calib_state

| Bit | Mask | 名称 | 语义 |
|---:|---:|---|---|
| 0 | `0x01` | `ACCEL_VALID` | 三轴 accel 可用 |
| 1 | `0x02` | `GYRO_VALID` | 三轴 gyro 可用 |
| 2 | `0x04` | `TILT_VALID` | roll 与 pitch 均可用 |
| 3 | `0x08` | `YAW_VALID` | yaw 可用 |
| 4 | `0x10` | `SATURATED` | 至少一个 IMU component 饱和 |
| 5 | `0x20` | `SENSOR_FAULT` | IMU 传感器/链路故障 |
| 6..7 | — | Reserved | 发送端 0 |

`calib_state`：

| 值 | 名称 |
|---:|---|
| `0x00` | `UNKNOWN` |
| `0x01` | `UNCALIBRATED` |
| `0x02` | `CALIBRATING` |
| `0x03` | `CALIBRATED` |

`calib_state` 是唯一标定状态来源，不再在 status 中重复 CALIBRATED bit。
`CALIBRATED` 不代表所有 VALID 必然置 1；VALID 仍反映当前样本可用性。

规则：

- 未置某 VALID 时，该 component 的数值仅作占位，Host 不使用；数值 0 本身不是 invalid；
- `TILT_VALID=1` 表示 roll 和 pitch 同时可用；
- `SATURATED=1` 时，受影响 component 的 VALID 必须清 0；
- `SENSOR_FAULT=1` 不强制所有 VALID 清零，但 MCU 必须只保留仍有独立证据证明可用的 component；
- Host 只有在 `TILT_VALID && YAW_VALID` 时才把完整 RPY 转成 orientation quaternion。

### 12.5 acceleration 语义

加速度包含重力，是标准 IMU specific-force measurement。机器人水平静止且轴向映射正确时：

```text
accel_x ≈ 0
accel_y ≈ 0
accel_z ≈ +9807 mm/s²
```

Host/EKF 可通过配置选择不读取或不融合 accel。禁止在同一 profile 下静默改成去重力线性加速度。

### 12.6 freshness 与时间戳

MCU 每个 IMU component 默认 validity timeout 为 120 ms；Host 整条 IMU_STATE stream stale
timeout 为 200 ms。二者不是同一概念。

`stamp_ms` 尽可能表示本组样本采集完成时间，与 BASE_STATE、SYSTEM_STATE 和超声使用同一
MCU 单调时钟，并按 uint32 自然回绕。

P5 不分配 `TIME_SYNC` frame。时间映射必须由 Host 利用 boot_id、MCU stamp 和本机
到达时间估计，不得假设 MCU `stamp_ms` 已与 ROS/system wall clock 同步。

Host 不直接把 UDP 到达时间写进 ROS header。Host 必须：

1. 根据 boot_id 建立当前 MCU 时钟 epoch；
2. unwrap uint32 `stamp_ms`；
3. 用本机接收时间样本估计 MCU→Host steady-clock offset，并抑制排队延迟离群值；
4. 将 steady time 映射到 ROS clock；
5. 保证同一 MCU epoch 内输出时间单调不倒退；
6. boot_id 变化、stamp 非法回退或 mapping stale 时重新初始化；
7. mapping 尚未建立时暂不向 EKF发布，而不是伪造采样时间。

IMU_STATE 本身不含 boot_id。SYSTEM_STATE stale 或 reboot 未重新确认期间，Host 不得把 IMU
包关联到旧 epoch。

### 12.7 ROS 发布

- `/imu/data_raw`：发布 angular velocity 与含重力 acceleration，orientation 标记 unavailable；
- `/imu/data`：`TILT_VALID && YAW_VALID` 时按规定 RPY 生成 quaternion；任一缺失时
  orientation 标记 unavailable；
- 未完成实测 covariance 标定时，对应 covariance 必须标记 unknown/unavailable，禁止用全 0
  冒充完美测量；
- EKF 可按产品配置选择融合 orientation、gyro、accel 中的任意子集。

IMU fault/stale 不自动清 control session，也不单独触发 MCU hard stop；Host 停止无效测量，
并由定位质量策略决定 Mapping/Localization/Nav2 是否继续。

---

## 13. 四路 ULTRASONIC_STATE (`0x03`)

### 13.1 固定几何

所有位置以 `base_link` 原点为基准，单位 mm；角度从 +x 起，逆时针为正。四个传感器的
测距声学原点位于半径 200 mm 的圆上，并沿所在半径向外探测：

| 传感器 | 位置 | alpha | `(x_i,y_i)` mm |
|---|---|---:|---:|
| `US0` | 正前 | `0°` | `(200, 0)` |
| `US1` | 右前 | `-60°` | `(100, -173)` |
| `US2` | 右后 | `-120°` | `(-100, -173)` |
| `US3` | 正后 | `180°` | `(-200, 0)` |

整数坐标是 200 mm 圆的毫米级近似；安全计算的规范几何中，US1/US2 均为
`y=-100√3≈-173.205 mm`。固件必须在一个集中配置表中定义，禁止分散硬编码不同版本。

该布局覆盖前方、右侧和后方，不覆盖左前、正左、左后。MCU 只对实际四路覆盖区提供
近距离安全；左侧盲区由 Host LiDAR、collision monitor 和 motion gate 负责。Host 外部感知
stale/故障时必须 fail-closed 发送 STOP。四路超声不是 360°安全证明。

### 13.2 P5 25 B wire layout

```text
type = 0x03
len  = 0x0019
payload = 25 B
完整帧 = 35 B
默认发送频率 = 20 Hz
```

| Offset | 长度 | 字段 | 类型 | 单位 | 语义 |
|---:|---:|---|---|---|---|
| 0 | 4 | `stamp_ms` | uint32 LE | ms | 最近完整四路 snapshot 完成时间 |
| 4 | 2 | `distance_0` | uint16 LE | mm | US0 |
| 6 | 2 | `distance_1` | uint16 LE | mm | US1 |
| 8 | 2 | `distance_2` | uint16 LE | mm | US2 |
| 10 | 2 | `distance_3` | uint16 LE | mm | US3 |
| 12 | 1 | `valid_mask` | uint8 | bits | 本次可信测量 |
| 13 | 1 | `active_mask` | uint8 | bits | 当前平移/旋转所需通道 |
| 14 | 1 | `warning_mask` | uint8 | bits | 当前平移/旋转 warning |
| 15 | 1 | `stop_mask` | uint8 | bits | 平移/旋转 stop latch |
| 16 | 1 | `hard_stop_mask` | uint8 | bits | 固定 hard stop |
| 17 | 1 | `fault_mask` | uint8 | bits | 已确认通道故障 |
| 18 | 1 | `safety_state` | uint8 | — | P4.4 safety_state enum |
| 19 | 2 | `forward_limit` | uint16 LE | mm/s | 超声层纯前进上限 |
| 21 | 2 | `reverse_limit` | uint16 LE | mm/s | 超声层纯后退幅值上限 |
| 23 | 2 | `rotation_limit` | uint16 LE | mrad/s | 超声层纯旋转幅值上限 |

所有 mask：

```text
bit0=US0, bit1=US1, bit2=US2, bit3=US3
bit4..bit7=0
```

接收端在使用前执行 `mask &= 0x0F`。P5 payload 中不存在 `distance_4/5` 兼容槽。

### 13.3 距离、valid 与 fault

距离是传感器声学原点到障碍表面的滤波距离。有效值范围是
`0..US_MAX_DISTANCE`（两端包含）。无回波、超过最大可信距离或其他无效结果统一
填 `0xFFFF`；0 是极近距离，不得用作 invalid。

一致性规则：

```text
valid_i=1  → 0 <= distance_i <= US_MAX_DISTANCE
valid_i=0  → distance_i == 0xFFFF
```

违反该关系的整帧为 semantic-invalid，Host 丢弃且不刷新 ultrasonic last-valid。

`valid_mask` 与 `fault_mask` 不再互为补码：

- `valid_mask`：该通道最新测量在发帧时刻仍 fresh，且通过本次范围、回波、
  跳变和串扰等 per-sample 检查；
- `fault_mask`：连续异常或通信/stale 规则确认该通道不可正常工作；
- 单次无回波、超范围、异常跳变立即清 valid，但不会立即置 fault；
- 当前 invalid 通道不得继续使用旧距离，所有依赖该通道证明安全的运动立即禁止；
- 连续 `US_FAULT_CONFIRM_COUNT`（默认 3）次异常，或年龄达到
  `US_VALID_TIMEOUT`（默认 200 ms）时置 fault；比较固定为
  `age_ms >= US_VALID_TIMEOUT`；
- fault 存在期间，新测量若通过 per-sample 检查仍立即置 valid；因此恢复
  debounce 期间允许 `valid_i=1 && fault_i=1`；
- 连续 `US_RECOVER_COUNT`（默认 5）个正常新测量后清 fault。

安全仲裁中通道健康的必要条件是：

```text
channel_healthy_i = valid_i && !fault_i
```

恢复 debounce 中那些 `valid=1,fault=1` 的样本可用于诊断和恢复计数，但在 fault
清除前不得用它单独证明运动安全。所有“连续 N 次”只由该通道新完成的
底层测量更新计数，重发同一 snapshot/telemetry 不计数；中间出现相反结果时
对应连续计数立即清零。

### 13.4 采样时序

允许把无串扰的传感器分组并发触发，但每一种并发组合必须有真实硬件串扰测试证据；否则
四路依次触发。组间隔满足：

```text
t_gap_s >= 2*d_max_m/c_m_s + t_guard_s
```

默认 `d_max=2 m`、`t_guard>=2 ms` 时，`t_gap≈14 ms`。四路顺序采样完整周期约 56 ms，
因此 20 Hz telemetry 频率不等于每个通道都恰好 20 Hz 更新；允许发送最近 coherent snapshot，
但每路必须满足当前 `US_VALID_TIMEOUT`（默认 200 ms）的 freshness，且 `stamp_ms` 表示
该 snapshot 最后一个通道完成的时刻。
每路 freshness 仍按 MCU 内部的该路实际采样时刻计算，不得用 snapshot 的统一
`stamp_ms` 把较早通道伪装成更新。`valid_mask/fault_mask` 是帧发送时刻的判定。

禁止用重复发送的 frame 频率掩盖单通道 stale。

### 13.5 接近速度与单位

安全计算统一使用：

```text
vx_mm_s
wz_rad_s = wz_mrad_s / 1000.0
x_i_mm, y_i_mm
alpha_i_rad = alpha_i_deg * π / 180
```

传感器位置处速度：

```text
v_sensor_x_mm_s = vx_mm_s - wz_rad_s * y_i_mm
v_sensor_y_mm_s =             wz_rad_s * x_i_mm
```

探测方向与接近速度：

```text
n_i = (cos(alpha_i_rad), sin(alpha_i_rad))

v_close_i_mm_s = max(
    0,
    v_sensor_x_mm_s*cos(alpha_i_rad)
  + v_sensor_y_mm_s*sin(alpha_i_rad)
)
```

禁止直接把 `wz_mrad_s*y_mm` 相乘而漏掉 `/1000`。
速度投影和制动距离的中间计算必须使用至少 float64 或经过溢出证明的
64-bit 定点实现，禁止在 16/32-bit 整数中直接计算 `v*v`。

MCU 对新 requested twist 和当前 actual twist 分别计算接近速度：

```text
v_close_req_i
v_close_actual_i
v_close_eval_i = max(v_close_req_i, v_close_actual_i)
```

本节 `vx_requested/wz_requested` 固定指“当前合法 CMD_VEL raw 经过
MAX_LINEAR_SPEED/MAX_ANGULAR_SPEED 幅值 clamp 后、进入超声层之前”的目标；不得使用
上一周期 `vx_applied/wz_applied` 代替。若超声前还有加速度或其他层会进一步减小目标，
可取更保守的 clamp 后 raw 计算；任何前置层都不得把送入超声计算的 closing speed 增大。
`vx_actual/wz_actual` 来自当前有效编码器估计；编码器无效时由全局故障 gate 停车，
不得把 actual 默认为 0 后继续授权。

分类和停车判定使用 `v_close_eval_i`，避免命令降低但机器人尚未减速时低估
制动距离。平移相关性定义为：

```text
translation_required_i = (v_close_req_i > 0)
                      || (v_close_actual_i > v_epsilon)
```

`v_epsilon` 默认 20 mm/s，只抑制 actual 速度估计的零点噪声。任何可在 wire 中表示的
非零 requested closing speed 都必须触发所需通道，不得用该 epsilon 建立命令安全死区。
浮点实现可消除由理论零点积产生的机器舍入残差，但该容差不得吞掉 1 mm/s 命令能产生的
真实正 closing speed。

由于四个声学原点和波束方向都严格沿同一半径，上述点积公式对纯旋转的
径向接近分量为 0。这不等于旋转安全。只要 `wz_requested != 0`，或
`abs(wz_actual) > wz_epsilon`，
四个实际超声通道都为 `rotation_required`，并按第 13.6 节的独立旋转阈值判定。
`wz_epsilon` 默认 20 mrad/s，也只用于抑制 actual 角速度估计的零点噪声；任何非零
requested 旋转都不得绕过通道健康检查和旋转阈值。实际噪声低于它时仍受不依赖
active_mask 的 hard stop 保护。

```text
required_i = translation_required_i || rotation_required_i
active_i   = required_i
```

`active_mask` 不依赖 valid/fault；因此所需通道当前不健康时，active bit 仍为 1。
对任一 `active_i && !channel_healthy_i`，MCU 必须 fail-closed 使该 requested motion 的
超声缩放系数为 0。Host 仍不得把 `active_mask=0` 解读为 360° 安全。

### 13.6 warning、stop、旋转与 hard stop

对 healthy 且 translation-required 的通道，统一用秒和毫米计算：

```text
t_delay_s = t_delay_ms / 1000.0

d_stop_i_mm = v_close_i_mm_s^2 / (2*a_brake_mm_s2)
              + v_close_i_mm_s*t_delay_s
              + d_margin_mm

d_warning_i_mm = d_stop_i_mm + d_buffer_mm
```

默认参数：

```text
a_brake    = 800 mm/s²
t_delay    = 120 ms
d_margin   = 150 mm
d_buffer   = 300 mm
d_hard_stop = 150 mm
d_hysteresis = 150 mm
rotation_warning = 350 mm
rotation_stop = 200 mm
near_max_wz = 200 mrad/s
```

其中 `v_close_i` 在分类时取 `v_close_eval_i`。状态判定：

- `distance_i <= d_warning_i`：当前 `warning_i=1`；
- 同一通道连续 `US_STOP_CONFIRM_COUNT`（默认 2）个新 healthy 测量
  `distance_i <= d_stop_i`：锁存 `stop_i=1` 并使当前命令失效；
- 该通道不再 translation-required，或一个新测量高于 `d_stop_i`时，未锁存的
  stop-confirm counter 清零。

独立旋转规则保留 P4.4 的近障碍保护：

- `wz_requested != 0` 或 `abs(wz_actual) > wz_epsilon` 时，任一通道
  `distance_i <= rotation_warning`
  即置该通道 warning，并使 `abs(wz_ultrasonic) <= near_max_wz`；
- 同一通道连续 `US_STOP_CONFIRM_COUNT` 个新 healthy 测量
  `distance_i <= rotation_stop`，锁存该通道 stop 并禁止旋转；
- 四路中任一所需通道不 healthy 时禁止旋转；
- 对混合 `vx,wz`，旋转限制转换为整体缩放系数，不得只截断 `wz` 而暗中
  改变命令曲率。

平移动态 stop-confirm counter、旋转 stop-confirm counter 及其 latch/release counter
必须按通道、按原因独立维护，不得用“一次平移越界 + 一次旋转越界”拼成连续两次。
wire `stop_mask` 是两种内部 latch 的按位 OR；同一通道只有两种原因都解除后才清该 bit。

hard stop 规则：

- 任意一次 per-sample valid 距离 `<=d_hard_stop`，不论 active/fault，立即锁存
  `hard_stop_i=1`，将安全仲裁目标 `vx_applied/wz_applied` 置 0 并请求最大安全减速；
- `hard_stop_mask` 不受 active_mask 限制，已锁存 bit 不因后续 invalid 而清除。

`warning_mask` 是当前条件位，`stop_mask/hard_stop_mask` 是带滞回的锁存位。
每个内部锁存原因分别记录触发时对应的 `d_latch_i`（动态 d_stop、rotation_stop 或
d_hard_stop）；同一原因在锁存期间再次以更大的阈值触发时，`d_latch_i` 更新为较大值，
不得降低。解除一个内部锁存原因必须同时满足：

1. 该通道已 `channel_healthy=1`；
2. 连续 `US_RECOVER_COUNT`（默认 5）个新测量严格满足
   `distance_i > d_release_i`，其中 `d_release_i` 是触发阈值 `d_latch_i`、当前仍
   translation-required 时的 `d_stop_i_current`、当前仍 rotation-required 时的
   `rotation_stop`三者中的最大适用值，再加 `d_hysteresis`；
3. 任一 invalid/fault/距离不满足都使该 release counter 归零。

解除后 MCU 不恢复内部缓存命令；但 active session
下下一帧 seq 更新、通过全部校验的 CMD_VEL 可立即生效，因此 Host 50 Hz
周期目标可以自动恢复。解除不要求额外 STOP handshake，也不重建 session。

### 13.7 动态限速与字段语义

MCU 是四路超声安全的最终执行 owner。Host 只能更严格，不能放宽 MCU 结果。

对于待执行 twist，MCU 求 `s∈[0,1]` 的最大允许缩放上界。对每个 healthy
translation-required 通道，要求：

```text
d_stop_i(s * v_close_req_i) <= distance_i
```

若 `v_close_req_i=0`，该通道不对 requested 缩放产生除数；actual 运动仍参与
warning/stop 并促使系统减速。若即使 `s=0` 也无法满足上式（例如
`distance_i < d_margin`），该通道的上界直接取 0。旋转限制转换为：

```text
s_rotation = rotation_limit / abs(wz_requested)   # wz_requested != 0
```

`wz_requested=0` 时对 requested twist 取 `s_rotation=1`；actual 旋转仍按实测值参与
warning/stop。`US_WZ_EPSILON` 不得用于跳过非零 requested 旋转。

最终 `s` 不得大于任一平移制动上界或 `s_rotation`，并 clamp 到 `[0,1]`。
MCU 可更保守，但不得超过该上界。对两个分量使用同一 `s` 以保持曲率：

```text
vx_ultrasonic = s * vx_requested
wz_ultrasonic = s * wz_requested
```

之后再与驱动、电机、watchdog 和其他 MCU 限制取更严格结果。任一 stop/hard-stop
锁存，或任一所需通道不 healthy 时 `s=0`。`warning_mask!=0` 表示接近预警区，
不必然表示此刻已经限速；只有超声计算结果真正严于输入目标时才置
`ULTRASONIC_LIMITED`。
因所需通道不 healthy 而 `s=0` 时，置 BASE_STATE `ULTRASONIC_STOP`、
`safety_state=OBSTACLE_STOP`；`stop_mask` 仍只表示距离/旋转阈值触发的 latch，可以为 0，
原因由 `active_mask & (~valid_mask | fault_mask) & 0x0F` 定位。

三个 limit 字段是超声层对三种纯运动的非负幅值上限：

- `forward_limit`：`wz=0,vx>=0`；
- `reverse_limit`：`wz=0,vx<=0` 的 `abs(vx)`；
- `rotation_limit`：`vx=0` 时 `abs(wz)`，对正负旋转取更严格值。

它们使用当前距离/健康/锁存状态，并假设“从静止开始的候选纯运动”求解；
不把当前混合 requested/actual twist 直接填入这三个字段。平移 limit 不得超过
解 `d_stop(v)<=distance` 得到的上界；rotation limit 按 rotation warning/stop 和
`near_max_wz` 求得。

`0` 表示该纯运动被超声层禁止；无超声约束时填写 MCU 当前配置的机械最大值，不使用
`0xFFFF` 表示“无限”。这些字段是 telemetry 摘要，不是 Host 绕过 MCU 仲裁的授权。
将浮点/高精度上界写入整数 limit 字段时必须向下取整；将缩放后的有符号
`vx/wz` 写入应用目标时向 0 取整，不得因四舍五入超过安全上界。

左侧盲区不由这三个数证明安全；正式产品仍必须通过 Host 外部 motion gate。

---

## 14. 参数配置与回读

### 14.1 SET_PARAM (`0x10`)

沿用 P4.4 10 B layout：

| Offset | 长度 | 字段 | 类型 |
|---:|---:|---|---|
| 0 | 2 | `transaction_id` | uint16 LE，按 active session 派生，非 0 |
| 2 | 2 | `param_id` | uint16 LE |
| 4 | 1 | `value_type` | 0=int32，1=uint32，2=float32 IEEE-754 binary32 |
| 5 | 1 | `persist` | 0=RAM，1=验证后写入非易失存储 |
| 6 | 4 | `value` | 按 value_type 解释，little-endian |

设置只允许在 active session 存在、`mode=IDLE,state=IDLE`、MCU 内部连续至少
100 ms 确认 `|vx_actual|<=20 mm/s && |wz_actual|<=20 mrad/s`、且无参数写保护
故障时进行。对 SET_PARAM 和 GET_PARAM，`transaction_id` 必须严格等于：

```text
transaction_id = active_session_id XOR request_envelope_seq
```

XOR 在 uint16 上进行。若结果为 0 或已在当前 active session 的 SET/GET 事务中
使用，Host 必须按第 3.2 节跳到另一个仍为 newer 的 request seq，不得发送
该冲突值。如果无法在 newer 半窗内找到未使用非零 ID，Host 必须停车并建立
新 session，不得复用 ID。这条公式使旧 session 的迟到 SET/GET 无法在新
active session 通过校验。
收到的 transaction_id 与公式不匹配时 NACK `SESSION_MISMATCH`，`detail=0`。

`transaction_id` 在当前 active session 内必须非 0 且不复用，Host 一次
只允许一个未完成的 SET/GET 参数事务。MCU 也必须拒绝同一 active session
内用已完成 transaction_id 发起的不同事务；只有完全相同 type/seq/payload
才是合法重发。ID 复用冲突返回 NACK `INVALID_VALUE`，`detail=0`（transaction_id
的 payload offset）。

`persist` 只允许 0 或 1；float32 的 NaN/±Inf 一律非法。MCU 必须先校验
type/range/与其他参数的组合关系，再原子地应用。运动中或任一校验失败时
NACK 且有效值不变。`persist=1` 时只有非易失写入和回读验证都成功后才
应用并 ACK；失败时回滚到原有 RAM/非易失值并 NACK `PERSIST_FAILED`。
成功后发送 PARAM_REPORT 回读实际值。

参数请求的错误映射固定为：未知 `param_id` → `INVALID_VALUE,detail=2`；不支持或
不匹配的 `value_type` → `INVALID_VALUE,detail=4`；非法 `persist` →
`INVALID_VALUE,detail=5`；单值范围或组合约束失败 → `PARAM_RANGE,detail=param_id`；
不满足 SET 的停车/mode/state 条件 → `INVALID_STATE`。这些检查不得被实现自由映射成
`INTERNAL_ERROR`。参数写保护故障活动时返回 `FAULT_ACTIVE`，`detail` 为当前阻止的
`fault_code`。

### 14.2 GET_PARAM (`0x13`)

| Offset | 长度 | 字段 | 类型 |
|---:|---:|---|---|
| 0 | 2 | `transaction_id` | uint16 LE，同上述派生公式，非 0 |
| 2 | 2 | `param_id` | uint16 LE |

GET 也要求 active session，并遵守上述单一未完成参数事务规则。GET 只读当前生效值，
不要求 `mode=IDLE` 或机器人停稳，可在任意 mode/state 查询。MCU 接受后
ACK，随后发送匹配 transaction_id 的 PARAM_REPORT；未知 param_id NACK。
发送 SET/GET 前 Host 记录 PARAM_REPORT seq 基线，只接受 seq 更新且
transaction_id/param_id/value_type 匹配的 report。ACK 和 report 可乱序到达，Host
缓存先到者，收齐两者才完成；NACK 则立即失败。

### 14.3 PARAM_REPORT (`0x11`)

| Offset | 长度 | 字段 | 类型 | 含义 |
|---:|---:|---|---|---|
| 0 | 2 | `transaction_id` | uint16 LE | 对应 SET/GET；主动报告时为 0 |
| 2 | 2 | `param_id` | uint16 LE | 参数编号 |
| 4 | 1 | `value_type` | uint8 | 同 SET_PARAM |
| 5 | 1 | `flags` | uint8 mask | bit0=PERSISTED，其余 0 |
| 6 | 4 | `value` | 4 bytes | MCU 实际生效值 |

`PERSISTED=1` 表示该当前有效值与已验证的非易失值一致，下次正常启动会恢复它。
RAM-only 覆盖值填 0。Host 收到 ACK 但在 200 ms 内未收到匹配的 PARAM_REPORT
时，重发原 SET/GET 事务，不得自行假定参数值。
`transaction_id=0` 只用于 MCU 主动报告启动加载或内部变化后的值，发送时机可选；
Host 不得用它完成任何有非零 transaction_id 的 SET/GET 事务。

### 14.4 参数及默认值

P4.4 的底盘参数 ID 保持，P5 明确它们均使用 `uint32`；速度/加速度/
减速度填非负幅值：

| param_id | 名称 | 类型/单位 | 默认/范围 |
|---:|---|---|---|
| `0x0001` | `WHEEL_BASE` | uint32 mm | 经标定的硬件配置/硬件安全范围 |
| `0x0002` | `LEFT_WHEEL_RADIUS` | uint32 μm | 同上 |
| `0x0003` | `RIGHT_WHEEL_RADIUS` | uint32 μm | 同上 |
| `0x0004` | `LEFT_TICKS_PER_REV` | uint32 tick/rev | 同上 |
| `0x0005` | `RIGHT_TICKS_PER_REV` | uint32 tick/rev | 同上 |
| `0x0006` | `MAX_LINEAR_SPEED` | uint32 mm/s | 同上 |
| `0x0007` | `MAX_ANGULAR_SPEED` | uint32 mrad/s | 同上 |
| `0x0008` | `MAX_ACCEL` | uint32 mm/s² | 同上 |
| `0x0009` | `NORMAL_DECEL` | uint32 mm/s² | 同上 |
| `0x000A` | `QUICK_STOP_DECEL` | uint32 mm/s² | 同上 |

表中“硬件安全范围”必须固化在对应 hardware revision 的 MCU 配置中，超出时
NACK `PARAM_RANGE`；不能因文档未写某一机型的数值就接受任意 uint32。

P5 的超声、Camera 和 IMU 参数：

| param_id | 名称 | 类型/单位 | 默认 | 允许范围 |
|---:|---|---|---:|---:|
| `0x0010` | `US_MAX_DISTANCE` | uint32 mm | 2000 | 200..5000 |
| `0x0011` | `US_HARD_STOP_DISTANCE` | uint32 mm | 150 | 50..1000 |
| `0x0012` | `US_BRAKE_DELAY` | uint32 ms | 120 | 0..1000 |
| `0x0013` | `US_BRAKE_DECEL` | uint32 mm/s² | 800 | 100..5000 |
| `0x0014` | `US_MARGIN` | uint32 mm | 150 | 0..2000 |
| `0x0015` | `US_WARNING_BUFFER` | uint32 mm | 300 | 0..3000 |
| `0x0016` | `US_RELEASE_HYSTERESIS` | uint32 mm | 150 | 0..2000 |
| `0x0017` | `US_VALID_TIMEOUT` | uint32 ms | 200 | 50..1000 |
| `0x0018` | `US_ROT_WARNING_DISTANCE` | uint32 mm | 350 | 50..3000 |
| `0x0019` | `US_ROT_STOP_DISTANCE` | uint32 mm | 200 | 50..2000 |
| `0x001A` | `US_NEAR_MAX_WZ` | uint32 mrad/s | 200 | 0..5000 |
| `0x001B` | `US_V_EPSILON` | uint32 mm/s | 20 | 0..50 |
| `0x001C` | `US_FAULT_CONFIRM_COUNT` | uint32 samples | 3 | 1..20 |
| `0x001D` | `US_RECOVER_COUNT` | uint32 samples | 5 | 1..50 |
| `0x001E` | `US_STOP_CONFIRM_COUNT` | uint32 samples | 2 | 1..10 |
| `0x001F` | `US_WZ_EPSILON` | uint32 mrad/s | 20 | 0..50 |
| `0x0020` | `CAMERA_LEVEL_PULSE` | uint32 μs | hardware config | servo safe range |
| `0x0021` | `CAMERA_DOWN_PULSE` | uint32 μs | hardware config | servo safe range |
| `0x0022` | `CAMERA_SETTLE_MS` | uint32 ms | 1000 | 100..10000 |
| `0x0023` | `IMU_COMPONENT_TIMEOUT` | uint32 ms | 120 | 20..1000 |

`US_V_EPSILON` 与 `US_WZ_EPSILON` 只作用于 actual 速度估计的零点噪声；它们不得
把任何非零 requested 运动从超声 required/active 判定中排除。

Camera pulse 没有通过硬件安全范围校验时，Camera capability 必须关闭。安全参数之间还必须满足：

```text
US_HARD_STOP_DISTANCE <= US_ROT_STOP_DISTANCE < US_ROT_WARNING_DISTANCE <= US_MAX_DISTANCE
0 < MAX_LINEAR_SPEED <= 32767
0 < MAX_ANGULAR_SPEED <= 32767
0 < US_BRAKE_DECEL <= QUICK_STOP_DECEL
US_VALID_TIMEOUT >= 一个完整采样周期
US_NEAR_MAX_WZ <= MAX_ANGULAR_SPEED
US_MARGIN + US_WARNING_BUFFER <= US_MAX_DISTANCE
d_warning(MAX_LINEAR_SPEED) <= US_MAX_DISTANCE
NORMAL_DECEL <= QUICK_STOP_DECEL
```

`d_warning(MAX_LINEAR_SPEED)` 使用第 13.6 节公式和当前待提交的组合参数计算。
任一 SET 使上述组合关系失效时，整个单参数事务 NACK 且不改变旧值。

参数默认值是出厂初值，不替代干燥、湿滑、不同载荷和电压条件下的实车制动标定与验收。

---

## 15. CLEAR_FAULT (`0x12`)

沿用 P4.4 的 6 B 长度，但 P5 为了能唯一地清除 SYSTEM_STATE 中的锁存故障，
对 `fault_mask` bit 语义作明确 delta；它不再直接复制 BASE_STATE `status_flags`：

| Offset | 长度 | 字段 | 类型 | 规则 |
|---:|---:|---|---|---|
| 0 | 4 | `fault_mask` | uint32 LE | P5 锁存故障清除位 |
| 4 | 2 | `confirm_code` | uint16 LE | 按 active session 和 request seq 派生 |

| Bit | 对应锁存故障 |
|---:|---|
| 0 | `FAULT_MOTOR_LEFT` |
| 1 | `FAULT_MOTOR_RIGHT` |
| 2 | `FAULT_ENCODER_LEFT` |
| 3 | `FAULT_ENCODER_RIGHT` |
| 4 | `FAULT_OVERCURRENT` |
| 5 | `FAULT_UNDERVOLTAGE` |
| 6 | `FAULT_OVERVOLTAGE` |
| 7 | `FAULT_OVERTEMP` |
| 8 | `FAULT_ESTOP` |
| 9 | `FAULT_INTERNAL` |
| 10 | `FAULT_WATCHDOG_RESET` |
| 11..31 | Reserved，必须为 0 |

`confirm_code` 必须严格等于：

```text
confirm_code = 0xA55A XOR active_session_id XOR request_envelope_seq
```

XOR 在 uint16 上进行。它保留 6 B payload 长度，同时使旧 session 的迟到 CLEAR_FAULT
不能在新 active session 通过校验。重试必须复用原 request seq/payload，因此也复用
原 confirm_code。公式不匹配时 NACK `SESSION_MISMATCH`，`detail=0`。

P4 固定 confirm `0xA55A` 在 P5 中是 legacy 保留值，永远不得作为合法 P5 confirm。
如果上述派生结果恰为 `0xA55A`，Host 必须按第 3.2 节跳过该未发送 seq；MCU 即使公式
数值相等也必须 NACK `INVALID_VALUE,detail=4`。因此 P4 CLEAR 帧不能因一次 XOR 巧合
被 P5 接受。

`0xFFFFFFFF` 是唯一例外的 `CLEAR_ALL_LATCHED`，表示选中当前所有活动的锁存故障，
不把 reserved bit 解读为错误。其他 mask 若为 0 或含 reserved bit，NACK `INVALID_VALUE`。
`CLEAR_ALL_LATCHED` 到达时若没有任何活动锁存故障，作为幂等操作 ACK。

命令只允许来自固定 Host，且 active session 存在、`state` 为 `IDLE/PAUSED/ERROR`
之一、MCU 内部连续至少 100 ms 确认
`|vx_actual|<=20 mm/s && |wz_actual|<=20 mrad/s`。不要求当前 mode 必须已成功转到
IDLE，否则会产生“关键故障使 state=ERROR，但 ERROR 又无法清故障”的死锁。
清除是原子的：

1. MCU 先遍历所有选中项；
2. 已经不 active 的选中项视为幂等成功；
3. 任一 active 项的底层物理/自检条件仍存在时，不清任何项，NACK
   `FAULT_ACTIVE`，`detail` 填最低编号的阻止 bit index；
4. 全部选中项均可清时一次性清除并 ACK；ACK `detail=0`。

清除后若已无任何强制 ERROR 的故障：当前 `mode=IDLE` 时立即回到
`state=IDLE`；当前 mode 非 IDLE 时保持 ERROR 和零速，直到 Host 用新 session
接管，此时按第 5.4 节进入 PAUSED，然后重新 MODE_COMMAND。

急停需要先物理释放，驱动保护需要先完成硬件允许的复位，电源/温度/
过流需要先回到带硬件滞回的安全范围，INTERNAL 需要自检已通过。命令只清除
软件 latch，不执行绕过物理条件的“强制恢复”。

P5 自动恢复故障不要求 CLEAR_FAULT；关键锁存故障按第 7.5 节处理。

---

## 16. ACK/NACK 与事务规则

### 16.1 统一 8 B payload

ACK (`0x7E`) 与 NACK (`0x7F`) 使用相同 layout：

| Offset | 长度 | 字段 | 类型 | 含义 |
|---:|---:|---|---|---|
| 0 | 1 | `request_type` | uint8 | 被响应的命令 type |
| 1 | 1 | `result_code` | uint8 enum | ACK 固定 0；NACK 为错误码 |
| 2 | 2 | `request_seq` | uint16 LE | 原请求 envelope seq |
| 4 | 2 | `context_id` | uint16 LE | session_id、transaction_id 或 0 |
| 6 | 2 | `detail` | uint16 LE | 命令相关目标/param/error detail |

`context_id`：

| request | context_id | detail（成功时） |
|---|---|---|
| MODE_COMMAND | session_id | mode |
| CAMERA_COMMAND | session_id | target |
| SET_PARAM | transaction_id | param_id |
| GET_PARAM | transaction_id | param_id |
| CLEAR_FAULT | 校验该请求时的 active session_id | 0 |

请求 payload 过短、无法安全取出 context 时 `context_id=0`。不得为了生成 NACK
而越界读取请求 payload。CLEAR_FAULT 虽不显式携带 session_id，但其 confirm 通过后
ACK/NACK 必须在 `context_id` 回填该 active session；无 active session 或 confirm/binding
尚未通过时为 0。Host 必须同时匹配该 context，防止旧 session 的迟到 CLEAR 响应
完成新事务。

### 16.2 result_code

| 值 | 名称 |
|---:|---|
| `0x00` | `ACCEPTED` |
| `0x01` | `INVALID_LENGTH` |
| `0x02` | `INVALID_VALUE` |
| `0x03` | `SESSION_REQUIRED` |
| `0x04` | `SESSION_MISMATCH` |
| `0x05` | `STALE_SEQUENCE` |
| `0x06` | `INVALID_STATE` |
| `0x07` | `UNSUPPORTED_CAPABILITY` |
| `0x08` | `BUSY` |
| `0x09` | `PARAM_RANGE` |
| `0x0A` | `PERSIST_FAILED` |
| `0x0B` | `FAULT_ACTIVE` |
| `0x0C` | `UNSUPPORTED_TYPE` |
| `0x0D` | `INTERNAL_ERROR` |
| `0x0E` | `SEQ_CONFLICT` |
| `0x0F` | `UNSUPPORTED_VERSION` |

ACK 的 `result_code` 必须为 0；NACK 必须非 0。未知 result_code 保留 raw 并按失败处理。

NACK `detail` 必须按下表填写，不得由 Host/MCU 各自自由解释：

| result_code | detail |
|---|---|
| `INVALID_LENGTH` | 实际收到的 payload `len` |
| `INVALID_VALUE` | MODE/Camera 填非法 enum raw；CLEAR_FAULT 含 reserved bit 时填最低非法 bit index、mask=0 时填 `0xFFFF`；其他填首个非法字段的 payload offset |
| `SESSION_REQUIRED` | 0 |
| `SESSION_MISMATCH` | 请求 payload 中的 session_id；无该字段时为 0 |
| `STALE_SEQUENCE/SEQ_CONFLICT` | 0（request_seq 已在独立字段） |
| `INVALID_STATE` | `(mode << 8) + state` |
| `UNSUPPORTED_CAPABILITY` | 所需 capability bit index |
| `BUSY` | 当前未完成的 request type；无可用 type 时为 0 |
| `PARAM_RANGE/PERSIST_FAILED` | param_id |
| `FAULT_ACTIVE` | CLEAR_FAULT 填最低编号的阻止 bit index；其他命令填当前阻止的 fault_code |
| `UNSUPPORTED_TYPE/INTERNAL_ERROR` | 0；详情进 diagnostics |
| `UNSUPPORTED_VERSION` | 收到的 version raw |

### 16.3 哪些帧回复

以下低频命令必须 ACK/NACK：

```text
SET_PARAM
GET_PARAM
CLEAR_FAULT
MODE_COMMAND
CAMERA_COMMAND
```

以下不逐帧 ACK：

```text
CMD_VEL
BASE_STATE
ULTRASONIC_STATE
DEVICE_INFO
SYSTEM_STATE
IMU_STATE
PARAM_REPORT
```

第 11 节中“CRC/长度自洽但 version 不支持”和“version 正确但 type 未分配”
的 NACK 是上表的唯一协议层例外。已知 CMD_VEL 的 payload/schema/session 错误
仍不回复 NACK。

### 16.4 重试与幂等

Host 默认等待 ACK/NACK 200 ms；超时后用完全相同的 request seq/payload 最多重发 5 次，
即原始发送加重发最多共 6 次。SET/GET 的 ACK 已到但 PARAM_REPORT 超时也使用同一总重发
预算，不另开 5 次。
MCU 对每个 active-session generation 按 `(request_type,request_seq,payload)` 缓存结果。
这里只缓存已通过 active-session 显式/派生绑定的请求；协议层错误和绑定失败使用
无状态 NACK，不推进 active-session seq/cache。
一条结果只有在“已不属于最近 32 个事务”且“年龄超过 2000 ms”同时满足时
才可淘汰。duplicate 事务只使用新响应 envelope seq 重发完全相同的缓存
ACK/NACK payload，不重复写
Flash、不重启 mode/camera 动作、不重复清故障。相同 type/seq 但 payload
不同时 NACK `SEQ_CONFLICT`；缓存已淘汰的 duplicate 或 old/ambiguous seq NACK
`STALE_SEQUENCE`。

重发预算耗尽后事务失败，Host 不得假定命令已执行；涉及 mode、Camera、参数或故障
状态的后续动作必须保持 fail-closed，直到以新 seq 发起的新事务得到明确确认。

成功 SET/GET 的缓存结果还必须包含当时的 PARAM_REPORT payload。收到该事务
duplicate 时，MCU 先用新 ACK envelope seq 重发缓存的 ACK payload，再用
PARAM_REPORT type 的新 envelope seq
重发相同 report payload；这不重新读取/应用参数。

ACK 的完成边界按命令类型固定为：

- MODE/Camera：只表示已通过校验并接受，最终状态由 SYSTEM_STATE；
- SET_PARAM：表示原子应用，以及要求时的持久化验证已成功；PARAM_REPORT
  是必须的 wire 回读；
- GET_PARAM：表示查询已接受，实际值由 PARAM_REPORT；
- CLEAR_FAULT 的 ACK 表示请求项已按规则完成清除。

---

## 17. ROS2 Host 接口

| Topic | Type | 说明 |
|---|---|---|
| `/base/mode_command` | `std_msgs/msg/UInt8` | Robot Mode 请求 |
| `/base/camera_command` | `std_msgs/msg/UInt8` | Camera target 请求 |
| `/base/state` | `washbot_msgs/msg/BaseState` | BASE_STATE bridge |
| `/base/safety_state` | `std_msgs/msg/UInt8` | MCU safety_state 摘要 |
| `/base/ultrasonic_state` | `washbot_msgs/msg/UltrasonicState` | 四路 P5 状态 |
| `/base/device_info` | `washbot_msgs/msg/DeviceInfo` | DEVICE_INFO |
| `/base/system_state` | `washbot_msgs/msg/SystemState` | MCU Mode State |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | 有效原始 wheel odom |
| `/imu/data` | `sensor_msgs/msg/Imu` | 完整有效 RPY 转 quaternion，frame_id=base_link |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | gyro/含重力 accel，orientation unavailable |
| `/ultrasonic/us0`..`/ultrasonic/us3` | `sensor_msgs/msg/Range` | 四路距离 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | link、frame、session、fault 诊断 |

### 17.1 正式速度链

```text
/cmd_vel_nav
/cmd_vel_task
/cmd_vel_teleop
        ↓
/cmd_vel_selected
        ↓
/cmd_vel_smoothed
        ↓
/cmd_vel_collision_safe
        ↓
/cmd_vel_final
        ↓
base_driver_node
        ↓
CMD_VEL 50 Hz
```

正式产品中只有 `/cmd_vel_final` 可进入 base driver。调试模式可配置 `/cmd_vel`，但不得与正式
链路同时启用。Host 感知、定位、collision monitor 或 motion gate stale 时输出 STOP，不停止
CMD_VEL 周期发送。

### 17.2 Task admission 与 motion gate

```text
task_admission = 任务是否具备开始/继续的前置条件
motion_gate    = 当前时刻速度是否允许通过
```

任务已准入后仍可因障碍、定位、设备身份、状态 stale 或故障关闭 motion gate。
Host TaskState 与 MCU Mode State 独立维护。

---

## 18. 安全与恢复原则

优先级从高到低：

```text
物理急停/硬件联锁
>
驱动器和 MCU 关键保护
>
MCU 四路超声近距离安全
>
Host LiDAR/collision monitor/motion gate
>
Nav2/任务层
```

上层只能增加限制，不能解除更底层限制。

### 18.1 Ultrasonic obstacle stop

障碍触发使当前 CMD 失效但不清 session。解除条件满足后，MCU 不恢复缓存速度；下一帧
seq 更新且合法的周期 CMD_VEL 可生效，因此任务可能自动恢复。该自动恢复是正式语义，
不是隐式旧命令恢复。

### 18.2 左侧盲区

MCU 不声明左侧安全。Host 外部安全链失效时必须 STOP；MCU 仍保留 watchdog 和四路实际
覆盖范围内的独立保护。不得根据 `active_mask=0` 或非零 limit 推导 360°安全。

### 18.3 ODOM_INVALID

单独 ODOM_INVALID：

- 不清 telemetry；
- 不清 control session；
- Host 停止发布/使用无效 wheel odom 及相关 TF；
- 依赖里程计的任务由 Host 阻止；
- 不等同 communication lost。

### 18.4 IMU fault/stale

单独 IMU fault/stale：

- 不清 telemetry/session；
- 不自动 MCU hard stop；
- Host 停止向 EKF 提供对应无效 component；
- 定位质量策略决定是否暂停 Mapping/Nav2。

### 18.5 单坏帧

单个坏帧不直接清 session，但不会刷新 watchdog。持续收不到新的合法 CMD_VEL 最终仍按
soft/hard timeout fail-safe 停车。

---

## 19. Protocol 4.4 → Protocol 5 差异

| 功能 | P4.4 parent | P5 |
|---|---|---|
| wire version | `0x01` | 保持 `0x01` |
| transport | UDP 原则 | 固定 Host `.2:20001`、MCU `.5:20001`、双向源校验 |
| CMD_VEL | 10 B | layout 保持；增加三帧 session 与 mode/source gate |
| BASE_STATE | 64 B | layout 保持 |
| ULTRASONIC_STATE | 六路 29 B | 四路紧凑 25 B，二进制不兼容 |
| 超声 fault | invalid 与 fault 合并 | current-valid 与 confirmed-fault 分离 |
| 超声几何 | 六路圆周 | 四路 0/-60/-120/180°，右半圆+前后 |
| 纯旋转安全 | 独立 350/200 mm 阈值 | 保留阈值；明确不用径向点积的 0 结果代替 |
| BASE status | bit6 无效即故障；23..31 reserved | bit6 只表示 confirmed fault；23..29 分配并发故障位 |
| Robot Mode | 无 | 新增 mode/state 与新 session 切换 |
| DEVICE_INFO | 无 | `0x05/15 B` |
| SYSTEM_STATE | 无 | `0x06/14 B` |
| IMU_STATE | 无 | `0x07/44 B`，完整 RPY |
| SET_PARAM | 10 B，无 session 绑定 | 长度保持，transaction_id 由 active session+seq 派生 |
| GET_PARAM | 无明确 type | `0x13/4 B` |
| PARAM_REPORT | 只有 type | 明确 10 B payload |
| MODE_COMMAND | 无 | `0x14/3 B` |
| CAMERA_COMMAND | 无 | `0x16/3 B`，无反馈状态机 |
| CLEAR_FAULT | 6 B，mask 语义粗略 | 长度保持，P5 锁存故障 bit、session-bound confirm 和原子清除 |
| ACK/NACK | type 已分配、payload 未定义 | 统一 8 B payload 和错误码 |
| hard timeout | 500 ms 停车 | 另清 session、保留 mode；无强制 ERROR 故障时非 IDLE→PAUSED |
| 单坏帧 | 继续通信 | 明确不直接清 session |

---

## 20. Golden vectors

所有向量使用：

```text
wire version = 0x01
little-endian
CRC16-MODBUS
CRC low byte first
```

### 20.1 DEVICE_INFO

```text
seq=0x1234
profile=5.0
firmware=1.2.3
hardware_revision=0x4567
capability_bits=0x0000000B
build_id=0x89ABCDEF

AA 55 01 05 34 12 0F 00
05 00 01 02 03 67 45 0B
00 00 00 EF CD AB 89
A3 9B
```

### 20.2 SYSTEM_STATE

```text
seq=0x2345
boot_id=0x1122
session_id_echo=0x3344
stamp_ms=0x55667788
mode=MANUAL_MAPPING
state=RUNNING
camera_target=LEVEL
camera_state=ACCEPTED_UNVERIFIED
fault_code=0

AA 55 01 06 45 23 0E 00
22 11 44 33 88 77 66 55
01 02 01 04 00 00
6F 44
```

### 20.3 MODE_COMMAND

```text
seq=0x3456, session_id=0x3344, mode=AUTO_WORK

AA 55 01 14 56 34 03 00
44 33 05
D9 97
```

### 20.4 CAMERA_COMMAND

```text
seq=0x4567, session_id=0x3344, target=DOWN

AA 55 01 16 67 45 03 00
44 33 02
33 AE
```

### 20.5 IMU_STATE

```text
seq=0x5678
stamp_ms=0x01020304
roll=100 mrad
pitch=-50 mrad
yaw=1000 mrad
gyro_x/y/z=0
accel_x/y=0
accel_z=9807 mm/s²
status=0x0F (ACCEL|GYRO|TILT|YAW valid)
calib_state=CALIBRATED
temperature=25.00°C

AA 55 01 07 78 56 2C 00
04 03 02 01 64 00 00 00
CE FF FF FF E8 03 00 00
00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00
00 00 00 00 4F 26 00 00
0F 03 C4 09
E1 4F
```

### 20.6 四路 ULTRASONIC_STATE

```text
seq=0x6789
stamp_ms=0x01020304
US0=2000, US1=2000, US2=2000, US3=2000 mm
valid=0x0F, active=0x01
warning/stop/hard_stop/fault=0
safety_state=NORMAL
forward_limit=800 mm/s
reverse_limit=800 mm/s
rotation_limit=500 mrad/s
mechanical pure-motion maxima for this vector=800/800/500

AA 55 01 03 89 67 19 00
04 03 02 01
D0 07 D0 07 D0 07 D0 07
0F 01 00 00 00 00 00
20 03 20 03 F4 01
DB 9F
```

该向量必须是 25 B payload、35 B 完整帧；其中不存在 distance_4/5。

### 20.7 ACK 与 NACK

MODE_COMMAND `seq=0x3456` 被接受：

```text
ACK response seq=0x0100
request_type=0x14
result=ACCEPTED
request_seq=0x3456
context_id=0x3344
detail=0x0005

AA 55 01 7E 00 01 08 00
14 00 56 34 44 33 05 00
A3 DB
```

CAMERA_COMMAND target `0x03` 非法：

```text
NACK response seq=0x0100
request_type=0x16
result=INVALID_VALUE
request_seq=0x4567
context_id=0x3344
detail=0x0003

AA 55 01 7F 00 01 08 00
16 02 67 45 44 33 03 00
78 C9
```

### 20.8 SET_PARAM 与 CLEAR_FAULT 的 session 绑定

active session `0x3344`、request seq `0x0102` 时：

```text
transaction_id = 0x3344 XOR 0x0102 = 0x3246
param_id=US_RECOVER_COUNT (0x001D)
value_type=uint32, persist=0, value=5

AA 55 01 10 02 01 0A 00
46 32 1D 00 01 00 05 00 00 00
F9 B9
```

active session `0x3344`、request seq `0x0203` 时，请求清除
`FAULT_WATCHDOG_RESET` clear bit10：

```text
confirm_code = 0xA55A XOR 0x3344 XOR 0x0203 = 0x941D

AA 55 01 12 03 02 06 00
00 04 00 00 1D 94
FF 3F
```

### 20.9 CMD_VEL handshake STOP

candidate session `0x3344` 的第一帧 STOP，raw/effective `valid_ms=100 ms`：

```text
seq=0x0001
vx=0, wz=0
control_mode=STOP
flags=COMMAND_VALID

AA 55 01 01 01 00 0A 00
44 33 00 00 00 00 64 00
00 01 9A 15
```

该帧只把 handshake count 置 1，并立即使旧运动失效；单独一帧不得激活 session。

### 20.10 BASE_STATE 并发 fault bits

该独立状态向量表示无 active session、电机已关闭，同时存在 IMU fault（bit24）和
overvoltage（bit26）。`status_flags=0x05000000`，因此安全摘要按优先级为
`FAULT_STOP (0x04)`：

```text
seq=0x0200
boot_id=0x1122
session_id_echo=0
cmd_seq_echo=0
stamp_ms=0x01020304
cmd_age_ms=0xFFFF
x/y/yaw=0
全部 command/applied/actual/wheel velocity/ticks=0
control_mode=DISABLE
safety_state=FAULT_STOP
status_flags=0x05000000
battery_mv=30000

AA 55 01 02 00 02 40 00
22 11 00 00 00 00 04 03
02 01 FF FF 00 00 00 00
00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00
00 00 00 00 00 00 00 00
03 04 00 00 00 05 30 75
40 D2
```

### 20.11 GET_PARAM 与 PARAM_REPORT

active session `0x3344`、GET request seq `0x0301`：

```text
transaction_id = 0x3344 XOR 0x0301 = 0x3045
param_id=US_RECOVER_COUNT (0x001D)

AA 55 01 13 01 03 04 00
45 30 1D 00
88 F8
```

匹配的 RAM-only 回读值为 uint32 `5`，PARAM_REPORT seq `0x0201`：

```text
AA 55 01 11 01 02 0A 00
45 30 1D 00 01 00 05 00
00 00 D7 16
```

任何 wire 字段、长度、单位或 enum 变化时，Host codec、MCU codec、测试和全部 Golden
vector 必须在同一变更中更新。

---

## 21. 实现与验收状态

本次规范选择了以下相对旧 prototype 的 breaking changes：

```text
ULTRASONIC_STATE: 29 B → 25 B
IMU_STATE:        36 B → 44 B
ACK/NACK:         明确为 8 B
GET_PARAM:        新增 0x13
BASE status:      bit23..29 分配 P5 并发故障位
SET/GET:          transaction_id 与 active session/request seq 绑定
CLEAR_FAULT:      6 B 长度不变，mask 和 confirm 改为 P5 语义
```

因此任何基于旧 29 B 超声或 36 B IMU 的 Host/MCU 实现，在更新 codec 和测试前不得标记为
“符合本 Protocol 5.0”。历史的编译 PASS 或 prototype PASS 不等于本修订版通过。

正式验收至少包括：

- Host/MCU 对每个 type 的长度、offset、endian 和 CRC 交叉向量；
- wrong peer、坏 CRC、错误长度、duplicate/old/wrap seq；
- `valid_ms` raw 在 0/49/50/300/301/65535 的 clamp 边界，不得因越界 raw 拒绝；
- 新 session 第一帧立即停车、三帧握手、握手失败不恢复、retired
  session 延迟 STOP 不得反向抢占；
- mode IDLE/RUNNING/PAUSED/ERROR/NOT_IMPLEMENTED 全矩阵；
- 多故障同时活动时 fault_code 优先级与 BASE bit 并发完整性，以及强制 ERROR
  不被 takeover/hard-timeout 降级；
- 500 ms hard timeout 与新 session 恢复；
- 四路实际编号、坐标、朝向和串扰；
- 单次 invalid 立即 fail-closed、3 次 fault、5 次恢复、2 次 stop、hard stop 单次触发；
- 纯旋转时四路 required，350/200 mm 旋转预警/停车阈值不被径向点积 0 结果绕过；
- 1 mm/s requested closing speed 与 1 mrad/s requested rotation 仍触发 required/health gate，
  `US_V_EPSILON/US_WZ_EPSILON` 只过滤 actual 零点噪声；
- 干燥、湿滑、不同载荷和电压下的制动参数；
- 左侧 blind-sector Host motion gate stale 测试；
- Camera 无反馈时永不 READY；
- IMU RPY 顺序、正负号、重力方向、stamp rollover/reboot；
- ACK/NACK duplicate 幂等、seq-conflict、参数回读丢失重发、persist 失败，
  以及旧 session 迟到 SET/GET 的派生 ID 拒绝；
- CLEAR_FAULT 位映射、session-bound confirm、旧包拒绝、不可清条件、CLEAR_ALL
  和原子失败；
- 真实机器人全链路，急停随时可用并由现场人员监管。

---

## 22. 允许保留的硬件/标定 TBD

以下项目不改变当前 wire layout，可在正式实车标定中收口：

- Camera LEVEL/DOWN pulse、机械限位和安装方向；
- `camera_settle_ms` 的实机值；
- IMU 型号、量程、内部采样率和 covariance；
- IMU 安装轴映射的实车复核；
- 超声并发触发分组的串扰验证；
- 制动参数最终标定值；
- firmware/hardware revision 的产品编号分配。

以下不再是 TBD：

```text
Host endpoint = 192.168.10.2:20001
MCU endpoint  = 192.168.10.5:20001
wire version  = 0x01
profile       = 5.0
ULTRASONIC_STATE = 0x03 / 25 B / 4 路
IMU_STATE        = 0x07 / 44 B / roll+pitch+yaw
SYSTEM_STATE     = 0x06 / 14 B
Mode change      = new session
hard timeout     = 500 ms / clear session / keep mode
Camera feedback  = none / never READY
```

---

## 23. 最终数据与控制边界

```text
IMU ───────┐
Encoder ───┼─→ MCU ─→ P5 telemetry ─→ base_driver_node ─→ odom/imu/state
4 Ultrasonic┘     ↑
                  │
Host Task/Nav2/Teleop
        ↓
cmd_vel arbiter
        ↓
velocity smoother
        ↓
collision monitor（含左侧盲区责任）
        ↓
motion gate
        ↓
/cmd_vel_final
        ↓
CMD_VEL + control session
```


### 23.1 控制与安全分层示意图

```mermaid
flowchart TB
    L5["业务与任务层（Host）<br/>TaskState / 建图 / 导航 / 洗车流程"]
    L4["规划与速度源层（Host）<br/>Teleop / Nav2 / autonomous source"]
    L3["Host 命令整形与安全层<br/>arbiter → smoother → collision monitor → motion gate"]
    L2["P5 通信与状态边界<br/>admission / fixed peer / codec / seq / ACK / session"]
    L1["MCU 实时控制与安全层<br/>Mode gate / watchdog / 4 路超声 / fault arbitration / wheel control"]
    L0["执行器与独立硬件保护层<br/>driver / motor / encoder / physical estop / hardware interlock"]

    L5 -->|任务意图| L4
    L4 -->|候选速度| L3
    L3 -->|/cmd_vel_final 与低频命令| L2
    L2 -->|已校验且已绑定的命令| L1
    L1 -->|左右轮目标| L0

    L0 -.->|实际运动、编码器、硬件 fault| L1
    L1 -.->|P5 telemetry 与执行结果| L2
    L2 -.->|ROS state / diagnostics| L3
    L3 -.->|motion gate 与可用性| L4
    L4 -.->|任务结果| L5

    RULE["安全否决优先级（高→低）<br/>物理急停/硬件联锁<br/>＞ 驱动器与 MCU 关键保护<br/>＞ MCU 四路超声<br/>＞ Host collision monitor / motion gate<br/>＞ Nav2 / 任务层"]
    RULE --- L1
```

命令沿层级向下传递，状态沿层级向上反馈。任一下层都可以把上层目标限幅或置零；
任何上层都不得强迫下层绕过安全条件。P5 层只负责可靠表达和约束控制状态，
`ACK`、active session 或 `state=RUNNING` 中任一单项都不是独立的运动授权。

### 23.2 核心边界

核心边界：

```text
telemetry endpoint != control session
session active      != motion authorized
MCU Mode State      != Host TaskState
AUTONOMOUS_MODE     = 实际速度来源
四路超声            != 360°安全覆盖
Host 可更保守        != Host 可放宽 MCU 安全
旧 session/旧缓存速度 = 永不自动恢复
障碍解除后的新周期帧   = 允许自动恢复的正式语义
base_link           = wire 中姿态、速度和传感器几何的统一坐标
低频无显式 session 字段 = 由 transaction_id/confirm_code 派生绑定 active session
```
