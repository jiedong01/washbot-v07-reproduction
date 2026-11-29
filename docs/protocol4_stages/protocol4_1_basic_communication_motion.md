# 洗车机器人底盘通信协议 Protocol 4.1

## 1. 文档定位

Protocol 4.1 是 Protocol 4 的第一阶段实现，目标是先完成：

1. 上位机与下位机 UDP 双向通信；
2. 上位机发送 `vx、wz`；
3. 下位机完成差分运动学并控制 ZLAC 左右轮；
4. 下位机反馈命令、实际轮速和基础状态；
5. 控制命令超时后自动停车。

本阶段优先保证通信和基础运动能够被单独开发、单独测试、单独验收。

本阶段不要求实现：

- 轮式里程计；
- 左右累计位置；
- 六路超声波；
- 动态限速和复杂安全仲裁；
- 在线参数设置；
- 故障清除；
- ACK、NACK；
- Flash 参数持久化；
- 固件升级；
- 随机 `boot_id` 或随机 `session_id`。

---

## 2. 与完整 Protocol 4 的关系

Protocol 4.1 不是新的底层字节协议版本。

通信帧中的版本字段保持：

```text
version = 0x01
```

阶段编号 `4.1` 只表示项目实施进度。

为兼容现有上位机，本阶段保持以下帧长度和字段偏移不变：

| 消息 | type | payload长度 |
| --- | ---: | ---: |
| `CMD_VEL` | `0x01` | 10字节 |
| `BASE_STATE` | `0x02` | 64字节 |

本阶段不发送 `ULTRASONIC_STATE`。

---

## 3. 网络参数

当前部署参数：

```text
上位机 eth0：192.168.10.2/24
下位机 MCU：192.168.10.5
MCU UDP端口：20001
上位机返回端口：20001
```

UDP规则：

```text
一个UDP数据报只包含一个完整协议帧。
```

不得拆帧，也不得在一个 UDP 数据报中放入多个协议帧。

---

## 4. 坐标、正方向和单位

采用 ROS `base_link` 约定：

```text
+x：机器人正前方
+y：机器人左侧
+z：机器人上方
```

运动符号：

```text
vx > 0：前进
vx < 0：后退
wz > 0：逆时针旋转、左转
wz < 0：顺时针旋转、右转
```

协议单位：

```text
线速度：mm/s
角速度：mrad/s
时间：ms
```

所有多字节整数均使用小端字节序。

---

## 5. 通用帧格式

```text
AA 55 | version | type | seq | len | payload | crc_L crc_H
```

| 字节偏移 | 字段 | 长度 | 类型 |
| ---: | --- | ---: | --- |
| 0 | head | 2 | 固定 `AA 55` |
| 2 | version | 1 | uint8 |
| 3 | type | 1 | uint8 |
| 4 | seq | 2 | uint16 |
| 6 | len | 2 | uint16 |
| 8 | payload | len | — |
| 8+len | crc | 2 | uint16 |

完整帧长度：

```text
10 + len
```

CRC规则：

```text
算法：CRC16-MODBUS
初始值：0xFFFF
多项式：0xA001
发送顺序：低字节在前
计算范围：从AA 55到payload最后一个字节
```

标准测试：

```text
ASCII "123456789" → CRC 0x4B37 → 发送 37 4B
```

---

## 6. 接收合法性

Protocol 4.1 只检查以下内容：

1. 帧头正确；
2. `version=0x01`；
3. `type`已支持；
4. payload长度与消息定义一致；
5. CRC正确；
6. `mode`是已支持值。

非法帧直接丢弃。

坏帧不会更新命令内容，也不会刷新命令超时计时器。

本阶段不要求：

- UDP乱序窗口；
- 重复帧去重；
- 16位序号新旧判断；
- 复杂会话接管；
- 来源端口强绑定。

---

# 7. CMD_VEL 运动控制帧

## 7.1 帧定义

```text
type = 0x01
len  = 10
完整帧长度 = 20字节
```

## 7.2 payload

| 偏移 | 字段 | 长度 | 类型 | 单位 | 本阶段行为 |
| ---: | --- | ---: | --- | --- | --- |
| 0 | session_id | 2 | uint16 | — | 接收并回显 |
| 2 | vx | 2 | int16 | mm/s | 执行 |
| 4 | wz | 2 | int16 | mrad/s | 执行 |
| 6 | valid_ms | 2 | uint16 | ms | 用于超时 |
| 8 | mode | 1 | uint8 | — | 执行 |
| 9 | flags | 1 | uint8 | 位图 | 暂时忽略 |

通用帧头中的 `seq` 为命令序号。

## 7.3 session_id

本阶段不要求生成随机数。

规则：

```text
下位机收到合法CMD_VEL后，记录session_id；
BASE_STATE.session_id_echo原样回显最近合法命令的session_id。
```

上位机可以继续使用现有非零 `session_id`，也可以在人工调试工具中固定使用 `1`。

本阶段不要求新会话先发送 STOP 握手。

## 7.4 seq

本阶段仅用于调试和回显：

```text
BASE_STATE.cmd_seq_echo = 最近合法CMD_VEL的seq
```

本阶段不要求判断重复、乱序和回绕。

## 7.5 vx和wz

固件中定义：

```text
MAX_VX_MM_S
MAX_WZ_MRAD_S
```

超出范围时采用限幅：

```text
vx = clamp(vx, -MAX_VX_MM_S, MAX_VX_MM_S)
wz = clamp(wz, -MAX_WZ_MRAD_S, MAX_WZ_MRAD_S)
```

不因为速度超范围而导致通信完全失效。

## 7.6 valid_ms

建议范围：

```text
100 ms ～ 500 ms
```

下位机实际使用：

```text
effective_valid_ms = clamp(valid_ms, 100, 500)
```

上位机当前推荐值可以继续使用：

```text
100 ms
```

## 7.7 mode

| 值 | 名称 | Protocol 4.1行为 |
| ---: | --- | --- |
| `0x00` | STOP | 左右目标速度置0 |
| `0x01` | VELOCITY | 执行 `vx、wz` |
| `0x02` | QUICK_STOP | 暂时按 STOP 处理 |
| `0x03` | DISABLE | 暂时按 STOP 处理 |

本阶段不要求 STOP、QUICK_STOP 和 DISABLE 具有不同减速度。

对于 STOP、QUICK_STOP、DISABLE，无论帧中 `vx、wz` 是否为0，最终都执行停车。

## 7.8 flags

本阶段 `flags` 不参与控制，接收后忽略。

建议上位机继续按现有格式发送，以保持兼容。

---

# 8. 差分运动学与ZLAC控制

设：

```text
B：有效轮距，单位m
rL：左轮有效半径，单位m
rR：右轮有效半径，单位m
```

单位换算：

```text
vx_m_s = vx / 1000.0
wz_rad_s = wz / 1000.0
```

左右轮目标线速度：

```text
v_left  = vx_m_s - wz_rad_s * B / 2
v_right = vx_m_s + wz_rad_s * B / 2
```

再换算为左右目标 RPM，写入 ZLAC：

```text
0x2088：左电机目标速度
0x2089：右电机目标速度
```

如果任一侧超过最大允许轮速，左右目标应同比例缩放。

STM32不实现外部轮速PI/PID，ZLAC内部负责速度环和电流环。

---

# 9. BASE_STATE 底盘状态帧

## 9.1 帧定义

```text
type = 0x02
len  = 64
完整帧长度 = 74字节
推荐发送频率 = 20 Hz
```

## 9.2 payload

| 偏移 | 字段 | 长度 | 类型 | 单位 | Protocol 4.1要求 |
| ---: | --- | ---: | --- | --- | --- |
| 0 | boot_id | 2 | uint16 | — | 固定填1 |
| 2 | session_id_echo | 2 | uint16 | — | 必须实现 |
| 4 | cmd_seq_echo | 2 | uint16 | — | 必须实现 |
| 6 | stamp_ms | 4 | uint32 | ms | 必须实现 |
| 10 | cmd_age_ms | 2 | uint16 | ms | 必须实现 |
| 12 | x | 4 | int32 | mm | 填0 |
| 16 | y | 4 | int32 | mm | 填0 |
| 20 | yaw | 4 | int32 | mrad | 填0 |
| 24 | vx_command | 2 | int16 | mm/s | 必须实现 |
| 26 | wz_command | 2 | int16 | mrad/s | 必须实现 |
| 28 | vx_applied | 2 | int16 | mm/s | 必须实现 |
| 30 | wz_applied | 2 | int16 | mrad/s | 必须实现 |
| 32 | vx_actual | 2 | int16 | mm/s | 必须实现 |
| 34 | wz_actual | 2 | int16 | mrad/s | 必须实现 |
| 36 | left_velocity | 2 | int16 | mm/s | 必须实现 |
| 38 | right_velocity | 2 | int16 | mm/s | 必须实现 |
| 40 | left_ticks | 8 | int64 | tick | 填0 |
| 48 | right_ticks | 8 | int64 | tick | 填0 |
| 56 | control_mode | 1 | uint8 | — | 必须实现 |
| 57 | safety_state | 1 | uint8 | — | 必须实现 |
| 58 | status_flags | 4 | uint32 | 位图 | 必须实现基础位 |
| 62 | battery_mv | 2 | uint16 | mV | 填0 |

## 9.3 三组速度

```text
command：最近合法CMD_VEL中的速度
applied：经过模式判断和限幅后写给差分运动学的速度
actual：由ZLAC左右实际速度换算出的机器人速度
```

当未收到合法命令或发生超时：

```text
vx_applied = 0
wz_applied = 0
```

## 9.4 safety_state

Protocol 4.1只使用：

| 值 | 名称 | 含义 |
| ---: | --- | --- |
| `0x00` | NORMAL | 正常接收并执行 |
| `0x03` | CMD_TIMEOUT_STOP | 命令超时停车 |
| `0x04` | FAULT_STOP | ZLAC通信或驱动故障 |
| `0x06` | DISABLED | 电机输出未使能 |

其他值暂不使用。

## 9.5 status_flags

Protocol 4.1只实现：

| bit | 名称 | 含义 |
| ---: | --- | --- |
| 0 | MOTOR_ENABLED | 电机输出已使能 |
| 1 | CMD_TIMEOUT | 超过有效命令时间 |
| 9 | LEFT_DRIVER_FAULT | 左通道或通信故障 |
| 10 | RIGHT_DRIVER_FAULT | 右通道或通信故障 |
| 16 | ODOM_INVALID | 轮式里程计尚未实现 |

未列出的位固定为0。

在 Protocol 4.1 中：

```text
ODOM_INVALID必须始终为1。
```

---

# 10. 一级通信看门狗

如果：

```text
cmd_age_ms > effective_valid_ms
```

下位机执行：

1. 左右目标RPM置0；
2. `vx_applied、wz_applied`置0；
3. `CMD_TIMEOUT=1`；
4. `safety_state=CMD_TIMEOUT_STOP`。

收到新的合法 `CMD_VEL` 后允许继续执行。

本阶段不实现：

- 500 ms二级硬超时；
- 超时锁定；
- STOP重新握手；
- 自动DISABLE。

---

# 11. 开发与验收步骤

## 11.1 4.1-A：无运动通信验收

下位机暂时不写ZLAC非零速度。

验收：

- UDP双向数据存在；
- `/base/state`稳定发布；
- `stamp_ms`持续增加；
- `session_id_echo`正确；
- `cmd_seq_echo`正确；
- CRC错误帧不更新echo；
- 电机完全不运动。

## 11.2 4.1-B：架空基础运动验收

驱动轮架空，依次测试：

```text
vx > 0，wz = 0
vx < 0，wz = 0
vx = 0，wz > 0
vx = 0，wz < 0
```

验收：

- 左右轮方向正确；
- 左右实际轮速符号正确；
- `vx_actual、wz_actual`方向正确；
- STOP后轮子停止；
- 停止发送命令后能在规定时间内停车；
- 目标为0时无明显爬行；
- `/wheel/odom`仍应标记无效，不得用于建图。

---

# 12. Protocol 4.1完成条件

同时满足以下条件，才能进入 Protocol 4.2：

1. UDP连续通信稳定；
2. BASE_STATE字段解析一致；
3. 差分运动方向正确；
4. ZLAC实际速度反馈有效；
5. 命令超时停车有效；
6. 架空测试无异常；
7. `ODOM_INVALID=1`保持正确；
8. 未把未实现字段伪装成有效数据。

Protocol 4.1完成后允许进行人工监管下的基础运动调试，但不能进入正式建图和Nav2。
