# 洗车机器人底盘串口/UDP 通信协议 v0.2

## 1. 通信目标

上位机 ROS2 节点负责接收导航、遥控或测试节点发出的运动控制指令，并通过串口或 UDP 向下位机发送底盘控制帧。

下位机负责接收控制指令，完成电机控制、编码器积分，并通过串口或 UDP 返回里程计数据。

上位机收到里程计数据后，发布：

* `/odom`
* `odom -> base_link` TF
* `/base_status`

当前上位机支持两种控制链路：

1. 旧链路：`/cmd_vel -> 0x01 速度控制帧`
2. 新链路：`/cmd_vel -> washbot_cmd_adapter -> /base/cmd_motion -> 0x03 运动控制帧`

其中，`0x01` 为兼容旧协议保留；`0x03` 为后续推荐使用的新控制协议。

---

## 2. 基本约定

| 项目      | 内容                 |      |     |         |              |
| ------- | ------------------ | ---- | --- | ------- | ------------ |
| 字节序     | 小端                 |      |     |         |              |
| 校验      | CRC16-MODBUS       |      |     |         |              |
| CRC 初值  | 0xFFFF             |      |     |         |              |
| CRC 多项式 | 0xA001             |      |     |         |              |
| 帧头      | 0xAA 0x55          |      |     |         |              |
| 默认波特率   | 115200             |      |     |         |              |
| 上位机发送频率 | 50 Hz              |      |     |         |              |
| 超时保护    | 0.5 秒无有效控制帧，下位机应停车 |      |     |         |              |
| 串口帧格式   | `AA 55             | type | len | payload | crc_L crc_H` |
| UDP 帧格式 | 与串口完全一致            |      |     |         |              |

CRC 计算范围：

```text
head + type + len + payload
```

CRC 不包含最后两个 CRC 字节本身。

---

## 3. 上位机到下位机：旧速度控制帧

帧类型：`0x01`

该帧为旧版速度控制协议，主要用于兼容已有下位机程序。

| 字段   | 长度 | 类型       | 单位     | 说明                   |
| ---- | -: | -------- | ------ | -------------------- |
| head |  2 | uint8[2] | -      | 0xAA 0x55            |
| type |  1 | uint8    | -      | 0x01                 |
| len  |  1 | uint8    | byte   | 0x07                 |
| seq  |  1 | uint8    | -      | 序号，由上位机递增            |
| vx   |  2 | int16    | mm/s   | 前后速度，前进为正            |
| vy   |  2 | int16    | mm/s   | 左右速度，左向为正；差速底盘可固定为 0 |
| wz   |  2 | int16    | mrad/s | 角速度，逆时针为正            |
| crc  |  2 | uint16   | -      | CRC16-MODBUS，小端      |

总格式：

```text
AA 55 | 01 | 07 | seq | vx_L vx_H | vy_L vy_H | wz_L wz_H | crc_L crc_H
```

示例：

```text
AA 55 01 07 09 2C 01 00 00 C8 00 XX XX
```

含义：

| 字段   | 值      | 含义           |
| ---- | ------ | ------------ |
| type | 0x01   | 旧速度控制帧       |
| len  | 0x07   | payload 长度 7 |
| seq  | 0x09   | 序号 9         |
| vx   | 0x012C | 300 mm/s     |
| vy   | 0x0000 | 0 mm/s       |
| wz   | 0x00C8 | 200 mrad/s   |

---

## 4. 上位机到下位机：新运动控制帧

帧类型：`0x03`

该帧为推荐使用的新控制协议，用于表达“前进方向、速度、角速度”等更清晰的运动控制信息。

在当前差速底盘版本中，建议这样使用：

| ROS2 字段     | 协议字段            | 当前差速底盘含义 |
| ----------- | --------------- | -------- |
| `linear.x`  | `speed`         | 前进/后退速度  |
| `linear.y`  | 不直接使用           | 固定不使用    |
| `angular.z` | `yaw_rate`      | 左转/右转角速度 |
| -           | `forward_angle` | 固定为 0    |

也就是说，差速底盘下：

```text
speed = linear.x
forward_angle = 0
yaw_rate = angular.z
```

### 4.1 帧字段

| 字段            | 长度 | 类型       | 单位     | 说明              |
| ------------- | -: | -------- | ------ | --------------- |
| head          |  2 | uint8[2] | -      | 0xAA 0x55       |
| type          |  1 | uint8    | -      | 0x03            |
| len           |  1 | uint8    | byte   | 0x0A，也就是 10     |
| seq           |  1 | uint8    | -      | 序号              |
| cmd_mode      |  1 | uint8    | -      | 控制模式            |
| speed         |  2 | int16    | mm/s   | 运动速度            |
| forward_angle |  2 | int16    | mrad   | 前进方向角           |
| yaw_rate      |  2 | int16    | mrad/s | 车体角速度           |
| timeout_10ms  |  1 | uint8    | 10ms   | 超时时间，单位为 10ms   |
| flags         |  1 | uint8    | -      | 控制标志位           |
| crc           |  2 | uint16   | -      | CRC16-MODBUS，小端 |

总格式：

```text
AA 55 | 03 | 0A | seq | cmd_mode | speed_L speed_H | angle_L angle_H | yaw_L yaw_H | timeout_10ms | flags | crc_L crc_H
```

### 4.2 cmd_mode 定义

|  值 | 名称                   | 含义                        |
| -: | -------------------- | ------------------------- |
|  1 | MODE_POLAR_BASE_LINK | 以车体坐标系 `base_link` 表达运动方向 |
|  2 | MODE_HEADING_ODOM    | 预留，以 `odom` 坐标系表达期望航向     |

当前差速底盘建议固定使用：

```text
cmd_mode = 1
```

### 4.3 flags 定义

|       bit | 含义      |
| --------: | ------- |
|      bit0 | 当前控制帧有效 |
|      bit1 | 预留      |
|      bit2 | 预留      |
|      bit3 | 预留      |
|      bit4 | 预留      |
| bit5-bit7 | 保留      |

当前建议：

```text
flags = 0x01
```

超时或停车时可发送：

```text
speed = 0
forward_angle = 0
yaw_rate = 0
flags = 0x00
```

### 4.4 timeout_10ms 定义

`timeout_10ms` 表示下位机在多长时间没有收到有效控制帧后应主动停车。

计算方式：

```text
timeout_10ms = timeout_ms / 10
```

例如：

```text
timeout_ms = 500 ms
timeout_10ms = 50 = 0x32
```

### 4.5 示例

上位机发送：

```text
speed = 0.30 m/s
forward_angle = 0 rad
yaw_rate = 0.20 rad/s
timeout_ms = 500 ms
flags = 1
seq = 9
cmd_mode = 1
```

单位换算：

```text
0.30 m/s × 1000 = 300 mm/s = 0x012C = 2C 01
0 rad × 1000 = 0 mrad = 0x0000 = 00 00
0.20 rad/s × 1000 = 200 mrad/s = 0x00C8 = C8 00
500 ms / 10 = 50 = 0x32
```

最终帧示例：

```text
AA 55 03 0A 09 01 2C 01 00 00 C8 00 32 01 CD D0
```

字段解释：

| 字节    | 含义                     |
| ----- | ---------------------- |
| AA 55 | 帧头                     |
| 03    | 新运动控制帧                 |
| 0A    | payload 长度 10          |
| 09    | seq = 9                |
| 01    | cmd_mode = 1           |
| 2C 01 | speed = 300 mm/s       |
| 00 00 | forward_angle = 0 mrad |
| C8 00 | yaw_rate = 200 mrad/s  |
| 32    | timeout = 500 ms       |
| 01    | flags = 1              |
| CD D0 | CRC16-MODBUS，小端        |

---

## 5. 下位机到上位机：里程计反馈帧

帧类型：`0x02`

该帧由下位机发送给上位机，用于反馈底盘里程计、速度和状态。

| 字段     | 长度 | 类型       | 单位     | 说明                 |
| ------ | -: | -------- | ------ | ------------------ |
| head   |  2 | uint8[2] | -      | 0xAA 0x55          |
| type   |  1 | uint8    | -      | 0x02               |
| len    |  1 | uint8    | byte   | 0x14，也就是 20        |
| seq    |  1 | uint8    | -      | 可回传最近一次控制帧序号       |
| x      |  4 | int32    | mm     | `odom` 坐标系下 x      |
| y      |  4 | int32    | mm     | `odom` 坐标系下 y      |
| yaw    |  4 | int32    | mrad   | 车体航向角              |
| vx     |  2 | int16    | mm/s   | 当前 x 方向速度          |
| vy     |  2 | int16    | mm/s   | 当前 y 方向速度；差速底盘可为 0 |
| wz     |  2 | int16    | mrad/s | 当前角速度              |
| status |  1 | uint8    | -      | 状态字节               |
| crc    |  2 | uint16   | -      | CRC16-MODBUS，小端    |

总格式：

```text
AA 55 | 02 | 14 | seq | x | y | yaw | vx | vy | wz | status | crc_L crc_H
```

其中：

```text
x, y, yaw 为 int32 小端
vx, vy, wz 为 int16 小端
```

---

## 6. 状态字节建议

|       bit | 含义    |
| --------: | ----- |
|      bit0 | 急停状态  |
|      bit1 | 电机错误  |
|      bit2 | 编码器错误 |
|      bit3 | 低电压   |
|      bit4 | 通信超时  |
| bit5-bit7 | 保留    |

示例：

```text
status = 0x00
```

表示无错误。

```text
status = 0x10
```

表示通信超时。

---

## 7. 上位机 ROS2 参数建议

`base_driver_node` 推荐参数：

| 参数名             | 示例值                             | 说明         |
| --------------- | ------------------------------- | ---------- |
| `transport`     | `serial` 或 `udp`                | 通信方式       |
| `protocol_mode` | `legacy_twist` 或 `polar_motion` | 协议模式       |
| `serial_port`   | `/dev/ttyUSB0`                  | 串口设备       |
| `baudrate`      | `115200`                        | 串口波特率      |
| `mcu_ip`        | `192.168.10.5`                  | UDP 下位机 IP |
| `mcu_port`      | `20001`                         | UDP 下位机端口  |
| `local_port`    | `20001`                         | UDP 本地端口   |
| `cmd_timeout_s` | `0.5`                           | 上位机命令超时时间  |
| `send_rate_hz`  | `50.0`                          | 上位机发送频率    |

旧协议启动示例：

```bash
ros2 run washbot_base_driver base_driver_node \
  --ros-args \
  -p transport:=udp \
  -p protocol_mode:=legacy_twist \
  -p mcu_ip:=127.0.0.1 \
  -p mcu_port:=21002 \
  -p local_port:=21001
```

新协议启动示例：

```bash
ros2 run washbot_base_driver base_driver_node \
  --ros-args \
  -p transport:=udp \
  -p protocol_mode:=polar_motion \
  -p mcu_ip:=127.0.0.1 \
  -p mcu_port:=21002 \
  -p local_port:=21001
```

---

## 8. 推荐下位机处理逻辑

下位机应同时支持：

```text
0x01 旧速度控制帧
0x03 新运动控制帧
0x02 里程计反馈帧
```

建议处理逻辑：

```text
收到 0x01：
  解析 vx, vy, wz
  对差速底盘：
    vy 忽略或置 0
    使用 vx 和 wz 解算左右轮速度

收到 0x03：
  解析 speed, forward_angle, yaw_rate
  如果 cmd_mode = 1：
    对差速底盘：
      vx = speed
      vy = 0
      wz = yaw_rate
      使用 vx 和 wz 解算左右轮速度

如果超过 timeout_10ms 没有收到有效控制帧：
  立即停车
  status.bit4 = 1
```

差速底盘左右轮速度计算可按实际轮距 `wheel_base` 实现：

```text
v_left  = vx - wz * wheel_base / 2
v_right = vx + wz * wheel_base / 2
```

其中：

| 符号           | 含义             |
| ------------ | -------------- |
| `vx`         | 车体前进速度，单位 m/s  |
| `wz`         | 车体角速度，单位 rad/s |
| `wheel_base` | 左右驱动轮间距，单位 m   |

---

## 9. 当前推荐使用方式

当前阶段推荐：

```text
上位机内部仍然使用 ROS2 标准 /cmd_vel
对外保持 Nav2、遥控、测试节点兼容
在 base_driver_node 边界处切换为 0x03 新协议
```

推荐链路：

```text
/cmd_vel
  ↓
washbot_cmd_adapter
  ↓
/base/cmd_motion
  ↓
base_driver_node
  ↓
0x03 MotionCommand 控制帧
  ↓
下位机
```

这样可以保证：

1. ROS2 内部仍然兼容标准导航接口。
2. 下位机可以接收到更明确的运动控制字段。
3. 后续如果扩展全向底盘、航向控制或路径跟踪，不需要重新推翻协议。
4. 旧版 `0x01` 协议仍然保留，方便回退和调试。
