# 洗车机器人底盘串口/UDP通信协议 v0.3

## 1. 通信目标

本协议用于洗车机器人上位机与底盘下位机之间的运动控制和状态反馈。

上位机负责：

* 接收 Nav2、遥控器或测试节点产生的运动指令
* 将运动指令转换为目标运动角度、平移速度和角速度
* 通过串口或 UDP 向下位机发送运动控制帧
* 接收下位机返回的里程计和六路超声波状态
* 发布 ROS2 里程计、TF、底盘状态和超声波状态

下位机负责：

* 接收运动控制帧
* 根据目标运动角度、平移速度和角速度控制底盘
* 完成编码器积分和里程计计算
* 读取六个超声波传感器
* 根据距离判断安全、预警或危险状态
* 将里程计和六路超声波状态返回上位机
* 控制帧超时或超声波检测到危险时执行安全停车

---

## 2. 基本通信约定

| 项目          | 约定           |
| ----------- | ------------ |
| 字节序         | 小端字节序        |
| 帧头          | `0xAA 0x55`  |
| 校验方式        | CRC16-MODBUS |
| CRC 初始值     | `0xFFFF`     |
| CRC 多项式     | `0xA001`     |
| 默认波特率       | `115200`     |
| 上位机控制帧发送频率  | `50 Hz`      |
| 下位机反馈帧发送频率  | `50 Hz`      |
| 默认控制超时      | `500 ms`     |
| 串口与 UDP 帧格式 | 完全一致         |

通用帧结构：

```text
AA 55 | type | len | payload | crc_L crc_H
```

字段含义：

| 字段            |  长度 | 说明                |
| ------------- | --: | ----------------- |
| `AA 55`       | 2字节 | 固定帧头              |
| `type`        | 1字节 | 帧类型               |
| `len`         | 1字节 | payload 数据区长度     |
| `payload`     |  可变 | 具体数据              |
| `crc_L crc_H` | 2字节 | CRC16-MODBUS，小端发送 |

CRC 计算范围：

```text
AA 55 + type + len + payload
```

CRC 不包含最后两个 CRC 字节本身。

---

## 3. 帧类型定义

|    帧类型 | 方向      | 名称      | 状态        |
| -----: | ------- | ------- | --------- |
| `0x01` | 上位机→下位机 | 旧速度控制帧  | 废弃，仅兼容旧程序 |
| `0x02` | 下位机→上位机 | 底盘状态反馈帧 | 正式使用      |
| `0x03` | 上位机→下位机 | 运动控制帧   | 正式使用      |

新程序只使用：

```text
0x03：上位机发送运动控制
0x02：下位机返回里程计和六路超声波状态
```

---

# 4. 上位机到下位机：运动控制帧

帧类型：

```text
type = 0x03
```

payload 长度：

```text
len = 0x09
```

完整帧长度：

```text
2字节帧头
+ 1字节type
+ 1字节len
+ 9字节payload
+ 2字节CRC
= 15字节
```

## 4.1 帧结构

```text
AA 55
| 03
| 09
| seq
| target_angle_L target_angle_H
| angular_velocity_L angular_velocity_H
| speed_L speed_H
| timeout_10ms
| flags
| crc_L crc_H
```

写成一行：

```text
AA 55 | 03 | 09 | seq | target_angle | angular_velocity | speed | timeout_10ms | flags | CRC
```

## 4.2 字段定义

| 字段                 | 长度 | 类型       | 单位     | 说明              |
| ------------------ | -: | -------- | ------ | --------------- |
| `head`             |  2 | uint8[2] | -      | 固定为 `AA 55`     |
| `type`             |  1 | uint8    | -      | 固定为 `0x03`      |
| `len`              |  1 | uint8    | byte   | 固定为 `0x09`      |
| `seq`              |  1 | uint8    | -      | 控制帧序号，循环递增      |
| `target_angle`     |  2 | int16    | mrad   | 目标平移运动方向        |
| `angular_velocity` |  2 | int16    | mrad/s | 机器人自转角速度        |
| `speed`            |  2 | uint16   | mm/s   | 平移速度大小          |
| `timeout_10ms`     |  1 | uint8    | 10ms   | 下位机控制超时时间       |
| `flags`            |  1 | uint8    | -      | 控制标志位           |
| `crc`              |  2 | uint16   | -      | CRC16-MODBUS，小端 |

---

## 4.3 目标运动角度定义

`target_angle` 表示机器人相对于自身 `base_link` 坐标系的平移运动方向。

它不是机器人在地图中的绝对朝向。

角度方向约定：

```text
逆时针为正
顺时针为负
```

常用方向：

| 运动方向 |    角度 |            协议值 |
| ---- | ----: | -------------: |
| 正前方  |    0° |       `0 mrad` |
| 左前方  |  +45° |  约 `+785 mrad` |
| 正左方  |  +90° | 约 `+1571 mrad` |
| 正后方  | ±180° | 约 `±3142 mrad` |
| 正右方  |  -90° | 约 `-1571 mrad` |
| 右前方  |  -45° |  约 `-785 mrad` |

角度有效范围：

```text
-3142 ～ +3142 mrad
```

当：

```text
speed = 0
```

时，`target_angle` 可以固定发送为：

```text
0
```

---

## 4.4 平移速度定义

`speed` 表示机器人沿 `target_angle` 方向运动的速度大小。

单位：

```text
mm/s
```

换算方式：

```text
speed_mm_s = speed_m_s × 1000
```

例如：

```text
0.30 m/s = 300 mm/s
```

因为运动方向已经由 `target_angle` 表示，所以 `speed` 使用无符号数：

```text
speed >= 0
```

需要向后运动时，应使用：

```text
target_angle = ±3142 mrad
speed > 0
```

不能通过发送负速度表示后退。

---

## 4.5 角速度定义

`angular_velocity` 表示机器人绕自身中心的旋转速度。

单位：

```text
mrad/s
```

方向约定：

```text
正数：逆时针旋转，也就是左转
负数：顺时针旋转，也就是右转
```

例如：

```text
+200 mrad/s = +0.20 rad/s
-200 mrad/s = -0.20 rad/s
```

机器人可以同时平移和旋转。

例如：

```text
target_angle = 0
speed = 300 mm/s
angular_velocity = 200 mrad/s
```

表示机器人一边向前运动，一边向左旋转。

原地旋转：

```text
target_angle = 0
speed = 0
angular_velocity != 0
```

---

## 4.6 控制超时定义

`timeout_10ms` 的单位为：

```text
10 ms
```

计算方式：

```text
timeout_10ms = timeout_ms / 10
```

默认超时时间为：

```text
500 ms
```

对应协议值：

```text
500 / 10 = 50 = 0x32
```

如果下位机在该时间内没有收到新的、CRC 正确的有效 `0x03` 控制帧，下位机必须：

```text
平移速度置0
角速度置0
立即停车
底盘状态中的通信超时位置1
```

---

## 4.7 flags控制标志位

|       bit | 含义      |
| --------: | ------- |
|      bit0 | 控制帧有效   |
|      bit1 | 主动制动请求  |
| bit2～bit7 | 保留，固定为0 |

正常运动：

```text
flags = 0x01
```

表示：

```text
bit0 = 1，控制命令有效
bit1 = 0，不请求主动制动
```

主动停车：

```text
target_angle = 0
angular_velocity = 0
speed = 0
flags = 0x03
```

其中：

```text
0x03 = bit0 + bit1
```

表示该帧有效，并要求下位机主动制动。

---

## 4.8 控制帧示例

假设上位机发送：

```text
seq = 9
target_angle = +45°
angular_velocity = +0.20 rad/s
speed = 0.30 m/s
timeout = 500 ms
flags = 0x01
```

转换为协议单位：

```text
target_angle = 785 mrad = 0x0311
angular_velocity = 200 mrad/s = 0x00C8
speed = 300 mm/s = 0x012C
timeout_10ms = 50 = 0x32
```

按照小端字节序：

```text
target_angle：11 03
angular_velocity：C8 00
speed：2C 01
```

最终完整帧：

```text
AA 55 03 09 09 11 03 C8 00 2C 01 32 01 8C CF
```

字段解释：

| 字节      | 含义              |
| ------- | --------------- |
| `AA 55` | 固定帧头            |
| `03`    | 运动控制帧           |
| `09`    | payload 长度为9    |
| `09`    | seq为9           |
| `11 03` | 目标角度785mrad     |
| `C8 00` | 角速度200mrad/s    |
| `2C 01` | 速度300mm/s       |
| `32`    | 超时时间500ms       |
| `01`    | 控制帧有效           |
| `8C CF` | CRC16-MODBUS，小端 |

---

# 5. 下位机到上位机：底盘状态反馈帧

该帧同时返回：

* 底盘里程计位置
* 底盘当前运动速度
* 底盘故障状态
* 六个超声波传感器状态

帧类型：

```text
type = 0x02
```

payload 长度：

```text
len = 0x1A
```

十六进制 `0x1A` 等于十进制26。

完整帧长度：

```text
2字节帧头
+ 1字节type
+ 1字节len
+ 26字节payload
+ 2字节CRC
= 32字节
```

## 5.1 帧结构

```text
AA 55
| 02
| 1A
| seq
| x
| y
| yaw
| vx
| vy
| wz
| base_status
| ultrasonic_0
| ultrasonic_1
| ultrasonic_2
| ultrasonic_3
| ultrasonic_4
| ultrasonic_5
| crc_L crc_H
```

写成一行：

```text
AA 55 | 02 | 1A | seq | x | y | yaw | vx | vy | wz | base_status | US0 | US1 | US2 | US3 | US4 | US5 | CRC
```

---

## 5.2 字段定义

| 字段             | 长度 | 类型       | 单位     | 说明              |
| -------------- | -: | -------- | ------ | --------------- |
| `head`         |  2 | uint8[2] | -      | 固定为 `AA 55`     |
| `type`         |  1 | uint8    | -      | 固定为 `0x02`      |
| `len`          |  1 | uint8    | byte   | 固定为 `0x1A`      |
| `seq`          |  1 | uint8    | -      | 最近一次有效控制帧的序号    |
| `x`            |  4 | int32    | mm     | `odom` 坐标系下的位置x |
| `y`            |  4 | int32    | mm     | `odom` 坐标系下的位置y |
| `yaw`          |  4 | int32    | mrad   | 机器人当前航向角        |
| `vx`           |  2 | int16    | mm/s   | 机器人本体x方向速度      |
| `vy`           |  2 | int16    | mm/s   | 机器人本体y方向速度      |
| `wz`           |  2 | int16    | mrad/s | 机器人当前角速度        |
| `base_status`  |  1 | uint8    | -      | 底盘综合状态          |
| `ultrasonic_0` |  1 | uint8    | -      | 第0号超声波状态        |
| `ultrasonic_1` |  1 | uint8    | -      | 第1号超声波状态        |
| `ultrasonic_2` |  1 | uint8    | -      | 第2号超声波状态        |
| `ultrasonic_3` |  1 | uint8    | -      | 第3号超声波状态        |
| `ultrasonic_4` |  1 | uint8    | -      | 第4号超声波状态        |
| `ultrasonic_5` |  1 | uint8    | -      | 第5号超声波状态        |
| `crc`          |  2 | uint16   | -      | CRC16-MODBUS，小端 |

---

## 5.3 payload字节偏移

payload 从 `seq` 开始计算，偏移如下：

| payload偏移 | 字段             |
| --------: | -------------- |
|         0 | `seq`          |
|       1～4 | `x`            |
|       5～8 | `y`            |
|      9～12 | `yaw`          |
|     13～14 | `vx`           |
|     15～16 | `vy`           |
|     17～18 | `wz`           |
|        19 | `base_status`  |
|        20 | `ultrasonic_0` |
|        21 | `ultrasonic_1` |
|        22 | `ultrasonic_2` |
|        23 | `ultrasonic_3` |
|        24 | `ultrasonic_4` |
|        25 | `ultrasonic_5` |

---

# 6. 六路超声波状态定义

每个超声波传感器使用一个完整的 `uint8` 字节表示状态。

状态值定义：

|    状态值 | 名称      | 实际距离              | 含义           |
| -----: | ------- | ----------------- | ------------ |
| `0x00` | SAFE    | `d > 30cm`        | 安全           |
| `0x01` | WARNING | `15cm < d ≤ 30cm` | 预警           |
| `0x02` | DANGER  | `0cm ≤ d ≤ 15cm`  | 危险           |
| `0xFF` | INVALID | 无有效数据             | 传感器异常、超时或无回波 |

15cm 边界按照更安全的规则处理：

```text
d = 15cm → DANGER
```

30cm 边界处理为：

```text
d = 30cm → WARNING
```

只有大于30cm才进入安全状态：

```text
d > 30cm → SAFE
```

当超声波传感器返回：

```text
0xFF
```

时，下位机和上位机均不得将其视为安全。

对于机器人当前运动方向上的传感器，`INVALID` 应按照危险状态处理。

---

## 6.1 六路超声波编号

协议固定按照以下顺序发送六个状态字节：

```text
US0 → US1 → US2 → US3 → US4 → US5
```

推荐方位编号：

| 协议字段           | 推荐安装方位 |
| -------------- | ------ |
| `ultrasonic_0` | 正前方    |
| `ultrasonic_1` | 左前方    |
| `ultrasonic_2` | 左后方    |
| `ultrasonic_3` | 正后方    |
| `ultrasonic_4` | 右后方    |
| `ultrasonic_5` | 右前方    |

如果实际机械安装顺序不同，只修改本表中的方位对应关系。

帧内六个字节的顺序不得在运行过程中改变。

上位机和下位机必须使用完全相同的编号关系。

---

# 7. 底盘综合状态base_status

`base_status` 使用一个字节的不同bit表示底盘状态。

|  bit | 含义           |
| ---: | ------------ |
| bit0 | 急停已经触发       |
| bit1 | 电机故障         |
| bit2 | 编码器故障        |
| bit3 | 电池低电压        |
| bit4 | 上位机控制帧超时     |
| bit5 | 至少一个超声波传感器异常 |
| bit6 | 超声波危险停车已经触发  |
| bit7 | 保留           |

正常状态：

```text
base_status = 0x00
```

控制帧超时：

```text
base_status.bit4 = 1
```

至少一个超声波无有效数据：

```text
base_status.bit5 = 1
```

下位机因超声波危险而停车：

```text
base_status.bit6 = 1
```

多个故障可以同时存在。

例如：

```text
base_status = 0x50
```

二进制为：

```text
01010000
```

表示：

```text
bit4 = 1：控制帧超时
bit6 = 1：超声波危险停车
```

---

# 8. 下位机安全处理要求

## 8.1 控制帧超时

超过 `timeout_10ms` 指定的时间没有收到有效控制帧时，下位机必须：

```text
speed = 0
angular_velocity = 0
停止全部底盘运动
base_status.bit4 = 1
```

收到新的有效控制帧后，可以清除通信超时状态。

---

## 8.2 超声波危险状态

当机器人准备向某个方向运动时，下位机应检查该方向附近的超声波状态。

对应方向传感器为：

```text
SAFE：
允许正常运动

WARNING：
允许下位机限制最大速度

DANGER：
禁止继续向该方向平移

INVALID：
按照DANGER处理
```

超声波进入危险状态后，应立即停车。

超声波解除危险状态时，不建议一次安全测量后立即恢复运动。

推荐恢复条件：

```text
连续3次测量为SAFE或WARNING后，才解除危险停车状态
```

处理原则：

```text
触发危险要快
解除危险要慢
```

---

## 8.3 急停优先级

控制优先级从高到低为：

```text
硬件急停
↓
电机或底盘严重故障
↓
超声波危险停车
↓
控制帧超时
↓
正常运动控制
```

任何高优先级停车条件触发后，下位机必须忽略正常运动速度，直到对应条件解除。

---

# 9. 下位机反馈帧示例

假设：

```text
seq = 9
x = 1000 mm
y = -500 mm
yaw = 1571 mrad
vx = 300 mm/s
vy = 0 mm/s
wz = 200 mrad/s
base_status = 0x00
```

六个超声波状态：

```text
US0 = SAFE
US1 = WARNING
US2 = DANGER
US3 = SAFE
US4 = SAFE
US5 = INVALID
```

对应状态字节：

```text
US0 = 00
US1 = 01
US2 = 02
US3 = 00
US4 = 00
US5 = FF
```

完整反馈帧：

```text
AA 55 02 1A
09
E8 03 00 00
0C FE FF FF
23 06 00 00
2C 01
00 00
C8 00
00
00 01 02 00 00 FF
58 30
```

写成一行：

```text
AA 55 02 1A 09 E8 03 00 00 0C FE FF FF 23 06 00 00 2C 01 00 00 C8 00 00 00 01 02 00 00 FF 58 30
```

其中：

```text
58 30
```

是 CRC16-MODBUS 的小端结果。

---

# 10. 上位机与ROS2字段对应

上位机接收到标准 ROS2 `/cmd_vel` 后，应进行以下转换：

```text
vx = linear.x
vy = linear.y
wz = angular.z
```

目标运动速度：

```text
speed = sqrt(vx² + vy²)
```

目标运动角度：

```text
target_angle = atan2(vy, vx)
```

角速度：

```text
angular_velocity = wz
```

当平移速度接近0时：

```text
target_angle = 0
```

协议字段映射：

| ROS2数据                        | 协议字段               |
| ----------------------------- | ------------------ |
| `sqrt(linear.x² + linear.y²)` | `speed`            |
| `atan2(linear.y, linear.x)`   | `target_angle`     |
| `angular.z`                   | `angular_velocity` |

下位机反馈帧对应ROS2：

| 协议字段             | ROS2用途                    |
| ---------------- | ------------------------- |
| `x、y、yaw`        | `/odom` 位姿                |
| `vx、vy、wz`       | `/odom` 速度                |
| `base_status`    | `/base_status`            |
| `ultrasonic_0～5` | `/base/ultrasonic_status` |
| `x、y、yaw`        | `odom -> base_link` TF    |

---

# 11. 协议最终数据流

```text
Nav2 / 遥控 / 测试节点
          ↓
       /cmd_vel
          ↓
上位机运动指令转换
          ↓
目标角度 + 平移速度 + 角速度
          ↓
      0x03控制帧
          ↓
        下位机
          ↓
电机控制 + 编码器积分 + 六路超声波判断
          ↓
      0x02反馈帧
          ↓
        上位机
          ↓
/odom
odom -> base_link
/base_status
/base/ultrasonic_status
```

---

# 12. 版本说明

本协议 v0.3 相对 v0.2 的主要变化：

1. 正式取消使用 `vx、vy、wz` 作为下位机控制协议。
2. 上位机控制字段改为目标运动角度、平移速度和角速度。
3. `forward_angle` 正式改名为 `target_angle`。
4. 平移速度改为无符号速度大小，运动方向完全由目标角度表达。
5. `0x02` 反馈帧增加六个超声波状态字节。
6. 明确超声波安全、预警、危险和异常状态编码。
7. 明确15cm和30cm边界的处理方法。
8. 增加超声波危险停车和传感器异常状态位。
9. 保留帧头、字节序、CRC和通信超时机制。
