# 洗车机器人底盘通信协议 Protocol 4.2

## 1. 文档定位

Protocol 4.2 在 Protocol 4.1 已完成的基础上，增加：

1. ZLAC左右位置counts读取；
2. 左右累计ticks扩展；
3. 差分轮式里程计；
4. 基础驱动故障和急停状态反馈；
5. 为EKF、SLAM Toolbox和后续导航提供真实 `/wheel/odom`。

Protocol 4.2 的核心目标是：

```text
让上位机获得连续、方向正确、可标定的真实轮式里程计。
```

本阶段不增加超声波控制，不实现在线参数设置和复杂故障恢复。

---

## 2. 前置条件

进入 Protocol 4.2 前，Protocol 4.1必须已经通过：

- UDP双向通信；
- CMD_VEL解析；
- 差分运动学；
- ZLAC目标RPM控制；
- 左右实际速度反馈；
- 一级通信看门狗；
- 架空前进、后退、左转、右转测试。

Protocol 4.2继续保持：

```text
version = 0x01
```

帧长度和字段偏移不变。

---

## 3. 本阶段新增的数据来源

从ZLAC读取：

```text
0x20A7/0x20A8：左轮实际位置，int32 counts
0x20A9/0x20AA：右轮实际位置，int32 counts
0x20AB：左轮实际速度
0x20AC：右轮实际速度
```

同时读取基础状态：

- 左右驱动器通信是否正常；
- 左右驱动器是否报告故障；
- 电机是否使能；
- 物理急停输入状态，如果硬件已经接入。

---

# 4. 左右位置counts处理

## 4.1 原始位置

ZLAC返回左右轮32位有符号位置值：

```text
left_position_raw  : int32
right_position_raw : int32
```

## 4.2 运行期累计ticks

协议中的：

```text
left_ticks
right_ticks
```

定义为：

> STM32本次启动期间，由ZLAC原始32位位置扩展得到的64位累计counts。

下位机保存上一帧原始位置：

```text
last_left_raw
last_right_raw
```

计算32位自然回绕下的增量：

```c
int32_t delta_left  = (int32_t)(left_raw  - last_left_raw);
int32_t delta_right = (int32_t)(right_raw - last_right_raw);

left_ticks  += (int64_t)delta_left;
right_ticks += (int64_t)delta_right;
```

首次读取或反馈恢复后的第一帧只建立基准，不积分异常大跳变。

---

# 5. 轮子方向和参数

必须明确：

```text
机器人前进时：
left_ticks增加
right_ticks增加
left_velocity > 0
right_velocity > 0
```

如果电机或编码器安装方向相反，在STM32内部修正符号。

固件配置：

```text
WHEEL_BASE_MM
LEFT_WHEEL_RADIUS_MM
RIGHT_WHEEL_RADIUS_MM
LEFT_COUNTS_PER_REV
RIGHT_COUNTS_PER_REV
```

本阶段不通过UDP在线修改这些参数。

---

# 6. 差分轮式里程计

## 6.1 轮位移

左右轮增量转换为位移：

```text
delta_s_left  = delta_left_counts  / LEFT_COUNTS_PER_REV  × 2πrL
delta_s_right = delta_right_counts / RIGHT_COUNTS_PER_REV × 2πrR
```

## 6.2 机器人中心位移与航向变化

```text
delta_s     = (delta_s_right + delta_s_left) / 2
delta_theta = (delta_s_right - delta_s_left) / B
```

其中：

```text
B：有效轮距
```

## 6.3 中点积分

```text
x_new   = x + delta_s × cos(yaw + delta_theta/2)
y_new   = y + delta_s × sin(yaw + delta_theta/2)
yaw_new = yaw + delta_theta
```

协议输出单位：

```text
x、y：mm
yaw：mrad
```

`yaw`使用连续累计角度，不强制限制到 `[-π,π]`。

## 6.4 实际速度

优先使用ZLAC实际速度寄存器换算：

```text
left_velocity
right_velocity
vx_actual = (v_right + v_left) / 2
wz_actual = (v_right - v_left) / B
```

如果速度寄存器暂时不可用，可以由位置增量和采样周期计算，但必须保持时间戳准确。

---

# 7. BASE_STATE新增有效字段

Protocol 4.2中以下字段必须真实有效：

| 字段 | 要求 |
| --- | --- |
| x | 真实轮式里程计x |
| y | 真实轮式里程计y |
| yaw | 真实累计航向 |
| left_ticks | 运行期左轮累计counts |
| right_ticks | 运行期右轮累计counts |
| vx_actual | 真实实际线速度 |
| wz_actual | 真实实际角速度 |
| left_velocity | 左轮实际线速度 |
| right_velocity | 右轮实际线速度 |

只有当位置反馈、方向、积分周期和参数全部有效时：

```text
ODOM_INVALID = 0
```

以下任一情况出现时必须：

```text
ODOM_INVALID = 1
```

- ZLAC位置读取失败；
- 左右位置数据超时；
- 位置出现无法解释的大跳变；
- 左右方向未完成标定；
- 轮径、轮距、counts参数未配置；
- 下位机刚启动且基准尚未建立。

---

# 8. 基础故障状态

## 8.1 safety_state

Protocol 4.2使用：

| 值 | 名称 | 含义 |
| ---: | --- | --- |
| `0x00` | NORMAL | 正常运行 |
| `0x03` | CMD_TIMEOUT_STOP | 命令超时停车 |
| `0x04` | FAULT_STOP | 驱动、反馈或通信故障停车 |
| `0x05` | ESTOP | 物理急停有效 |
| `0x06` | DISABLED | 电机未使能 |

## 8.2 status_flags

Protocol 4.2至少实现：

| bit | 名称 | 含义 |
| ---: | --- | --- |
| 0 | MOTOR_ENABLED | 电机输出已使能 |
| 1 | CMD_TIMEOUT | 控制命令超时 |
| 3 | ESTOP_ACTIVE | 物理急停输入有效 |
| 7 | LEFT_ENCODER_FAULT | 左位置/编码器反馈异常 |
| 8 | RIGHT_ENCODER_FAULT | 右位置/编码器反馈异常 |
| 9 | LEFT_DRIVER_FAULT | 左驱动通道或通信故障 |
| 10 | RIGHT_DRIVER_FAULT | 右驱动通道或通信故障 |
| 16 | ODOM_INVALID | 轮式里程计无效 |

其他位继续固定为0。

## 8.3 故障处理

以下情况出现时：

```text
目标速度置0
vx_applied = 0
wz_applied = 0
safety_state = FAULT_STOP或ESTOP
```

包括：

- ZLAC通信中断；
- 左右实际速度长期无反馈；
- 左右位置反馈失效；
- 驱动器报告故障；
- 物理急停有效。

急停释放或故障消失后，不得自动恢复停车前的旧非零命令。

恢复后只执行新收到的合法CMD_VEL。

---

# 9. boot_id和重启识别

Protocol 4.2不强制随机 `boot_id`。

原型阶段允许：

```text
boot_id = 1
```

上位机可同时利用以下现象识别下位机重启：

- `stamp_ms`重新从较小值开始；
- `left_ticks、right_ticks`重新建立；
- `ODOM_INVALID`在启动阶段置1。

后续若需要可靠重启识别，在Protocol 4.4中再增加启动计数器。

---

# 10. 上位机ROS接口

上位机收到有效BASE_STATE后发布：

```text
/wheel/odom
nav_msgs/msg/Odometry
```

推荐：

```text
header.frame_id = odom
child_frame_id = base_footprint
```

位置：

```text
pose.position.x = x / 1000.0
pose.position.y = y / 1000.0
```

航向：

```text
yaw_rad = yaw / 1000.0
```

速度：

```text
twist.linear.x  = vx_actual / 1000.0
twist.angular.z = wz_actual / 1000.0
```

当 `ODOM_INVALID=1` 时，上位机不得把该帧作为有效里程计输入EKF。

base_driver保持：

```text
publish_tf = false
```

`odom -> base_footprint`由robot_localization EKF发布。

---

# 11. 标定流程

## 11.1 方向检查

架空测试：

- 前进命令时两侧ticks均增加；
- 后退命令时两侧ticks均减少；
- 左转时左右轮符号符合差分运动；
- 右转时方向相反。

## 11.2 直行标定

机器人低速直行已测量距离，例如1 m：

1. 记录左右ticks；
2. 计算左右有效轮径或每米counts；
3. 调整左右轮参数；
4. 重复测试并记录误差。

## 11.3 原地旋转标定

机器人低速原地旋转360°：

1. 记录yaw变化；
2. 调整有效轮距B；
3. 重复测试并记录误差。

## 11.4 左右一致性

如果机器人直行时持续偏转：

- 检查左右轮径；
- 检查左右counts比例；
- 检查机械阻力；
- 不应通过上位机固定角速度补偿掩盖底层参数错误。

---

# 12. 最小验收项目

## 12.1 位置反馈

- 左右位置读取稳定；
- 32位回绕处理正确；
- 64位累计ticks连续；
- 反馈中断后不会产生巨大跳变；
- 下位机重启后重新建立基准。

## 12.2 里程计

- 静止时x、y、yaw基本不变化；
- 直行时x方向正确；
- 原地左转时yaw增加；
- 原地右转时yaw减少；
- 直行1 m误差有记录；
- 原地旋转360°误差有记录；
- `/wheel/odom`频率稳定；
- `ODOM_INVALID`状态真实可靠。

## 12.3 故障

- ZLAC断开后进入FAULT_STOP；
- 位置反馈失效时ODOM_INVALID置1；
- 急停按下后速度目标为0；
- 急停释放后不会恢复旧速度；
- 故障状态能在BASE_STATE中定位。

---

# 13. Protocol 4.2完成条件

同时满足：

1. Protocol 4.1全部通过；
2. 左右位置counts稳定；
3. 64位累计ticks正确；
4. 轮式里程计方向正确；
5. 轮径和轮距完成初步标定；
6. `/wheel/odom`可以稳定供EKF使用；
7. 驱动故障和急停状态可被识别；
8. `ODOM_INVALID`不会被错误清除。

Protocol 4.2完成后，可进入：

- EKF动态测试；
- C1雷达与底盘联合测试；
- SLAM Toolbox手动建图；
- 空工位自主建图预览。

在最终运动安全链完成前，不代表Nav2自主运动已经可用。
