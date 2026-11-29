# 洗车机器人底盘通信协议 Protocol 4.3

## 1. 文档定位

Protocol 4.3 在 Protocol 4.2 已完成的基础上，增加：

1. 六路超声波采集；
2. 六路距离和有效状态上报；
3. 固定阈值的基础近障碍停车；
4. 简单方向相关的运动阻断；
5. 障碍解除后的滞回恢复。

本阶段不实现动态制动距离、连续比例限速、复杂异常识别和自动脱困。

核心目标：

```text
先让六路超声波数据可信可见，再增加最简单、可验证的停车逻辑。
```

---

## 2. 前置条件

Protocol 4.3开始前必须满足：

- Protocol 4.1通信和基础运动通过；
- Protocol 4.2轮式里程计通过；
- 左右驱动方向、速度和停车行为已确认；
- 六路超声波机械位置和线束编号已经确定；
- DYP转接模组与STM32电气接口已经确认。

通信版本保持：

```text
version = 0x01
```

新增启用：

```text
ULTRASONIC_STATE 0x03
payload长度29字节
```

---

# 3. 六路编号

| 编号 | 方向 | 角度 |
| --- | --- | ---: |
| US0 | 正前 | 0° |
| US1 | 左前 | +60° |
| US2 | 左后 | +120° |
| US3 | 正后 | 180° |
| US4 | 右后 | -120° |
| US5 | 右前 | -60° |

bit映射：

```text
bit0 → US0
bit1 → US1
bit2 → US2
bit3 → US3
bit4 → US4
bit5 → US5
```

bit6、bit7固定为0。

上下位机程序、线束编号、机械图纸和ROS显示必须一致。

---

# 4. DYP转接模组采集

当前转接模组自动输出8路Modbus帧：

```text
01 03 10 + 8路uint16距离 + CRC16-MODBUS
```

下位机通过USART6 + DMA + IDLE接收。

处理流程：

1. 检查地址；
2. 检查功能码；
3. 检查字节数；
4. 检查CRC；
5. 解析8路距离；
6. 映射为US0～US5；
7. 接口7、8忽略或关闭；
8. 记录本轮更新时间。

转接模组返回：

```text
0xFFFF
```

表示探头未连接、无响应或无效。

---

# 5. ULTRASONIC_STATE超声状态帧

## 5.1 帧定义

```text
type = 0x03
len  = 29
完整帧长度 = 39字节
推荐发送频率 = 10～20 Hz
```

## 5.2 payload

| 偏移 | 字段 | 长度 | 类型 | 单位 | Protocol 4.3行为 |
| ---: | --- | ---: | --- | --- | --- |
| 0 | stamp_ms | 4 | uint32 | ms | 必须实现 |
| 4 | distance_0 | 2 | uint16 | mm | 必须实现 |
| 6 | distance_1 | 2 | uint16 | mm | 必须实现 |
| 8 | distance_2 | 2 | uint16 | mm | 必须实现 |
| 10 | distance_3 | 2 | uint16 | mm | 必须实现 |
| 12 | distance_4 | 2 | uint16 | mm | 必须实现 |
| 14 | distance_5 | 2 | uint16 | mm | 必须实现 |
| 16 | valid_mask | 1 | uint8 | 位图 | 必须实现 |
| 17 | active_mask | 1 | uint8 | 位图 | 必须实现 |
| 18 | warning_mask | 1 | uint8 | 位图 | 本阶段填0 |
| 19 | stop_mask | 1 | uint8 | 位图 | 必须实现 |
| 20 | hard_stop_mask | 1 | uint8 | 位图 | 本阶段填0 |
| 21 | fault_mask | 1 | uint8 | 位图 | 必须实现 |
| 22 | safety_state | 1 | uint8 | — | 必须实现 |
| 23 | forward_limit | 2 | uint16 | mm/s | 正常填最大值，停车填0 |
| 25 | reverse_limit | 2 | uint16 | mm/s | 正常填最大值，停车填0 |
| 27 | rotation_limit | 2 | uint16 | mrad/s | 正常填最大值，停车填0 |

---

# 6. 距离和有效性

有效距离：

```text
单位mm
```

无效距离：

```text
0xFFFF
```

不得用0表示无效。

规则：

```text
valid_mask bit=1：该路距离有效且未超时
fault_mask bit=1：该路无效、断开或超时
```

必须满足：

```text
fault_mask = (~valid_mask) & 0x3F
```

有效通道不得发送 `0xFFFF`。

无效通道必须发送 `0xFFFF`。

数据年龄超过：

```text
ULTRA_DATA_TIMEOUT_MS
```

则判定无效。

初始建议：

```text
ULTRA_DATA_TIMEOUT_MS = 300
```

最终根据连续1000帧实测周期调整。

---

# 7. Protocol 4.3-A：只采集和上报

在启用停车逻辑前，先完成数据验收。

此时：

```text
active_mask = valid_mask
warning_mask = 0
stop_mask = 0
hard_stop_mask = 0
safety_state = NORMAL
```

限速字段：

```text
forward_limit  = MAX_VX_MM_S
reverse_limit  = MAX_VX_MM_S
rotation_limit = MAX_WZ_MRAD_S
```

超声数据暂时不影响电机控制。

## 7.1 验收

连续记录至少1000帧，统计：

- 平均周期；
- 最小周期；
- 最大周期；
- CRC失败次数；
- 每路 `0xFFFF` 次数；
- 静止障碍下距离抖动；
- 电机启停时是否出现误码；
- 六路顺序是否正确。

只有4.3-A通过后，才启用4.3-B停车逻辑。

---

# 8. Protocol 4.3-B：基础方向停车

## 8.1 固件参数

```text
ULTRA_STOP_DISTANCE_MM
ULTRA_RELEASE_DISTANCE_MM
ULTRA_TRIGGER_COUNT
ULTRA_RELEASE_COUNT
```

参数关系：

```text
ULTRA_RELEASE_DISTANCE_MM > ULTRA_STOP_DISTANCE_MM
```

初始建议：

```text
ULTRA_TRIGGER_COUNT = 2
ULTRA_RELEASE_COUNT = 5
```

距离值必须结合安装位置和低速实测确定，不能直接当作最终产品参数。

## 8.2 active_mask

根据当前希望运动的方向选择：

### 前进

```text
US5、US0、US1
active_mask = bit5 | bit0 | bit1
```

### 后退

```text
US2、US3、US4
active_mask = bit2 | bit3 | bit4
```

### 原地旋转或低速转向

```text
active_mask = 0x3F
```

### STOP

可以保留上一方向的active_mask，也可以填0。

## 8.3 停车触发

任一激活且有效的传感器连续达到：

```text
distance_i <= ULTRA_STOP_DISTANCE_MM
```

次数达到 `ULTRA_TRIGGER_COUNT` 后：

1. 对应 `stop_mask` 置位；
2. `vx_applied=0`；
3. `wz_applied=0`；
4. 写入ZLAC目标速度0；
5. `ULTRASONIC_STOP`置1；
6. `safety_state=OBSTACLE_STOP`；
7. 三个limit字段填0。

本阶段停车方式与Protocol 4.1中的STOP一致，不要求独立动态制动曲线。

## 8.4 障碍方向与退出

基础规则：

- 前方障碍阻止继续前进；
- 后方障碍阻止继续后退；
- 原地旋转时任意激活方向障碍阻止旋转；
- 允许机器人以人工维护低速向远离障碍的方向退出。

不得采用“任意一路近障碍就永远禁止所有方向运动”的规则。

## 8.5 传感器故障

如果：

```text
active_mask & fault_mask != 0
```

处理：

- 自主模式禁止继续向对应方向运动；
- 人工维护模式可以极低速向远离障碍方向退出；
- 不得把无效传感器视为无障碍；
- `ULTRASONIC_FAULT`置1。

Protocol 4.3不要求任意一路失效时整车永久FAULT_STOP。

---

# 9. 恢复规则

障碍停车后，解除必须满足：

1. 相关传感器连续有效；
2. 相关距离连续高于 `ULTRA_RELEASE_DISTANCE_MM`；
3. 连续帧数达到 `ULTRA_RELEASE_COUNT`；
4. 当前收到的是新的合法CMD_VEL。

解除后：

- 清除对应stop状态；
- 不恢复停车前缓存的旧速度；
- 只执行新收到的控制命令。

---

# 10. BASE_STATE新增状态

Protocol 4.3启用：

| bit | 名称 | 含义 |
| ---: | --- | --- |
| 5 | ULTRASONIC_STOP | 超声触发停车 |
| 6 | ULTRASONIC_FAULT | 至少一路相关超声无效 |
| 21 | ULTRASONIC_STALE | 超声数据超时 |

`safety_state`新增使用：

| 值 | 名称 |
| ---: | --- |
| `0x02` | OBSTACLE_STOP |

本阶段不启用：

- `SPEED_LIMITED`；
- `ULTRASONIC_LIMITED`；
- 动态速度limit；
- `hard_stop_mask`；
- 复杂异常原因分类。

---

# 11. 上位机ROS映射

上位机发布：

```text
/base/ultrasonic_state
```

可继续拆分为：

```text
/ultrasonic/us0
/ultrasonic/us1
/ultrasonic/us2
/ultrasonic/us3
/ultrasonic/us4
/ultrasonic/us5
```

每路可映射为：

```text
sensor_msgs/msg/Range
```

上位机应显示：

- 六路距离；
- valid_mask；
- fault_mask；
- active_mask；
- stop_mask；
- 当前停车原因。

---

# 12. 最小验收项目

## 12.1 采集与上报

- 六路编号与机械方向一致；
- 无效距离为 `0xFFFF`；
- 断开某一路时对应valid bit清零；
- fault_mask计算正确；
- 连续1000帧统计完成；
- 电机启停时通信基本稳定；
- 湿水、水雾和泡沫环境先记录误差，不宣称完全可靠。

## 12.2 基础停车

- 前方障碍阻止前进；
- 后方障碍阻止后退；
- 旋转时六路参与判断；
- 连续两帧触发有效；
- 恢复滞回不会反复启停；
- 障碍消失后不会恢复旧速度；
- 允许受控地向远离障碍方向退出；
- 超声停车原因能定位到具体传感器。

---

# 13. Protocol 4.3完成条件

同时满足：

1. Protocol 4.1、4.2全部通过；
2. 六路距离顺序和机械方向一致；
3. 采样频率和异常率已有实测记录；
4. valid_mask、fault_mask可靠；
5. 基础方向停车通过低速测试；
6. 恢复滞回不会自动恢复旧命令；
7. 传感器失效不会被误认为安全；
8. 超声波仍被定义为近距离辅助检测，不替代物理急停和激光雷达。

Protocol 4.3完成后，可把六路超声作为低速人工建图和后续自主运动的近距离补充输入。
