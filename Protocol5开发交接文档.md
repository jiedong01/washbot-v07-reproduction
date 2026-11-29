# 洗车机器人 Protocol 5 当前开发交接

更新时间：2026-09-04（模式26受监督低速记录完成：四路超声避障与单键控制表现正常；记录仍需人工复核）

远端上位机：`sunrise@10.10.32.38`

原始工作空间：`/home/sunrise/ros2_ws`

Protocol 5 开发 worktree：`/home/sunrise/protocol5_step6_20260821_151723`

Protocol 5 开发分支：`dev/protocol5-step6-20260821_151723`

当前 HEAD：`365e1d427dbc8be565f557c2370240606c42f565`（上位机 `protocol5` 分支，工作树 dirty）

实施基线：`origin/protocol4.4@13fa3d0fa32c088bab6cfab3090d11eae31b43ad`

当前正式协议文件 SHA-256：`57206401a44a9530376f677722c7cda975fa66a070549ab717b676ba479b6b2e`

目标仓库：`git@github.com:Aatrox114/washbot_ros2.git`

目标运行环境：Ubuntu + ROS 2 Humble；底盘上位机默认地址 `192.168.10.2`，下位机默认地址 `192.168.10.5:20001`

> 重要：上位机 `protocol5` 分支当前已运行单 `IMU_STATE` 数据链，但工作树包含大量未提交修改。任何部署都必须先审计完整 dirty worktree；不得只取历史 `4cd97bd...`，也不得恢复正式协议已取消的 `GYRO_STATE (0x08)`、Q30 四元数和 `/imu/gyro` 路径。

当前状态块：

```text
PROTOCOL5_WIRE_VERSION=0x01
PROTOCOL5_PROFILE=5.0
PROTOCOL5_FORMAL_NEW_FRAME_COUNT=5
PROTOCOL5_INERTIAL_SOURCE=SINGLE_IMU_STATE_0x07
PROTOCOL5_INDEPENDENT_GYRO=REMOVED_BY_FORMAL_PROTOCOL
PROTOCOL5_WORKTREE_HEAD=365e1d427dbc8be565f557c2370240606c42f565
PROTOCOL5_SPEC_ALIGNMENT=UNCOMMITTED_DIRTY_WORKTREE
PROTOCOL5_WORKTREE_STATE=DIRTY_UNCOMMITTED; SEE_GIT_STATUS
PROTOCOL5_PROTOCOL_FILE_SHA256=57206401a44a9530376f677722c7cda975fa66a070549ab717b676ba479b6b2e
PROTOCOL5_ISOLATED_BUILD=PASS_2026-08-24
PROTOCOL5_BASE_DRIVER_CTEST=PASS_24_OF_24_TARGETS_298_TESTS
PROTOCOL5_AFFECTED_BRINGUP_DECISION_PYTEST=PASS_90_TESTS
PROTOCOL5_CURRENT_LAUNCH_SMOKE=NOT_RERUN_AFTER_SPEC_ALIGNMENT
PROTOCOL5_ORIGINAL_ROS2_WS_INTEGRATED=YES_DIRTY_WORKSPACE
PROTOCOL5_REMOTE_GIT_PUSHED=NO
PROTOCOL5_MCU_FIRMWARE_INTEROP=PARTIAL_MODE26_LOW_SPEED_OBSERVED_REVIEW_REQUIRED
PROTOCOL5_REAL_CAMERA_SERVO=NOT_AVAILABLE_CAPABILITY_MISSING
PROTOCOL5_REAL_IMU=PASS_STATIC_20260827
PROTOCOL5_IMU_MCU_TX=PASS_STATIC_1501_SAMPLES_50.061HZ
PROTOCOL5_IMU_STATIC_ACCEPTANCE=PASS_20260827
PROTOCOL5_REAL_BASE_MOTION=PARTIAL_SUPERVISED_MODE26_20260904
FINAL_MOTION_CHAIN_READY=false
PROTOCOL5_DEBUG_BASE_MOTION=MODE26_NONZERO_ACTUAL_WHEEL_SPEED_OBSERVED_REVIEW_REQUIRED
PROTOCOL5_MODE26_SUPERVISED_RECORD=REQUIRES_REVIEW_20260904
PROTOCOL5_MODE26_RECORD_SHA256=c8e8774751da4184de8b83ec3356f145678b6f71773fc97fdd9f23574213ae88
PROTOCOL5_MODE26_ULTRASONIC=OBSERVED_NORMAL_WITH_OBSTACLE_STOP_SAMPLES
PROTOCOL5_MODE26_SINGLE_KEY=OBSERVED_W_A_D_E_STOP
PROTOCOL5_LAST_SAFE_STATE=STOPPED_20260904
MOTION_GATE_OUTPUT_ENABLED=false_BY_DEFAULT
```

本文中的 `PASS（代码/离线）` 只表示当前源码在隔离构建或测试中通过，不等于已经完成真实 MCU、真实传感器、真实舵机或真实底盘验收。

## 一、必须先知道的当前结论

- Protocol 5 的版本关系仍是 `Protocol 5 = final Protocol 4.4 baseline + Protocol 5 delta`。wire envelope 中的 `version` 固定为 `0x01`，不得改成 `0x05`。
- 当前正式 P5 只新增五类 wire frame：`DEVICE_INFO (0x05)`、`SYSTEM_STATE (0x06)`、`IMU_STATE (0x07)`、`MODE_COMMAND (0x14)`、`CAMERA_COMMAND (0x16)`。
- 当前正式协议不存在独立陀螺仪、`GYRO_STATE (0x08)`、`GYRO_ON_MCU` capability、Q30 姿态四元数、`/imu/gyro`、`gyro_link` 或第二套角速度源。
- `IMU_STATE (0x07)` 的 **44 B** payload 提供 `roll + pitch + yaw + gyro_xyz + accel_xyz + status + calib_state + temperature`。Host 仅在 `TILT_VALID && YAW_VALID` 时按 `q=Rz(yaw)·Ry(pitch)·Rx(roll)` 生成 orientation；`/imu/data_raw` 不发布 orientation。
- 当前单 IMU 对齐修改已在上位机 `protocol5` 工作区运行，并通过隔离构建、P5 核心测试和专项 Python 测试；2026-08-27 真实 `/imu/data` 静态验收通过。
- 这些对齐修改尚未提交。当前 HEAD `365e1d4...` 所在工作树仍 dirty，不能作为干净、可部署的协议提交。
- 当前 `/home/sunrise/ros2_ws` 工作树包含大量既有和 P5 未提交修改；后续必须先审计、备份并提交，再讨论正式集成或推送。
- `/home/sunrise/ros2_ws` 当前为 `protocol5` 分支，已有 P5 codec、launch、task coordinator 和真实 IMU 静态采集；但工作树很脏，不能把它当作已冻结的正式部署提交。
- 所有 `dev/protocol5-step*` 分支仍未出现在远端 Git heads 中；当前上位机 `protocol5` 分支也尚未形成干净的正式发布提交。
- P5 Robot mode 与 P4.4 底层 `ControlMode` 是两套正交状态，不得用 `MANUAL_MAPPING/AUTO_WORK` 替代 STOP/VELOCITY/QUICK_STOP/DISABLE。
- P5 保持 communication/session、运动抑制和传感器健康三个故障域。单个坏帧、超声 stale/fault、`ODOM_INVALID` 或 IMU stale/fault 不直接清 communication session。
- 任何障碍、模式切换或恢复事件都不得恢复旧 Twist；必须等待恢复后的新合法速度命令。
- 正式 P5 launch 仍默认 `task_role=idle`、`enable_final_output=false`，motion gate `output_enabled=false`，底盘授权默认 false。模式26只通过受监督、固定低速的人工入口验证，未开放最终自动运动输出。

## 二、当前完成度矩阵

| 项目 | 当前状态 | 可核验结论 |
|---|---|---|
| 正式协议文件同步 | PASS | 上位机 `/home/sunrise/ros2_ws/protocol5.md` 已同步当前正式协议；SHA-256 `57206401...9b6b2e` |
| P5 profile 与通用 envelope | PASS（代码/离线） | profile `5.0` 独立；wire `version=0x01`；P4.x 类型隔离保留 |
| 五类 P5 新帧 codec | WIP（44 B IMU） | 15/14/**44**/3/3 B payload；IMU golden CRC `E1 4F` |
| 独立 `GYRO_STATE` 删除 | PASS（代码/静态） | active source 中已删除 0x08 codec、capability、handler、topic、TF 和匹配缓存；测试保留“不得出现”断言 |
| `DEVICE_INFO` / `SYSTEM_STATE` ROS 映射 | PASS（代码/离线） | `/base/device_info`、`/base/system_state` 和对应消息仍存在 |
| 单 `IMU_STATE` wire 解码 | WIP | roll/pitch/yaw、gyro_xyz、accel_xyz、status、calib、temperature 与正式 **44 B** 布局一致 |
| 单 IMU ROS bridge | PASS（代码/离线） | yaw→quaternion；gyro→angular velocity；accel→linear acceleration；按有效位标记 covariance |
| ROS 惯性 topic | PASS（代码/静态） | base driver 发布 `/imu/data` 与 `/imu/data_raw`；不再发布 `/imu/gyro` |
| IMU stale/fault 与时钟映射 | PASS（代码/离线） | 单一 IMU availability、默认 200 ms stale、MCU boot/stamp 映射；异常不清 session |
| P5 runtime 故障域 | PASS（代码/离线） | communication、motion inhibit、command generation、odom/ultrasonic/IMU availability 分离 |
| `MODE_COMMAND` / `CAMERA_COMMAND` | PASS（既有 Host 代码/旧 loopback） | 非零 session、独立 seq、立即发送、1 Hz 重发和 SYSTEM_STATE 回显状态机保留 |
| 2026-09-04 模式26四路超声避障与单键控制 | PASS（受监督记录；待人工复核） | 187.946 s；W/A/D/E/STOP 均有记录；ULTRASONIC、BASE_STATE 和实际轮速样本完整；记录器仍返回 `SUPERVISED_RECORD_REQUIRES_REVIEW` |
| 当前协议版本 Mode/Camera loopback | NOT RERUN | 2026-08-24 只重跑构建/CTest/专项 Python；未重跑 UDP loopback |
| 正式 P5 配置与 launch | PASS（代码/测试） | `base_driver_protocol5.yaml`、`motion_chain_protocol5.yaml`、`washbot_protocol5.launch.py` 已去除 Gyro 参数 |
| 任务协调与准入 | PASS（代码/专项测试） | 只要求单 IMU availability；mode/camera 与 external inhibit 逻辑保留 |
| 最终速度唯一链 | PASS（静态） | `/cmd_vel_* → /cmd_vel_final → base_driver_node` 安全链保持，无新增旁路 |
| 2026-08-24 隔离构建 | PASS | `washbot_msgs` + `washbot_base_driver` 单 worker、`-O0 -g0` 构建完成 |
| 2026-08-24 base driver 测试 | PASS | 24/24 CTest target；298 tests，0 errors/failures/skips |
| 2026-08-24 受影响专项 Python 测试 | PASS | bringup/motion gate/decision 共 90 passed |
| 当前协议版本完整 bringup/decision colcon 测试 | PARTIAL | 只跑了受影响的 90 个专项测试，没有重跑两个包的完整测试集 |
| 当前协议版本无硬件启动冒烟 | NOT RERUN | 8 月 21 日冒烟对应旧双传感器草案，不能代替当前单 IMU 启动证据 |
| 上位机 `~/ros2_ws` P5 源码 | PRESENT（dirty） | 当前 `protocol5` 分支已有 P5 codec、launch、coordinator 和 IMU 静态链；尚未形成干净提交 |
| 当前对齐修改提交 | NO | P5 源码和协议文档仍有未提交修改，尚未形成可部署提交 |
| 推送远端 Git | NO | `git ls-remote --heads origin 'refs/heads/dev/protocol5*'` 无结果 |
| 真实 P5 MCU 联调 | PARTIAL | 通信、session、MODE、人工低速命令接收、IMU 静态数据链和模式26非零实际轮速已观测；ZLAC 写入 ACK、故障恢复和完整运动签署仍缺失 |
| 真实 Camera 舵机 | NOT AVAILABLE | `capability_bits=0x00000009` 未声明 `CAMERA_SERVO` 或 `CAMERA_FEEDBACK` |
| 真实 IMU / MCU TX | PASS（静态） | 30.001 s、1501 个有效样本、50.061 Hz；最大接收间隔 0.023991 s |
| 真实 IMU 标定与外参 | NOT TESTED/TBD | 型号、量程、采样率、yaw 来源、外参、covariance 未冻结 |
| 真实底盘运动 | PARTIAL（受监督低速） | 2026-09-02 短脉冲曾出现 `vx_actual=0`；2026-09-04 模式26记录到 `vx_actual` 最大 25 mm/s、左右轮速最大 26/27 mm/s。仍缺 ZLAC 写入 ACK、制动/超时/故障恢复和现场签署，不能开放最终运动 |

## 三、当前正式 Protocol 5 合同

### 3.1 通用 wire envelope

```text
AA 55 | version | type | seq | len | payload | crc_L crc_H
```

| 项目 | 合同 |
|---|---|
| 产品 profile | `5.0` |
| wire `version` | 固定 `0x01` |
| `seq` / `len` | `uint16 LE` |
| 多字节字段 | 小端；有符号数为二进制补码 |
| 最大 payload | 64 B |
| CRC | CRC16-MODBUS，初值 `0xFFFF`，多项式 `0xA001`，低字节先发 |
| CRC 范围 | 从首个 `0xAA` 到 payload 最后一字节，不含 CRC |
| 完整帧长度 | `10 + len` |

### 3.2 正式消息类型

| Type | 方向 | 名称 | Payload | 处理 |
|---:|---|---|---:|---|
| `0x01` | Host→MCU | `CMD_VEL` | 10 B | 继承 P4.4 |
| `0x02` | MCU→Host | `BASE_STATE` | 64 B | 继承 P4.4 |
| `0x03` | MCU→Host | `ULTRASONIC_STATE` | 29 B | 继承 P4.4 |
| `0x05` | MCU→Host | `DEVICE_INFO` | 15 B | P5 新增 |
| `0x06` | MCU→Host | `SYSTEM_STATE` | 14 B | P5 新增 |
| `0x07` | MCU→Host | `IMU_STATE` | **44 B** | P5 新增；完整 RPY 单一惯性帧 |
| `0x10` | Host→MCU | `SET_PARAM` | 10 B | 继承 P4.4 |
| `0x11` | MCU→Host | `PARAM_REPORT` | 继承 P4.4 | 继承 P4.4 |
| `0x12` | Host→MCU | `CLEAR_FAULT` | 6 B | 继承 P4.4 |
| `0x14` | Host→MCU | `MODE_COMMAND` | 3 B | P5 新增 |
| `0x16` | Host→MCU | `CAMERA_COMMAND` | 3 B | P5 新增 |
| `0x7E` | MCU→Host | `ACK` | 继承 P4.4 | 配置类事务 |
| `0x7F` | MCU→Host | `NACK` | 继承 P4.4 | 配置类事务 |

当前代码为保持既有 P4.4 参数读取闭环，仍保留 `GET_PARAM (0x13)`。正式 P5 类型表未列出 0x13，该项仍需协议负责人书面确认，不能在 MCU 联调时默认为双方已经冻结。

### 3.3 DEVICE_INFO capability

当前正式 capability 只有：

| Bit | Mask | 名称 |
|---:|---:|---|
| 0 | `0x00000001` | `ULTRASONIC` |
| 1 | `0x00000002` | `CAMERA_SERVO` |
| 2 | `0x00000004` | `CAMERA_FEEDBACK` |
| 3 | `0x00000008` | `IMU_ON_MCU` |
| 4–31 | — | Reserved；发送端置 0，接收端忽略未知位 |

正式硬件要求 `IMU_ON_MCU=1`。不存在 `GYRO_ON_MCU`。

### 3.4 SYSTEM_STATE、Mode 与 Camera

`SYSTEM_STATE` 14 B payload：

```text
boot_id:u16 | session_id_echo:u16 | stamp_ms:u32 |
mode:u8 | state:u8 | camera_target:u8 | camera_state:u8 | fault_code:u16
```

Robot mode：`IDLE=0`、`MANUAL_MAPPING=1`、`MANUAL_NAVIGATION=2`、`AUTO_MAPPING=3`、`AUTO_NAVIGATION=4`、`AUTO_WORK=5`。

`AUTO_MAPPING` 当前只保留协议接口；自主探索未实现时，SYSTEM_STATE 必须回报 `NOT_IMPLEMENTED`。

Camera target：`UNKNOWN=0`、`LEVEL=1`、`DOWN=2`。Host 只允许发送 LEVEL 或 DOWN。

Camera state：`UNKNOWN=0`、`MOVING=1`、`READY=2`、`FAULT=3`、`ACCEPTED_UNVERIFIED=4`。只有可靠位置反馈证明机械机构到位时才能回报 READY。

MODE/CAMERA 命令都携带当前非零 `session_id`，新请求立即发送，并以 1 Hz 幂等重发；确认来自当前 boot/session 的 SYSTEM_STATE 回显，不依赖同步 ACK。

## 四、单 IMU_STATE 正式数据链

### 4.1 44 B payload（完整 RPY）

| Offset | 字段 | 类型 | 单位 |
|---:|---|---|---|
| 0 | `stamp_ms` | `uint32 LE` | ms |
| 4 | `roll` | `int32 LE` | mrad |
| 8 | `pitch` | `int32 LE` | mrad |
| 12 | `yaw` | `int32 LE` | mrad |
| 16 | `gyro_x` | `int32 LE` | mrad/s |
| 20 | `gyro_y` | `int32 LE` | mrad/s |
| 24 | `gyro_z` | `int32 LE` | mrad/s |
| 28 | `accel_x` | `int32 LE` | mm/s² |
| 32 | `accel_y` | `int32 LE` | mm/s² |
| 36 | `accel_z` | `int32 LE` | mm/s² |
| 40 | `status` | `uint8` | bit mask |
| 41 | `calib_state` | `uint8` | enum |
| 42 | `temperature_cdeg` | `int16 LE` | 0.01 °C |

正式 IMU status：

| Bit | 名称 | Host 行为 |
|---:|---|---|
| 0 | `ACCEL_VALID` | 允许使用三轴线加速度 |
| 1 | `GYRO_VALID` | 允许使用三轴角速度 |
| 2 | `TILT_VALID` | roll 与 pitch 均可用 |
| 3 | `YAW_VALID` | yaw 可用 |
| 4 | `SATURATED` | 记录量程饱和诊断 |
| 5 | `SENSOR_FAULT` | 不把该帧作为完整有效 EKF 测量 |
| 6–7 | Reserved | 发送端置 0；Host 忽略未知位 |

标定状态只看 `calib_state`，不再使用 status 内 CALIBRATED bit。

### 4.2 ROS 映射

```text
/imu/data_raw
  orientation unavailable
  angular_velocity <- gyro
  linear_acceleration <- accel（含重力）

/imu/data
  orientation <- q=Rz(yaw)·Ry(pitch)·Rx(roll) 仅当 TILT_VALID && YAW_VALID
  angular_velocity / linear_acceleration 同 raw（按各自 VALID）
```

若某一有效位为 0，Host 把对应 covariance 首项设为 `-1`。未完成实测标定时默认 covariance 必须标 unknown，禁止全 0 冒充完美测量。

正式数据 owner 是 `base_driver_node`：

| Topic | 用途 |
|---|---|
| `/imu/data` | EKF/SLAM/Localization 的正式单 IMU 输入 |
| `/imu/data_raw` | 调试/标定；无 orientation |

不得新增 `/imu/gyro`，也不得让旧占位 bridge、雷达 IMU 或第二节点重复发布正式 P5 topic。

### 4.3 时间、坐标与 stale

- IMU 数据按 ROS `base_link` 右手系定义：`+x` 前、`+y` 左、`+z` 上；逆时针 yaw/gyro_z 为正。
- MCU 必须完成实际安装方向到 `base_link` 的轴向映射，Host 不猜测未声明的轴向。
- `stamp_ms` 是 MCU 自本次启动后的单调采样时间，与 SYSTEM_STATE 使用同一时间基准。
- `LowerClockMapper` 依赖当前非零 boot 的时间锚；无锚时不使用 UDP 到达时间冒充采样时间。
- 当前默认 IMU stale timeout 为 200 ms；stale/fault 停止新 EKF 更新并报告诊断，但不清 communication session。
- `base_link→imu_link` 当前仍是零平移、单位旋转占位，不能写成真实机械外参。

## 五、2026-08-24 协议对齐修改

### 5.1 已删除的旧草案实现

当前 32 个 tracked 修改从 active source 中删除：

- `MessageType::GyroState (0x08)`、20 B `GYRO_STATE` codec 和 golden vector；
- `GYRO_ON_MCU` capability；
- IMU Q30 `q_w/q_x/q_y/q_z` wire 字段和四元数归一化逻辑；
- 独立 `GyroState`、Gyro cache、IMU/Gyro 20 ms 配对和旧样本匹配逻辑；
- `/imu/gyro`、`gyro_topic`、`gyro_frame`、`gyro_link`；
- `gyro_availability`、`require_gyro` 和任务准入中的第二传感器要求；
- EKF 与 launch 中所有独立 Gyro 参数和 owner 表述。

### 5.2 已加入或调整的当前实现

- `ImuState` 对齐为 roll/pitch/yaw、gyro_xyz、accel_xyz、status、calib、temperature 的正式 **44 B** 布局；
- DeviceInfo golden capability 正式示例 `0x0F`；
- IMU golden vector 更新为 CRC **`0x4FE1`（wire `E1 4F`）**，`len=0x002C`；
- inertial bridge 改为单一 IMU 样本、单一 availability 和单一 stale 计数；
- yaw 按 mrad 转 rad 后生成 quaternion；角速度与加速度分别按有效位映射；
- base driver、diagnostics、BaseLinkState、motion gate 和 task coordinator 删除独立 Gyro 状态；
- mapping/navigation/workbay launch 的 `require_protocol5_inertial` 现在只表示要求 P5 IMU；
- URDF 删除临时 `gyro_link`，只保留待真实外参替换的 `imu_link`；
- 单元测试和静态 surface 测试同步更新，并明确断言 active source 不得恢复旧 Gyro handler/topic。

关键文件：

- `src/washbot_base_driver/include/washbot_base_driver/protocol5.hpp`
- `src/washbot_base_driver/src/protocol5.cpp`
- `src/washbot_base_driver/include/washbot_base_driver/protocol5_inertial_bridge.hpp`
- `src/washbot_base_driver/src/protocol5_inertial_bridge.cpp`
- `src/washbot_base_driver/include/washbot_base_driver/protocol5_ros.hpp`
- `src/washbot_base_driver/src/base_driver_node.cpp`
- `src/washbot_bringup/config/ekf_localization_imu.yaml`
- `src/washbot_bringup/launch/washbot_protocol5.launch.py`
- `src/washbot_decision/washbot_decision/protocol5_task_coordinator.py`
- `src/washbot_msgs/msg/BaseLinkState.msg`
- `src/washbot_msgs/msg/DeviceInfo.msg`

## 六、communication、运动与传感器故障域

### 6.1 保留的状态模型

`Protocol5RuntimeController` 继续独立维护：

- communication state、session、boot、STOP echo 和实际零速确认；
- `communication_ready` 与 `communication_rearm_required`；
- `motion_inhibited`、原因 mask、command generation 和 fresh Twist 要求；
- odom、ultrasonic、单 IMU availability；
- 坏帧、丢帧、stale 和 sensor fault 诊断。

P4.4 仍使用原 `Protocol44SessionController`，不得用 P5 runtime 静默替换 P4.4 行为。

### 6.2 事件—恢复矩阵

| 事件 | communication/session | 运动命令 | 恢复要求 |
|---|---|---|---|
| 单个 CRC/长度/semantic-invalid/未知 type | 保持 | 丢当前帧，不恢复旧命令 | 无通信 rearm |
| transport 失败、BASE_STATE 硬超时/失联 | 重建 | 清旧 Twist、generation 递增 | STOP→echo→实际零速→显式 rearm→新 Twist |
| boot 变化、可靠 session echo 失配 | 重建 | 清旧 Twist | 同上 |
| 超声危险、持续 stale/fault | 保持 | 抑制并清旧 Twist | 传感器恢复后仍要求新 Twist |
| `ODOM_INVALID` | 保持 | 不等同通信丢失 | 停止无效 odom/TF；恢复后重新准入 |
| IMU stale/fault | 保持 | 不直接触发 MCU 硬急停 | 新有效 IMU 样本恢复，不复制旧数据 |
| Robot mode 实际改变 | 保持 | 清旧 Twist、generation 递增 | 切换后的新 Twist |

### 6.3 唯一速度链

```text
/cmd_vel_nav | /cmd_vel_teleop | /cmd_vel_task
                    ↓
             /cmd_vel_selected
                    ↓
             velocity_smoother
                    ↓
             /cmd_vel_smoothed
                    ↓
             collision_monitor
                    ↓
        /cmd_vel_collision_safe
                    ↓
                motion_gate
                    ↓
              /cmd_vel_final
                    ↓
             base_driver_node
                    ↓
                 CMD_VEL
```

协议中的 `/cmd_vel → base_driver_node` 是逻辑简写。当前部署必须保留上述完整安全链，不得新增绕过 motion gate 的第二速度入口。

## 七、ROS 接口与安全默认值

### 7.1 主要 P5 ROS 接口

| Topic | 类型 | 作用 |
|---|---|---|
| `/base/mode_command` | `std_msgs/msg/UInt8` | Robot mode 请求 |
| `/base/camera_command` | `std_msgs/msg/UInt8` | LEVEL/DOWN 请求 |
| `/base/device_info` | `washbot_msgs/msg/DeviceInfo` | DEVICE_INFO bridge |
| `/base/system_state` | `washbot_msgs/msg/SystemState` | SYSTEM_STATE bridge |
| `/base/link_state` | `washbot_msgs/msg/BaseLinkState` | communication、inhibit、odom/ultrasonic/IMU availability |
| `/base/communication_rearm_ack` | `std_msgs/msg/UInt64` | 跨进程 rearm generation 确认，不是 wire 命令 |
| `/imu/data` | `sensor_msgs/msg/Imu` | 正式单 IMU 融合输入 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 调试/标定输入 |
| `/protocol5/task_admission/allowed` | `std_msgs/msg/Bool` | 任务准入结果 |
| `/protocol5/task_admission/reason` | `std_msgs/msg/String` | fail-closed 原因 |
| `/motion_gate/external_inhibit` | `std_msgs/msg/Bool` | P5 任务准入接入 motion gate |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 链路、BASE、ULTRA、DEVICE、SYSTEM、Mode、Camera、IMU 与错误计数 |

### 7.2 关键安全默认值

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `protocol_version` | `5.0` | 产品 profile，不是 wire version |
| `cmd_topic` | `/cmd_vel_final` | 唯一最终速度入口 |
| `protocol44_base_acceptance_authorized` | `false` | 底盘授权默认关闭，历史命名保留 |
| `task_role` | `idle` | 不准入实际任务 |
| `enable_final_output` | `false` | 正式 launch 默认不输出到底盘 |
| motion gate `output_enabled` | `false` | 配置层第二道部署锁 |
| `require_imu` | `true` | 任务默认要求单 P5 IMU available |
| `allow_unverified_camera` | `false` | 默认不接受 `ACCEPTED_UNVERIFIED` 作为 READY |
| `imu_stale_threshold_ms` | `200` | 单 IMU stale 初始值 |
| `device_info_timeout_ms` | `2500` | DEVICE freshness |
| `system_state_timeout_ms` | `500` | SYSTEM freshness |
| `mode_command_resend_ms` | `1000` | Mode/Camera 1 Hz 幂等重发 |
| `publish_tf` | `false` | 防止默认产生重复 odom TF owner |

## 八、当前 Git 与工作区身份

### 8.1 原始 `~/ros2_ws`

```text
path   = /home/sunrise/ros2_ws
branch = fix/protocol44-post-merge-regressions-20260818
HEAD   = f031bc86ae9c7582372957da14f79e101b9b2510
state  = DIRTY_WITH_EXISTING_USER_CHANGES
P5 codec/launch/coordinator = ABSENT
P5 handoff document = UNTRACKED
```

该目录包含大量既有修改、删除、未跟踪生成物、地图、校准和其他项目状态。不得在此目录执行 `git reset --hard`、`git clean`、批量覆盖或未经审计的 merge/cherry-pick。

### 8.2 P5 开发 worktree

```text
path   = /home/sunrise/protocol5_step6_20260821_151723
branch = dev/protocol5-step6-20260821_151723
HEAD   = 4cd97bd0b422fb60afb94804c03b983c8e3a87a8
base   = 13fa3d0fa32c088bab6cfab3090d11eae31b43ad
state  = 32 TRACKED MODIFIED + protocol5.md UNTRACKED
push   = NOT PUSHED
```

历史六个提交仍保留：

| 步骤 | 提交 | 说明 |
|---:|---|---|
| 1 | `d8ea542...` | profile 与旧草案 codec |
| 2 | `5cb1dac...` | ROS interface surface |
| 3 | `561772a...` | runtime safety 解耦 |
| 4 | `bd1c933...` | Mode/Camera command state |
| 5 | `49f2143...` | 旧版 IMU + 独立 Gyro bridge |
| 6 | `4cd97bd...` | 旧版 deployment/task admission |

这些提交可作为开发历史，但不能单独代表当前正式协议。当前协议一致状态必须包含 2026-08-24 的未提交 diff。

## 九、2026-08-24 验证证据

### 9.1 隔离构建

构建没有使用 worktree 内的 `build/install/log`，而是使用：

```text
build   = /tmp/protocol5_spec_sync_build_20260824
install = /tmp/protocol5_spec_sync_install_20260824
log     = /tmp/protocol5_spec_sync_log_20260824
```

资源策略：单 executor、单 worker、`MAKEFLAGS=-j1`、`CMAKE_BUILD_PARALLEL_LEVEL=1`、`-O0 -g0`。

结果：

```text
washbot_msgs        PASS
washbot_base_driver PASS
Summary             2 packages finished [10min 24s]
```

### 9.2 base driver CTest

在加载 `/opt/ros/humble/setup.sh` 和隔离 install 后运行：

```text
24/24 CTest targets passed
298 tests
0 errors
0 failures
0 skipped
```

覆盖当前 P5 codec、正式 golden vectors、ROS 映射、单 IMU bridge、Mode/Camera、runtime，以及 P4/P4.4 session/control/maintenance 回归。

### 9.3 受影响专项 Python 测试

以下测试文件共 `90 passed in 2.76s`：

- `test_protocol5_inertial_owner.py`
- `test_protocol5_launch.py`
- `test_motion_gate.py`
- `test_motion_gate_node.py`
- `test_protocol5_task_coordinator.py`

这些结果证明删除 `require_gyro`、`gyro_availability`、`/imu/gyro` 后，相关 launch、motion gate 和任务准入的代码级合同仍通过。

### 9.4 尚未补齐的当前版本证据

- 未重跑 washbot_bringup 与 washbot_decision 的完整 colcon 测试集；
- 未重跑当前单 IMU 版本的 localhost/隔离 UDP 启动冒烟；
- 未执行当前单 IMU golden frame 的 MCU loopback/pcap；
- 2026-08-27 已验证真实 `/imu/data` 静态样本、频率、接收间隔和 header 时间连续性；DEVICE/SYSTEM 当前周期与完整故障回显仍待补充；
- 未验证真实 Camera LEVEL/DOWN、反馈与故障；
- 未验证真实 EKF、SLAM、Localization 或 Nav2；
- 2026-09-04 已完成一次受监督、固定低速的模式26人工测试，观察到四路超声状态变化、障碍停止样本和非零实际轮速；记录仍需人工复核，完整 STOP/制动/超时/故障恢复和 soak 尚未签署。

8 月 21 日旧双传感器草案的 loopback、三 topic、IMU/Gyro 配对或启动冒烟记录只能作为历史开发证据，不能继续写成当前正式协议的 PASS。

### 9.5 2026-08-27 真实 IMU 静态验收

验收工具监听真实 `/imu/data`，未发送速度、模式或摄像头命令。该项证明 MCU→Protocol 5→Host→ROS
的静态 IMU 数据链可用，不覆盖动态旋转轴向、故障/stale 恢复、EKF/SLAM、Camera 或底盘运动。

```text
remote: sunrise@10.10.32.38
workspace: /home/sunrise/ros2_ws
topic: /imu/data
frame_id: imu_link
duration: 30.001115723 s
samples: 1501 (valid=1501)
rate: 50.060747095 Hz
maximum_receive_gap: 0.023990639 s
maximum_header_gap: 0.020000000 s
maximum_yaw_step: 0.0 rad
gyro_peak_abs: x=0.0, y=0.0, z=0.0 rad/s
accel_mean: x=-0.028150567, y=-0.118403731, z=9.973071286 m/s²
accel_z_error_max: 0.196350000 m/s²
quaternion_norm_error_max: 0.0
result: PASS
report: /home/sunrise/ros2_ws/acceptance/protocol5/protocol5_imu_static_20260827_181652.json
report_sha256: 7774778d107fca0012e56e34ac3af26ebf55d28f4a5658ae614f06b1ab710d3b
```

默认 `enable_final_output=false` 和 motion gate 锁定保持不变。

### 9.6 2026-09-04 模式26受监督记录

远端 `bash debug.sh 26` 已完成一次受监督低速人工测试。记录器明确不自动推断运动
PASS，JSON 的 `result` 仍为 `SUPERVISED_RECORD_REQUIRES_REVIEW`；本节只登记可复核
的观测，不替代现场验收签署。

```text
remote: sunrise@10.10.32.38
workspace: /home/sunrise/ros2_ws
protocol_version: 5.0
cmd_topic: /cmd_vel_real_test
duration: 187.945564283 s
commands: 1924 (W=658, A=384, D=160, E=336, STOP=386)
base_samples: 9385
ultrasonic_samples: 3755
ultrasonic_valid_mask: 0x0F（3752/3755；其余为0x0E）
ultrasonic_active_mask: 0x00/0x01/0x03/0x0F
ultrasonic_hard_stop_mask: 0x01/0x02/0x04（有观测）
base_ultrasonic_stop: true（569个BASE_STATE样本）
ultrasonic_stale: false；ultrasonic_fault: false；stop_mask/fault_mask: 0
vx_command/applied_max: 50/49 mm/s
vx_actual_max: 25 mm/s
left/right_wheel_velocity_max: 26/27 mm/s
teleop_cleanup: publisher正常退出；已发送零速burst；recorder和base_driver已停止
result: SUPERVISED_RECORD_REQUIRES_REVIEW
evidence: /tmp/washbot_debug_sunrise_0/protocol43b_supervised_20260904_102109.json
evidence_sha256: c8e8774751da4184de8b83ec3356f145678b6f71773fc97fdd9f23574213ae88
checksum_file: /tmp/washbot_debug_sunrise_0/protocol43b_supervised_20260904_102109.json.sha256
```

该记录支持“四路超声避障链和单键控制可用”的当前判断，也显示本次人工低速命令已
出现非零 `vx_actual` 和左右轮速反馈。由于没有逐次 ZLAC 写入 ACK、制动/超时/故障恢复
案例的现场签署，不能据此将最终运动 gate 或自动运动标记为 ready。

## 十、推荐构建与测试命令

在当前未提交修改完成审计并建立新的干净验证 worktree 后，使用独立目录：

```bash
source /opt/ros/humble/setup.bash
cd /home/sunrise/<protocol5_verified_worktree>

export CMAKE_BUILD_PARALLEL_LEVEL=1
export MAKEFLAGS=-j1

colcon --log-base /tmp/protocol5_verify_log build \
  --executor sequential \
  --parallel-workers 1 \
  --packages-up-to washbot_bringup washbot_decision \
  --build-base /tmp/protocol5_verify_build \
  --install-base /tmp/protocol5_verify_install \
  --cmake-args \
    -DBUILD_TESTING=ON \
    '-DCMAKE_CXX_FLAGS=-O0 -g0' \
    '-DCMAKE_CXX_FLAGS_RELEASE=-O0 -g0 -DNDEBUG'

source /tmp/protocol5_verify_install/setup.bash
colcon test \
  --build-base /tmp/protocol5_verify_build \
  --install-base /tmp/protocol5_verify_install \
  --packages-select washbot_base_driver washbot_bringup washbot_decision

colcon test-result \
  --test-result-base /tmp/protocol5_verify_build \
  --all
```

远端约 2.5 GiB RAM、无 swap，Release `-O3` 或多包并行曾造成 OOM/SSH 中断。无明确退出码时不得写成 PASS，也不要擅自创建永久 swap 或结束用户进程。

## 十一、真实部署前最低条件

至少完成以下事项后，才可以讨论 `enable_final_output=true`：

1. 审计并提交当前 32 文件单 IMU 协议对齐修改，提交中包含正式协议文件或明确的受控文档来源；
2. 在干净 integration worktree 合入目标业务分支，完成全量低内存构建和 P4/P4.4/P5 回归；
3. 重做当前协议版本的 localhost 启动冒烟，确认没有 `/imu/gyro`、第二 IMU owner 或第二速度旁路；
4. MCU 固件身份、profile 5.0、DEVICE capability 和 build ID 已核对；
5. DEVICE/SYSTEM/IMU 的长度、周期、单位、状态位、时间、回绕和错误处理完成零运动联调；IMU 静态样本已通过，动态与故障域仍待验证；
6. MODE/CAMERA 的非零 session、1 Hz 重发和 SYSTEM_STATE 回显完成真机闭环；
7. IMU 型号、yaw 来源、轴向、静态值、温漂、外参和 covariance 完成签署；
8. Camera LEVEL/DOWN、机械极限、反馈能力和 READY 条件完成签署；
9. 物理急停可用，机器人架空或位于隔离试验区，现场监管到位；
10. 先完成零运动，再完成受限低速、STOP、制动和障碍恢复，最后才逐步开放 mapping/navigation/auto-work。

## 十二、已知限制与待确认事项

1. **最终 P4.4 parent**：当前实现使用 `13fa3d0...`，产品级最终 parent 仍需负责人冻结。
2. **当前对齐修改未提交**：`4cd97bd...` 不是正式单 IMU 状态，必须优先形成可追溯提交。
3. **`GET_PARAM (0x13)`**：当前 Host 兼容实现保留，正式 P5 类型表未列出，需书面确认。
4. **Camera 硬件**：PWM/角度、安装方向、机械极限、执行 owner、反馈类型和 READY 条件未冻结。
5. **SYSTEM_STATE fault_code**：非零编码表仍为 TBD，Host 不得凭名称猜测恢复动作。
6. **IMU 产品参数**：型号、量程、采样率、yaw 来源、安装位置、旋转外参、covariance 和真实 stale 阈值待真机确定。
7. **IMU acceleration 语义**：正式协议默认包含重力；若 MCU 输出去重力线加速度，必须修改双方文档和测试，不能混用。
8. **TF 占位**：当前 `base_link→imu_link` 的单位旋转/零平移不是机械标定结论。
9. **capability 缺失策略**：未知位忽略已实现；缺少 `IMU_ON_MCU` 时是仅诊断还是拒绝任务仍需产品策略。
10. **AUTO_MAPPING**：自主探索未实现，必须保持 `NOT_IMPLEMENTED`。
11. **完整回归缺口**：当前已完成 P5 核心离线测试和真实 IMU 静态验收，尚未完成当前版本全工作空间回归和启动冒烟。
12. **真实硬件阻塞**：IMU 静态链已通过，但动态 IMU、Camera capability、故障清除、制动和底盘运动仍无签署。

## 十三、后续维护顺序

1. 冻结当前 `protocol5.md` SHA-256 和 P4.4 parent；
2. 在 P5 worktree 审查 32 个 tracked 修改，确认没有混入无关改动；
3. 将 `protocol5.md` 纳入受控文档位置或记录其唯一外部来源；
4. 提交“旧双惯性草案 → 正式单 IMU_STATE”对齐修改；
5. 从该提交建立新的干净 integration/verify worktree；
6. 跑全量低内存构建、P5 定向测试和 P4/P4.4 回归；
7. 重做 localhost/隔离 UDP 启动冒烟和正式 five-frame golden loopback；
8. 与 MCU 完成零运动联调，静态 IMU 已通过，再完成 Camera 和 IMU 动态验收；
9. 完成 communication 重建、rearm、超声/odom/IMU 故障域验证；
10. 受监管完成低速 base-only、mapping、navigation、auto-work 分级验收；
11. 证据签署后再推送/合并正式分支，并更新本文顶部状态块和完成度矩阵。

## 十四、明确禁止事项

- 禁止把 wire `version` 改为 `0x05`；
- 禁止恢复 `GYRO_STATE (0x08)`、`GYRO_ON_MCU`、Q30 四元数或第二角速度源；
- 禁止恢复 `/imu/gyro`、`gyro_link`、`require_gyro` 或 `gyro_availability`；
- 禁止只部署 `4cd97bd...` 并声称符合当前正式协议；
- 禁止在 P4/P4.4 profile 静默接受 P5 type；
- 禁止把 Robot mode 和底层 ControlMode 合并；
- 禁止因单个坏帧、ODOM_INVALID 或 IMU stale/fault 清 communication session；
- 禁止在超声、模式或通信恢复后恢复旧 Twist；
- 禁止新增绕过 motion gate 的第二速度入口；
- 禁止用 UDP 到达时间冒充 MCU 采样时间；
- 禁止把临时 identity TF、全 0 covariance 写成“已标定”；
- 禁止把离线/fake/localhost PASS 写成真机 PASS；
- 禁止在原始脏 `~/ros2_ws` 执行破坏性 Git 命令或无审计覆盖；
- 禁止未经急停、隔离区、监管和前置证据开启最终运动输出、Nav2 自动运动或自动洗车。

## 十五、接手检查清单

### 协议与代码身份

- [x] 核对上位机 `protocol5.md` SHA-256 为 `57206401...9b6b2e`；
- [ ] 确认正式新帧只有 0x05/0x06/0x07/0x14/0x16；
- [ ] 确认 IMU_STATE 是 roll+pitch+yaw + gyro_xyz + accel_xyz 的 **44 B** payload；
- [ ] 确认 active source 不存在独立 Gyro frame/topic/state；
- [ ] 确认 wire `version=0x01`；
- [ ] 确认 `GET_PARAM=0x13` 的协议归属仍待冻结。

### Git 与工作区

- [ ] 核对原始 `~/ros2_ws` 分支、HEAD 和完整 dirty 状态；
- [ ] 核对上位机 `protocol5` 分支 HEAD 为 `365e1d4...` 且工作树仍 dirty；
- [ ] 核对 tracked diff SHA-256 为 `1f125947...8706`；
- [ ] 在提交前运行 `git diff --check` 并审查 staged 文件集合；
- [ ] 不覆盖原始用户改动，不删除历史 worktree；
- [ ] 推送前确认目标分支、远端 head 和提交身份。

### 构建与离线验证

- [ ] 使用独立 build/install/log、单 worker 和 `-O0 -g0`；
- [ ] 跑 P5 codec/ROS/runtime/mode/inertial/launch/task tests；
- [ ] 跑 P4/P4.4 session/control/maintenance 和 bringup 回归；
- [ ] 复核 `/imu/data` 与 `/imu/data_raw` 的唯一 owner；
- [ ] 复核不存在 `/imu/gyro` 和第二速度旁路；
- [ ] 重做当前版本启动冒烟与 five-frame golden loopback；
- [ ] 明确记录任何 skip、deselect、环境失败或既有 lint 问题。

### 真机与部署

- [ ] 核对 DEVICE profile、firmware、hardware、capability、build ID；
- [ ] 核对 SYSTEM boot/session/mode/task/camera/fault；
- [x] 核对 IMU 静态 yaw/gyro/accel、frame_id、频率和时间连续性（2026-08-27）；
- [ ] 核对动态轴向、status/calib/temperature/回绕及故障/stale 行为；
- [ ] 核对坏帧、stale/fault 不清 session；
- [ ] 完成 Camera 机械、反馈与 READY 条件验收；
- [ ] 完成 IMU 轴向、静态值、外参和 covariance 签署；
- [ ] 急停、架空/隔离区和现场监管到位；
- [ ] 零运动、受限低速、障碍恢复和制动证据已签署；
- [ ] 默认继续保持 `enable_final_output=false`。

## 十六、本文核验来源

正式协议来源与上位机副本：

- 原始来源：`/home/bot/桌面/protocol5.md`
- 原始来源 SHA-256：`76b7518f798d29e2860ee4cc39c1a684e4e3cb8f5f9fe3eb1cb33554c3169023`
- 上位机收口副本：`/home/sunrise/ros2_ws/protocol5.md`
- 上位机收口副本 SHA-256：`57206401a44a9530376f677722c7cda975fa66a070549ab717b676ba479b6b2e`

远端代码与 Git：

- `/home/sunrise/ros2_ws`
- `/home/sunrise/protocol5_step6_20260821_151723`
- `origin/protocol4.4@13fa3d0...`
- `dev/protocol5-step6-20260821_151723@4cd97bd...` 加 2026-08-24 未提交对齐 diff

2026-08-24 验证目录：

- `/tmp/protocol5_spec_sync_build_20260824`
- `/tmp/protocol5_spec_sync_install_20260824`
- `/tmp/protocol5_spec_sync_log_20260824`

2026-09-04 模式26受监督记录：

- `/tmp/washbot_debug_sunrise_0/protocol43b_supervised_20260904_102109.json`
- `/tmp/washbot_debug_sunrise_0/protocol43b_supervised_20260904_102109.json.sha256`
- JSON SHA-256：`c8e8774751da4184de8b83ec3356f145678b6f71773fc97fdd9f23574213ae88`

本文记录的是截至 2026-09-04 可核验的上位机状态、真实 IMU 静态验收和 Debug 底盘运动状态。后续若完成对齐提交、正式集成、推送、当前版本启动冒烟、MCU 故障复核、硬件标定、动态 IMU 或真实运动验收，必须同步更新顶部状态块、完成度矩阵、Git 身份、测试证据和待确认项，不能只把一句“未完成”改成“已完成”。

## 十七、2026-09-02～2026-09-04 Debug 底盘运动状态

### 17.1 实际调用链

```text
bash debug.sh 26
  → protocol41_keyboard_teleop
  → /cmd_vel_real_test
  → base_driver_node
  → Protocol 5 UDP 192.168.10.2:20001 → 192.168.10.5:20001
  → MCU
  → MCU 内部 RS485 / ZLAC
  → 电机
```

当前 base driver 只持有 UDP socket，不持有下游串口；上位机唯一可见的
`/dev/ttyUSB0` 是 C1 雷达使用的 CP2102N，不是 MCU 内部 RS485。因此不能通过修改
Host 串口参数修复本故障，也不得绕过 MCU 直接写电机 PWM。

### 17.2 受控短脉冲结果

2026-09-02 使用 50 mm/s、短时持续发送并显式 STOP 的受控测试得到（历史失败基线）：

```text
[PASS] Host debug command = 50 mm/s
[PASS] Protocol 5 command echo = 50 mm/s
[PASS] MCU applied = 47..49 mm/s
[PASS] MCU safety_state = NORMAL
[PASS] MCU MOTOR_ENABLED = 1
[FAIL] vx_actual = 0，left/right wheel velocity = 0
[PASS] STOP 后 command/applied/actual/左右轮速均回到 0
```

这已经排除 debug 命令生成、ROS topic、Host motion gate、mode/session/rearm、P5
编码/CRC、UDP TX 和 MCU 命令接收。第一个真实失败边界固定为：

```text
MCU safety/arbitration output
  → [FAIL] RS485/ZLAC/driver execution
  → motor
```

`vx_applied` 是 MCU 仲裁后的目标值，`MOTOR_ENABLED` 是 MCU 状态位；两者都不能替代
ZLAC 写入 ACK、驱动器 enable/brake 状态或编码器实际轮速证明。

2026-09-04 模式26的最新受监督记录见第 9.6 节；其中已经观察到非零 `vx_actual` 和
左右轮速。因此上面的 2026-09-02 结果保留为历史断点，不再代表当前唯一的底盘运动
状态；当前总体状态更新为“受监督低速 PARTIAL”，仍未达到最终运动放行条件。

### 17.3 当前安全状态

2026-09-03 最后一次只读确认：

```text
vx/wz command = 0
vx/wz applied = 0
vx/wz actual = 0
left/right wheel velocity = 0
transport_connected = true
session_ready = true
motion_inhibit_reasons = 0x0
fresh_twist_required = true
```

2026-09-04 模式26清理输出进一步确认：键盘 publisher 已正常启动并退出，零速 burst
已发送，recorder 和 base_driver 已停止。测试结束后底盘保持 STOP；不得把人工测试的
非零反馈当作自动运动输出已开放。

底盘当前保持 STOP。不得在没有下位机诊断可见性的情况下重复发送运动脉冲。

### 17.4 修复前置条件与下一检查点

上位机没有 build `0x20260826`、firmware `0.0.1` 对应的完整 MCU 工程，也没有可验证的
`.elf/.hex/.ioc/.axf` 或可回滚刷写镜像。现存
`protocol43_acceptance_evidence/protocol43b_step3_2_fail_20260811_153232/proposed_freertos.c`
只是旧草案；其配套记录明确为 `complete_firmware_project_available=NO`、
`firmware_build=NOT_RUN`、`firmware_flash=NOT_RUN`，不能当作当前固件直接修改或刷写。

下一步必须先取得上述实际固件工程和安全刷写/回滚条件，然后按以下顺序定位：

1. 在 `Chassis_ApplyTwist` 入口确认目标速度与返回值；
2. 确认其实际调用 `ZLAC_SetSpeed_RPM`，并捕获 `0x2088/0x2089` Modbus TX 与 ACK；
3. 确认 `ZLAC_Enable`、驱动器 brake/enable、RS485 DE GPIO 和驱动电源状态；
4. 获得完整工程或下位机诊断后，在架空或隔离区复核模式26结果，并执行低速短脉冲、显式 STOP、timeout STOP 和二次启动验证。

在上述条件满足前，不修改 Host P5 安全策略、不切回 Protocol 4.3、不把 Camera/IMU
缺失作为本次底盘故障的替代解释，并保持 `FINAL_MOTION_CHAIN_READY=false`。

### 17.5 最新状态判定

2026-09-04 记录支持超声避障和 W/A/D/E/STOP 单键控制正常，且采集到非零实际轮速；
但它是 `SUPERVISED_RECORD_REQUIRES_REVIEW` 的原始监督记录，不是
`protocol43b_acceptance.v1` 的人工签署 PASS。故 `PROTOCOL5_REAL_BASE_MOTION` 只更新为
受监督低速 `PARTIAL`，`FINAL_MOTION_CHAIN_READY` 和 `MOTION_GATE_OUTPUT_ENABLED` 继续
保持关闭。
