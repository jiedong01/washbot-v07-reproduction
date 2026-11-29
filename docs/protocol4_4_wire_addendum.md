# Protocol 4.4 线协议附录

状态：`SIGNED / PASS`
签署时间：`2026-08-14T12:11:22+08:00`
适用基线：Protocol 4 通用帧 + Protocol 4.4 高级安全与维护语义

## 1. 规范边界

本附录消除 Protocol 4.4 维护消息、事务关联、序号、重启恢复和高级超声计算的线协议歧义。本文使用“必须”“不得”的条款为规范性条款；与上层说明中的建议或示例冲突时，以本附录为准。

- 所有帧继续使用 `AA 55 | version | type | seq | len | payload | crc_L crc_H`。
- `version` 固定为 `0x01`，不得写成 `0x44`。
- 多字节整数和 `float32` 均为 IEEE 754 小端；有符号整数使用二进制补码。
- CRC 为 CRC16-MODBUS，初值 `0xFFFF`、多项式 `0xA001`，覆盖 CRC 字段前全部字节，低字节先发送。
- 最大 payload 仍为 64 字节；UDP 一个数据报只含一个完整帧。
- 新增 `GET_PARAM=0x13`。未知 type、未知枚举、非零保留位或错误长度必须丢弃；不得按相近字段猜测解析。

## 2. 消息类型和方向

| type | 方向 | 名称 | payload 长度 |
|---:|---|---|---:|
| `0x10` | 上位机到下位机 | `SET_PARAM` | 10 |
| `0x11` | 下位机到上位机 | `PARAM_REPORT` | 16 |
| `0x12` | 上位机到下位机 | `CLEAR_FAULT` | 6 |
| `0x13` | 上位机到下位机 | `GET_PARAM` | 4 |
| `0x7E` | 下位机到上位机 | `ACK` | 10 |
| `0x7F` | 下位机到上位机 | `NACK` | 10 |

`CMD_VEL` 不发送 ACK/NACK。`SET_PARAM`、`GET_PARAM` 和 `CLEAR_FAULT` 每个请求必须产生一次可缓存的 ACK/NACK；成功的 `GET_PARAM` 还必须产生一帧 `PARAM_REPORT`。

## 3. 逐字段定义

### 3.1 SET_PARAM `0x10`

既有长度 10 和字段偏移保持不变。

| payload offset | 字段 | 长度 | 类型 | 约束 |
|---:|---|---:|---|---|
| 0 | `transaction_id` | 2 | uint16 | 非零，且必须等于请求帧 `seq` |
| 2 | `param_id` | 2 | uint16 | 必须为已发布参数编号 |
| 4 | `value_type` | 1 | uint8 | `0=int32, 1=uint32, 2=float32` |
| 5 | `persist` | 1 | uint8 | 只能为 0 或 1 |
| 6 | `value` | 4 | 按 `value_type` | 原始 4 字节小端值 |

只有机器人实际轮速为零、控制模式为 STOP 或 DISABLE、物理急停与硬件故障条件允许时才能修改关键运动/安全参数。`persist=1` 时，下位机必须在事务性 Flash 写入成功后才发送 ACK；写入失败发送 NACK，运行值和参数版本均不得改变。

### 3.2 GET_PARAM `0x13`

| payload offset | 字段 | 长度 | 类型 | 约束 |
|---:|---|---:|---|---|
| 0 | `transaction_id` | 2 | uint16 | 非零，且必须等于请求帧 `seq` |
| 2 | `param_id` | 2 | uint16 | 单参数查询；不定义通配值 |

成功响应顺序为 ACK 后 PARAM_REPORT，两帧使用同一 `transaction_id`。不存在该参数时只发送 NACK。

### 3.3 PARAM_REPORT `0x11`

| payload offset | 字段 | 长度 | 类型 | 约束 |
|---:|---|---:|---|---|
| 0 | `transaction_id` | 2 | uint16 | 对应请求 `seq`；主动上报时为 0 |
| 2 | `param_id` | 2 | uint16 | 参数编号 |
| 4 | `value_type` | 1 | uint8 | 与 SET_PARAM 相同 |
| 5 | `source` | 1 | uint8 | 见来源枚举 |
| 6 | `persisted` | 1 | uint8 | `0=仅运行值, 1=已持久化` |
| 7 | `reserved` | 1 | uint8 | 必须为 0 |
| 8 | `value` | 4 | 按 `value_type` | 当前实际生效值 |
| 12 | `parameter_version` | 4 | uint32 | 当前整套参数版本 |

参数来源枚举：`0=DEFAULT`、`1=FLASH`、`2=RUNTIME`、`3=FACTORY_CALIBRATION`。其他值非法。

### 3.4 CLEAR_FAULT `0x12`

既有长度 6 和字段偏移保持不变；其事务号定义为请求帧 `seq`，无需扩展 payload。

| payload offset | 字段 | 长度 | 类型 | 约束 |
|---:|---|---:|---|---|
| 0 | `fault_mask` | 4 | uint32 | 请求清除的可恢复故障位 |
| 4 | `confirm_code` | 2 | uint16 | 固定为 `0xA55A` |

物理急停仍按下、驱动严重故障仍存在、编码器条件未恢复、过流/过温/欠压仍存在或障碍仍处于硬停车距离内时必须 NACK。通信命令不得绕过物理联锁。

### 3.5 ACK `0x7E` / NACK `0x7F`

两类响应使用相同的 10 字节 payload。

| payload offset | 字段 | 长度 | 类型 | 约束 |
|---:|---|---:|---|---|
| 0 | `transaction_id` | 2 | uint16 | 原请求 `seq` |
| 2 | `request_type` | 1 | uint8 | `0x10`、`0x12` 或 `0x13` |
| 3 | `result_code` | 1 | uint8 | 见结果码表 |
| 4 | `error_code` | 2 | uint16 | ACK 必须为 0；NACK 必须非零 |
| 6 | `parameter_version` | 4 | uint32 | 响应时当前整套参数版本 |

结果码：

| 值 | 名称 | 使用规则 |
|---:|---|---|
| `0x00` | `SUCCESS` | 仅 ACK |
| `0x01` | `REJECTED` | NACK，修正请求或条件后使用新事务 |
| `0x02` | `BUSY_RETRYABLE` | NACK，可用同一事务重试 |
| `0x03` | `FAILED_NO_CHANGE` | NACK，确认没有生效或持久化 |

错误码：

| 值 | 名称 |
|---:|---|
| `0x0000` | `NONE` |
| `0x0001` | `UNSUPPORTED_REQUEST_TYPE` |
| `0x0002` | `MALFORMED_LENGTH_OR_RESERVED` |
| `0x0003` | `PARAM_NOT_FOUND` |
| `0x0004` | `VALUE_TYPE_MISMATCH` |
| `0x0005` | `VALUE_OUT_OF_RANGE` |
| `0x0006` | `INVALID_PERSIST_FLAG` |
| `0x0007` | `ROBOT_NOT_STOPPED_OR_MODE_INVALID` |
| `0x0008` | `FAULT_CONDITION_ACTIVE` |
| `0x0009` | `CONFIRM_CODE_MISMATCH` |
| `0x000A` | `BUSY` |
| `0x000B` | `FLASH_WRITE_FAILED` |
| `0x000C` | `SESSION_NOT_READY` |
| `0x000D` | `DUPLICATE_TRANSACTION_CONFLICT` |
| `0x000E` | `INTERNAL_ERROR` |

## 4. 事务、序号和幂等

- 每个消息 type 独立维护 16 位 TX 和 RX `seq`；一个 type 的帧不得推进另一个 type 的序号。
- `delta=(uint16_t)(new_seq-last_seq)`；`delta=0` 为重复，`1..32767` 为新包，`32768..65535` 为旧包。
- 新事务的 `transaction_id` 必须非零并等于请求帧 `seq`。CLEAR_FAULT 直接使用帧 `seq` 作为事务号。
- 超时重试必须逐字节复用原请求、原 `seq` 和原 `transaction_id`；不得换号后把同一次操作当新事务。
- 下位机不得重复执行重复/旧请求。对内容完全一致的重复事务，应重发缓存的 ACK/NACK（GET_PARAM 还重发 PARAM_REPORT）。
- 同一事务号但 type 或 payload 不同，必须以 `DUPLICATE_TRANSACTION_CONFLICT` NACK，且不得改变运行值或 Flash。
- 下位机按当前控制 session 缓存最近至少 32 个维护事务，或至少保留 10 秒，取更严格者。新 session 建立前不接受维护请求。
- ACK、NACK、PARAM_REPORT 各自使用独立的下位机发送序号；响应帧 `seq` 不等于事务号，事务关联只看 payload 中的 `transaction_id`。

## 5. 参数版本和持久化

`parameter_version` 是整套实际生效参数的 uint32 版本，启动后不得为 0。成功改变实际值时恰好递增一次；拒绝、失败、重复重放和写入相同值均不得递增。回绕从 `0xFFFFFFFF` 到 1，跳过 0。

Flash 采用带结构版本、CRC 和提交标记的主备/双区事务。启动时只加载结构版本受支持、CRC 正确且提交完成的最新区；否则回退另一有效区，再无有效区时使用默认值并报告 `source=DEFAULT`。不得把未提交区作为当前配置。

## 6. session、boot 和硬超时恢复

- 上位机每次进程启动生成新的非零 `session_id`。
- 检测到 `boot_id` 变化后，上位机立即关闭运动门、丢弃旧命令和入站序号状态，并生成一个与上一值不同的新 `session_id`。
- 新 session 必须先发送 STOP；只有 `session_id_echo` 与 `cmd_seq_echo` 证明该 STOP 已接受、实际轮速为零且状态稳定后，才可发送维护请求或新的 VELOCITY。
- 下位机接受新 session 后清除所有上位机到下位机 type 的序号跟踪和旧事务缓存；旧 session 的运动命令不得恢复。
- 通信硬超时固定为 500 ms，是本版本产品上限，不开放远程参数修改。更短值只能由版本化产品配置规定，绝不能大于 500 ms。
- 硬超时恢复顺序固定为：合法 STOP → 回显该 STOP → 实际轮速为零 → `COMM_HARD_TIMEOUT` 清除 → 上位机显式接收一条新的 VELOCITY。任何一步缺失都保持锁定。
- CRC 错误、错误 session、错误长度、重复包和旧包不得刷新命令有效期或 500 ms 硬超时计时器。

## 7. 高级超声 active_mask 公式

角度 `theta_i` 以 `base_link` 的 +X 为 0，逆时针为正；`vx_applied` 单位 mm/s，`wz_applied` 单位 mrad/s，`r_i` 单位 mm，`k_rot_i` 为 `[0,1]` 无量纲标定系数。

```text
v_translation_i = max(0, vx_applied * cos(theta_i))
v_rotation_i    = abs(wz_applied) * r_i * k_rot_i / 1000
v_close_i       = v_translation_i + v_rotation_i
```

- `v_epsilon=20 mm/s`，`w_epsilon=20 mrad/s`。
- 平移时，`v_translation_i > v_epsilon` 的传感器加入 `active_mask`。
- `abs(wz_applied) > w_epsilon` 时六路全部加入 `active_mask`，确保原地旋转全方向检查；`v_close_i` 用于各路动态阈值计算。
- `active_mask` 表示几何上应参与安全判断的通道，不得先与 `valid_mask` 相与；因此 `active_mask & fault_mask != 0` 能按既有规则 fail-closed。
- `hard_stop_mask` 对任意有效通道全方向生效，不依赖 `active_mask`。
- 恢复必须满足连续有效、超过滞回阈值达到配置帧数、实际速度符合预期且收到新命令；不得恢复缓存旧速度。

## 8. Golden vectors

双方共同使用 `src/washbot_base_driver/test/data/protocol44_golden_frames.yaml`。该文件是 JSON 语法的 YAML 1.2 文档，包含 SET_PARAM、GET_PARAM、PARAM_REPORT、ACK、CLEAR_FAULT 和 NACK 的完整帧字节及 CRC。任何实现若生成不同字节，步骤 0.3 验收失败，不得进入联调。

## 9. 签署

| 角色 | 状态 | 来源 |
|---|---|---|
| 上位机负责人 | `SIGNED` | 当前用户指令，2026-08-14 |
| 下位机工程师 | `SIGNED` | 当前用户确认双方一致同意，2026-08-14 |

本签署只放行 Protocol 4.4 后续离线编码、fake MCU 和受控联调准备，不代表运动链、Nav2 或真实底盘运动已经验收。任何线字段、错误码、公式或下位机固件基线变化都必须重新签署 0.3。
