# P6 RC1 单方向动作核心的组合合同

此文件描述候选组件 `washbot_p6_motion`，不是生产驱动、网页或实机验收。组件不打开
socket、串口、ROS、线程或定时器；所有时间由唯一 owner 按同一个稳态单调毫秒时钟传入。
底盘唯一通信对端和 session 仍由 `p6_session_core.md` 指定的唯一 owner 管理。

## 所有权与执行顺序

- 为一个新取得、已经 ACTIVE 且之前没有其他 GOAL 的 `Session` 构造一个新的 `Motion`。
  它不接受旧 handle、boot、session 或会话丢失后的重新绑定；旧实例不用于新会话。
  P6 ROS v1 的 `api_version`、工作流授权、消息来源和冲突检查由 owner/网页层负责。
  `Motion` 的方向值与 `P6MotionIntent` 的 STOP/FORWARD/REVERSE/LEFT/RIGHT 一致。
- owner 在单线程、不可重入顺序执行：传入真实源地址调用 `Session::receive`；唯一地排空
  `Session::take_event`，先记录或广播原始通知，再将每条通知传入 `Motion::observe`；
  然后处理输入、周期性调用 `Motion::tick`；立即处理 `Session::poll_outbound` 的每个
  帧及 `report_sent`。`Motion::tick` 内也会调用 `Session::tick`；不得延迟输出 STOP。
  先调用 `receive`、再转发其生成的通知，不能自行构造成功事件或跳过其他消费者的记录。
- `input`、`observe`、`tick` 均返回 `CallResult`。owner 必须在**每次调用返回时**保存其中
  非零 `goal_request_id`/`stop_request_id`；GOAL 同时返回 action、revision、target 和
  operation。这些 ID 是本地排队事实，不是接受、完成或停稳。一个调用最多创建一个 GOAL
  和一个 STOP；即使调用失败，期间由 Session 创建的 STOP 也会返回。
- `Session::receive`、`Session::tick`、`Session::poll_outbound` 和其他 Session 调用自身
  可能因故障、超时、耗尽等排队 STOP，owner 对**每次这样的 Session 调用**也须比较调用前后
  `stop_request_id()` 并登记变化，不能只看 `Motion` 的结果或最后一份 snapshot。通过本次
  `CallResult` 和上述直接 Session 调用观察到的相同 STOP 按身份和 ID 去重。
- owner 通过发起时的 handle 按记录的 CONTROL request ID 及时调用
  `Session::take_control_result`，保留阶段、原始拒绝原因和迟到更新；其他设备结果由对应
  owner 消费。只有按 session 核心的终态/迟到规则允许时才能释放追踪项。32 项台账溢出是
  粘滞告警、必须拒绝继续运动；STOP 仍优先但溢出时它的结果可能没有台账记录。丢记录、
  未知结果和失效都不能写成成功。长按验证必须包含真实 owner 的消费策略。

## 运动与停止

- 首次意图以新鲜序号和有效期建立当前输入；重复/倒序序号不能创建 GOAL。非法方向、
  运动意图的零或过大有效期、计算输入截止时间溢出均是故障，先 STOP，须等关联 STOPPED
  后重新释放和按下；故障发生在普通 STOPPING 时也会立即锁住此前待执行的方向。
  STOP 是独立枚举，即使 `valid_ms=0` 也会请求 STOP；旧序号的 STOP 可停止，但不能
  清除要求释放的互锁。STOP 的正 `valid_ms` 仅由可信 owner 在确认时间有效、序号连续、
  且故障对应 STOPPED 与健康 LINK 已先成立后传入 Motion；Motion 还检查自身故障 STOP
  事务身份。零值只请求停车，不能授权恢复。网页负责识别多方向冲突，发送合法 STOP，并要求全松后重按；
  不能用非法方向或零有效期的运动意图代替冲突信号。
  当前组件不会对空闲时重复 STOP 去重，owner/网页须避免停车完成后无意义的周期 STOP
  消耗事务台账，同时不得抑制新的有效安全停止请求。
- 长按时同一 action 的相对目标只在匹配 boot/session/action/revision/request/target、
  RUNNING、进度和参考有效且反馈时间新鲜的 `ACTION_STATE` 上向前推进；默认领先 200 mm
  或 200 mrad，默认每 20 单位才修订，配置值均不得大于 RC1 固件的 500 上限。MCU 独立
  校验实际剩余领先，配置不是实际速度或角速度保证。没有可信进度时不前推，超过有界宽限
  期停止并互锁；轮里程或 IMU 参考代次变化也互锁。除 Host 接收年龄和 ACTION 的
  state/progress 时间差外，还比较当前会话最近有效 LINK 与进度的同 boot MCU 时间：
  LINK 若在进度之后且相差超过阈值，则进度已可证明过期；恰好阈值可用，半区间恰好
  模糊时拒绝。按 32 位回绕比较，LINK 落后于进度（例如 10 Hz LINK 的正常异步情况）
  时不能由 LINK 证明进度过期，也不能据此声称网络时延已被验证。
- 网页输入有效期与 MCU LEASE 相互独立；默认 LEASE 200 ms、续约间隔 80 ms。即使事件
  循环在输入过期期间没有 tick，迟到的新数据包也不能刷新旧运动：先 STOP 并要求释放和
  新按下。网页刷新/断线结束驾驶、旁观权限、失焦及其他会话策略由业务层实施，不能只靠
  本组件的输入有效期替代。
- 换向或松开立即请求 STOP，撤销旧 GOAL 和 LEASE；只有该次 boot/session/request 匹配的
  STOPPED 且会话没有互锁，才可执行仍新鲜有效的切换方向。等待期间松开或过期则取消。
  STOP 接受、LINK 停稳位或 ACTION_STATE 不能代替 STOPPED；超时、未确认、拒绝、身份
  变化等保持失败或未知。故障引发的 STOP 尚未按当前请求确认前，即便收到释放或再次
  按键也不能解除故障互锁、排入后续动作；该次 STOPPED 及时确认且会话无互锁后，还须
  一个在 STOPPED 和健康恢复之后确认、带有效同机时间及正有效期的释放和之后的新按下才重新授权。
  这次释放不得在 STOPPED 之前确认后排队重放。若 STOP 超时/未确认或被替换，旧结果不能解除
  互锁，需先建立新的有效 STOP 证据；故障期间发送 STOP 可以请求恢复停车，但该次调用
  的 `accepted=false` 表示它不算重新授权的释放，应检查返回的 STOP request ID。普通主动
  换向仍可在匹配 STOPPED 后执行等待期间仍新鲜按住的方向；冲突仍要求全松后重按。
  自动恢复 STOP 的迟到证据仅交给 Session 按其规则关联，旧输入不得复活。
- 自然 REACHED 必须由 owner 转发匹配事件；继续同次长按还需事件 ACK 本地发送、同一 boot 且 MCU 毫秒时间按 32 位回绕比较严格晚于事件的 LINK 停稳位（同毫秒不足以证明先后）、有效原输入以及 MCU 接受下一动作。`Session::submit_goal` 再次
  检查 ACK/停稳；本机发出 ACK 不等于 MCU 收到。若下一动作被 BUSY 等拒绝，不得自动
  续跑。BLOCKED、FAILED、CANCELLED 和相互竞争的修订使运动互锁并请求 STOP。
- Snapshot 的 RUNNING 与 request ID 仅表示组件已排队运动意图，不证明 MCU 接受或底盘运动。
  只有 `progress_valid` 时可以使用 progress、`mcu_progress_ms` 和 `host_rx_steady_ms`；
  最后两者分别为 MCU 进度参考时间和本机接收时间，均不是经认证的硬件采样时间。owner
  应结合关联 RESPONSE、EVENT 和 STOPPED 发布 v1 状态，不把本地快照变成物理事实。

## 当前验证边界

单元测试走真实 Session 帧编码、解析及事务门控；独立 RC1 peer 测试以网络命名空间内的
127.0.0.1/127.0.0.2 和隐藏设备节点运行，模型速度、位姿和 STOPPED 均是合成数据。测试
文件不安装，必须经任务的 `run_isolated_v2.sh` 启动。真实 owner/ROS 接线、网页、跨阶段
共享设备接口、崩溃持久分配、用户浏览器和真实下位机/机器人仍需后续分层验证。当前组件
不提供障碍检测、网页速度控制、喷洒/相机操作或 P5 自动降级。
