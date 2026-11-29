# P6 RC1 单会话核心：组合与验证约束

本文件描述候选纯 C++ 核心，不代表生产节点已经迁移或实机验收。实现不打开 socket、ROS、串口或任何设备；所有时间均由调用方传入同一稳态单调毫秒时钟。下位机候选线格式和业务行为以工作区根部 `protocol6.md` 与任务副本 `rc1_reference/Services` 为依据。

## 组合边界

- 必须只有一个串行化执行者、一个 `Session` 实例和一个由生产节点独占的 MCU UDP socket。通过 `receive` 同时传递**真实的** IPv4 源地址与端口；入口先核对两者，再做版本、长度、CRC 和类型解码。禁止从入站帧自动学习对端。默认地址只是一项配置：MCU `192.168.10.5:20001`；本核心不访问它。
- `poll_outbound` 返回一个立即待发的帧及 token。唯一 socket 执行者必须在同一串行化步骤中非阻塞发送，检查整个 datagram 已发送，并及时以 `report_sent(token, success, steady_now)` 回报；没有成功回报的帧不被当作发出。不要把待发帧交给延迟队列，也不要在其他线程中持有后发送。STOP、blocked 和会话失效可能撤销已准备的运动帧，其迟到确认会被拒绝。已交给内核的 UDP 包不能撤回；不能把发送确认视作 MCU 收到或执行。
- 周期调用 `tick`、及时排空输出和消费结果。调度顺序为 STOP、到期的独立 HEARTBEAT、EVENT ACK、CLOSE/OPEN、GOAL/LEASE、普通设备请求。HEARTBEAT 默认 100 ms、主动发送的本地最长失联预算 1000 ms；运动 LEASE 是独立接口且由后续 motion 层调度，valid_ms 为 50–300 ms。网页输入租约不能替代它们。所有参数须与电控最终交接一致。
- OPENING 只表示本地请求在途。只有按 boot/session/type/request/op/已实际发送 ref_seq 关联的 ACCEPTED 才可进入 ACTIVE；LINK 不把被拒绝的 OPEN 变成成功。已知拒绝后重新申请使用更高的预留 session；同次传输重试保持原 payload、request 和 seq。未知结果、超时、故障和失联不报成功。
- 生产构造只注册传入的、可信的 Camera workflow ID；固定拒绝当前无生产调用方的 0x15。设备授权规则不可由普通 ROS 请求构造。为避免 C++ 类定义跨目标不一致，公开头保留测试构造声明和 friend；任意可编译的同进程代码都能自行定义该 friend，不能把它当作编译期安全屏障。测试构造的定义只编入不安装的独立测试库，生产库不提供这些符号；负链接测试和生产策略测试验证当前构建边界。测试助手自己的 loopback 检查不是对任意自行编写 friend 的约束；能替换库或在进程内运行原生代码的受信代码仍属于授权边界。

## Handle 和 workflow

- 生产 owner 在向 ROS 暴露 handle 或发出 OPEN **之前**，必须分别跨进程独占、崩溃一致地持久预留不重叠的 `(handle_seed, handle_limit]` 和 `(session_seed, session_limit]`。session 区间是 32 位 MCU wire 身份，不能靠不同 handle、随机数、时间或固定 seed 证明；尝试过的 OPEN（包括拒绝和崩溃未明结果）都已消费其编号。
- 核心要求两个合法区间，只在预留 session 区间内选择大于本地及所见 MCU highwater 的编号；多次 acquire、拒绝 OPEN、新 boot 均不回退，超界/uint32 耗尽拒绝发号。核心不读盘，也无法验证参数是否真的已预留。后续 owner 须先实现并测试排他、崩溃一致写入及同步、丢失/损坏/并发/可检测回滚与写入失败的拒绝策略；无法证明其他机器或外部备份未回滚的场景须阻塞或列为未解决风险，不能声称绝对唯一。当前测试区间是合成值。
- ROS v1 的 `workflow_id` 是字符串；适配层须采用显式、无碰撞的可信注册映射，未知/非法 workflow 拒绝。内部非零数字不是对外身份认证。
- 所有事件及请求均关联真实 boot/session，STOP 还必须匹配 request；设备与 CONTROL 结果读取必须带发起时的 handle。`take_control_result` 返回 operation、boot/session/request、ref_seq、本地状态、STOP 状态、是否收到 RESPONSE、原始 result 及应答分类；未知码保留且 `response_status=UnknownResult`。STOPPED 先于 RESPONSE 时可以先读本地终态，后到 RESPONSE 产生新结果更新，不改旧停车事实或恢复权限。CRC、IP、ID 和句柄不是认证。

## 输入、停稳和状态

- motion 层在一次**新的合法按下**建立授权时捕获 `input_epoch()`，该授权中的 GOAL 和 LEASE 均带同一 epoch。无竞争的正常 GOAL_REACHED 不改变该 epoch；仅在对应事件已确认、可信停稳及其他条件满足、且同方向原按下仍新鲜有效时，后续 motion owner 才可用原 epoch 请求新的 action。核心对新 action 要求 LINK 停稳位；自然到达续接还要求对应 EVENT ACK 已本地成功发送、引用的同一 boot LINK 时间按 32 位半区间回绕比较必须严格晚于该事件（同毫秒不够证明先后），且方向与上次相同。ACK 成功仅是本地发送，LINK 位也不能单独证明物理停稳；owner 和 MCU 仍各自负责判断输入、反馈及实际受理条件。核心不会自动创建动作，也不能从 epoch 判断网页按键仍按住或尚未过期。松开、失焦、冲突或网页输入超时时，owner 必须及时撤销输入并发 STOP，不能通过读取当前 epoch 把旧按键升级成新授权。STOP、阻挡和会话失效推进 epoch，撤销排队/重试/已准备运动帧；若阻挡时已有在途 GOAL，本核心还立即排队 STOP 以建立下位机屏障。恢复后必须全部释放并重新按下。
- 已接受 GOAL 与在途修订分别保留；LEASE 必须归属当前 boot/session/handle/action/输入 epoch。新动作的首个 GOAL 本地发送成功后，等待 RESPONSE 时可对该动作续租；未发送或发送失败时不能续租新动作，更不能借保留的旧动作发 LEASE。同一当前动作的修订未发送或本地发送失败时，若此前已接受修订属于同一动作和输入，仍可续租。旧修订终态先到则记录并撤销输入，在途修订竞争时排队 STOP；迟到 STALE/拒绝只记录事实，不自动续跑。实际投递和续租生效仍由 MCU 独立判断。
- 即使本地报告 EVENT ACK 发送成功，UDP 丢包仍可能让 MCU 保持旧动作 TERMINAL_PENDING，并以 BUSY 拒绝新动作。该拒绝不是动作完成；核心保留结果、撤销旧输入并尽力 STOP，重复 EVENT 仍会再 ACK。后续 owner/motion 必须以有限时限对账事件、停稳和输入状态，并决定新的合法授权，不能把本地 send 当作 MCU 已处理 ACK 或静默自动续跑。
- 按要求关联的 STOPPED 保留该次停稳事实。LINK blocked 时即使已停稳也禁止运动；恢复健康后不重放旧动作或 LEASE，仍须新鲜输入及实时反馈。STOP_UNCONFIRMED 或 Host 超时后保持未知/互锁；迟到旧 STOPPED 只记录/ACK，并发起新的 STOP，只有新事务匹配的 STOPPED 才能解除该事务互锁。STOP ACK 和 ACTION_STATE 均不是 STOPPED。
- release 异步发 STOP，等到同 boot/session/request 的有效 STOPPED 后才发 CLOSE；CLOSE ACCEPTED 才报完成。超时、拒绝、失联、帧错误等保持未知或失败，绝不靠固定等待/快照报完成。关闭、GOAL 或设备事务异常不允许旧运动继续；明确设备拒绝/超时会锁住运动并尽力发 STOP。
- `latest_link`、`latest_odom`、`latest_imu`、`latest_action` 和 `latest_device` 返回有界原始快照和仅表示 datagram 到达的 Host 稳态时间。核心对有序有效 ODOM continuity epoch 或 IMU reference epoch 在有效 session 中改变执行不可跳过的本地失效及旧输入撤销；调用方仍须判断各参考的新鲜度、字段有效性及首次采样。IMU 各分量保留各自 MCU 接收时间；设备状态和 ACTION_STATE 不可冒充 RESPONSE 或终态。
- 接收新 LINK 后仅可在 Host 最多 500 ms（或更短配置）内引用其原始 MCU stamp。该限制只衡量 Host 收到后的年龄，不能证明网络传输延迟；MCU 必须按同 boot 时基在实际提交时自行检查引用年龄。MCU 时间回绕按半区间比较，不跨 boot 比较。旧 seq、同一 MCU 样本、错误来源、CRC 失败不会刷新样本。LINK 原始证据可由 `latest_link` 读取，即使 blocked；`link_reference` 在 blocked 时不可用于运动。
- OPEN 要求 LINK 停稳、IMU 和 ODOM 三位均有效；活动期 bit0 是停稳证据，正常运动时可为 0，`flags=0x06` 不表示阻挡。新动作起步单独检查 bit0，但该位不替代某次 STOP 的关联 STOPPED。活动期缺 IMU 或 ODOM 参考位仍保守锁定并撤销旧输入；明确故障和通用阻挡仍按各自规则处理。合成的活动 LINK 缺参考位并不证明真实设备会发送该组合；RC1 本地运行时先处理参考失效再发送 LINK，其他版本、竞态及真实设备未验证。原始状态不保证物理正确。
- 每个可记录的当前或同 boot 历史事件先进入 16 项通知队列，再推进去重并排 ACK；未消费通知在 CLOSE/失效后仍保留，旧事件不能恢复会话。动作终态还按 boot/session/action/request 和提交时的输入 epoch 归属：旧动作的迟到终态作为退休事实报告及 ACK，不能撤销、完成或停止后续动作。可匹配旧事务时 `EventNotice.input_epoch` 是其原始输入代次；已无法匹配的动作历史以 0 表示未知。队列满时置粘滞告警并锁定，不推进该新事实的 seen/ACK，依赖 MCU 重发；STOP 仍优先，不能因未保存的 STOPPED 解锁。超出 64 项去重窗口的事件无法证明新旧，先作为 `identity_uncertain` 且 `retired_input` 的历史事实入队、再 ACK，不用于推进事务；ACK 丢失时可能重复报告该不确定事实。

## 资源、边界及复现

事件或 CONTROL 台账溢出告警在同一 `Session` 实例内粘滞；消费队列和成功重发可释放 MCU 槽、补齐内存证据，但不会自动清除告警、解锁或续用旧输入，普通重新 acquire 同样不清除。当前没有复位告警 API；生产 owner 尚未实现，必须设计故障处置、排空/持久记录与对账后再决定何时构造新实例和接受新按下，不能把重启当成自动恢复授权。新实例内存为空且无法恢复前一进程内未持久化的证据。

内存中先保存再 ACK 只能保护运行中有界队列，不构成崩溃持久日志：若 ACK 已令 MCU 删除事件而 Host 随后在持久记录前崩溃，事实仍可能丢失。要求跨崩溃保留证据的 owner 需另行实现持久日志、持久化后确认、故障处理与实测；当前未实现。


内部普通设备请求最多 4 个、待发 ACK 16 个、事件通知 16 个、事件去重窗口 64 个、STOP 历史 16 个、CONTROL 结果台账 32 个、旧 boot 记忆 16 个。结果台账必须及时消费；无 RESPONSE 的终态记录会等待迟到回复，可能占满。台账满时明确置 `control_result_overflowed()` 并锁住运动；普通 CONTROL 不能再创建，STOP 仍可发出但其 CONTROL 结果可能无台账记录，不能伪称已交付。ACK 队列满时淘汰最旧待发项，依赖重发。

示例（仅任务私有候选和隔离网络，单线程构建）：

```bash
T=/home/sunrise/ros2_ws/codex_product/2026-11-15_18-10_phase1_p6_rc1_WAnITf
W="$T/workspace"
D="$W/src/washbot_base_driver"
B="$T/p6_session_build_candidate"
mkdir -p "$T/evidence/p6_session/tmp"
export TMPDIR="$T/evidence/p6_session/tmp"
source /opt/ros/humble/setup.bash
cmake -S "$D" -B "$B" -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug \
  -Dwashbot_msgs_DIR="$W/install_v2/washbot_msgs/share/washbot_msgs/cmake" \
  -DP6_RC1_SESSION_REFERENCE="$T/rc1_reference/Services/session"
cmake --build "$B" --target test_p6_session test_p6_session_regressions test_p6_session_event_store test_p6_session_production_policy p6_session_isolated p6_session_lease_peer --parallel 1
bash "$T/run_isolated_v2.sh" ctest --test-dir "$B" -R '^test_p6_session' --output-on-failure
bash "$T/run_isolated_v2.sh" python3 "$D/test/test_p6_session_isolated.py" "$B/p6_session_isolated"
```

独立模拟使用 127.0.0.1:32002 和 127.0.0.2:32001，测试助手有接口/设备节点守卫且不安装。乱序测试由同一核心生成 OPEN/GOAL/LEASE/STOP 原始帧，交给独立 peer 以及任务只读副本中编译的 MCU RC1 C control_engine 做交叉核对；构建和运行命令保存在任务证据目录的 run_final_checks.sh。它验证软件对接，不证明真实 MCU、物理停稳、阀门、传感器、ROS 接口、持久 allocator 或整车运行。旧 P5/旧节点尚待后续阻断和迁移。

