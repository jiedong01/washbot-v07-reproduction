# Protocol 5 喷头上位机与只读验收

## 范围与安全边界

远端 sunrise@10.10.32.38，工作空间 /home/sunrise/ros2_ws。
依据本机 /home/bot/桌面/protocol5(2).md（完整阅读后核查实现）。
本次只修改远端上位机源文件；不修改/烧录下位机，不发送控制命令，
不解除急停，不清故障，不启动已有可能发送 STOP/MODE/SET 的调试流程。
软件测试使用协议黄金向量，不作为真实设备证据。

原工作树已包含大量未提交修改，包括完整喷头初版、消息接口与构建注册。
备份：/home/sunrise/protocol5_spray_backup.2TKfSD。
实施期间他人新增 Nav2 mode 49，本任务避让为 mode 50；保留他人工作。
mode 29、31–34 及 41/42 内已有隔离分支不修改。

## 协议 → 实现 → ROS → debug

| 定义 | 实现 | ROS 接口 | 验收入口 |
|---|---|---|---|
| SPRAY_COMMAND | protocol5_spray.cpp / SprayController / driver callback+timer | /spray/cmd: washbot_msgs/msg/SprayCommand | 软件测试检查编码/拒绝路径；50.3只显示现场清单 |
| SPRAY_STATE | driver read_loop → decode_datagram → handle_spray_state → observe | /spray/state: washbot_msgs/msg/SprayState | 50.1 ROS只读；50.2 UDP纯接收 |
| ACK/NACK | transaction response codec → seq/type/session匹配 → response | /diagnostics，base_driver/spray | 50.1 显示ACK、次数、result/detail；无命令不声称实机ACK通过 |
| BASE/SYSTEM/identity | P5 runtime + DEVICE_INFO准入 + mode state | /base/state、/base/system_state、/base/device_info、/base/link_state | 50.1/50.2 |
| 超时、安全撤销 | SprayController::revoke + P5 runtime新session接管 | /diagnostics / base link state | 软件边界测试；真实故障只观察，不注入 |

没有等价喷头 service/action；沿用已有 topic API，不新建控制接口。

## Wire 合同

正式传输为 UDP：Host 192.168.10.2:20001，MCU 192.168.10.5:20001；
一报文一帧，校验源 IP 和源端口。串口参数是其他 profile 的兼容配置，
不能据此认为 Protocol 5 使用串口。

Envelope：AA 55 / version=01 / type:u8 / seq:u16LE / len:u16LE /
payload / CRC:u16LE；无独立帧尾。开销10字节。
CRC16-MODBUS，init=FFFF、poly=A001，覆盖帧头到payload；
123456789 → 4B37。seq按类型独立，delta=1..32767为新，
0重复，32768..65535旧/歧义。

执行器是高度、俯仰两个有标定反馈的电机轴，加独立水/泡沫输出。
不是Camera舵机；协议不暴露电机/CAN ID、编号、PWM、速度、轨迹模式。
没有 actuator 数组或按ID寻址字段；业务目标固定对应两轴、两输出。

| 帧 | type | payload / 完整长度 | payload offset |
|---|---|---|---|
| Host SPRAY_COMMAND | 15 | 8 / 18字节 | 0 session:u16；2 height:u16；4 pitch_axis:u16；6 water:u8；7 foam:u8 |
| MCU SPRAY_STATE | 15 | 7 / 17字节 | 0 height:u16；2 pitch_axis:u16；4 water:u8；5 foam:u8；6 status:u8 |
| ACK / NACK | 7E / 7F | 8 / 18字节 | 0 request_type:u8；1 result:u8；2 request_seq:u16；4 context/session:u16；6 detail:u16 |

所有多字节字段LE。height单位mm、pitch_axis单位mrad，无额外缩放。
两轴0均是最低标定位置，增大向上；pitch不是实际喷嘴几何角。
water/foam分别0或1，允许同时1，不增加互斥或“轴运动必关水”规则。
任何字段非法拒绝整帧，不静默clamp；detail对应首个错误offset。
反馈超出命令软限位仍可是真实诊断值，不据此丢弃。

status仅bit0 HEIGHT_REACHED、bit1 PITCH_REACHED；reserved忽略并诊断。
无独立enable/active、motor mode、busy/completed/failed/fault/validity字段，
无喷头时间戳、session echo或command echo。ROS Header为Host接收时间。
enable在新增诊断中仅表示Host启动配置，不冒充MCU轴使能。
busy/pending为Host事务状态；到位位不是ACK，也不是严格逐命令完成证明。

能力bit4=10；洗车产品mask=1B，基础P5准入mask=0B。喷头命令还单独要求bit4。
AUTO_WORK=5、RUNNING=2、已准入身份、匹配非零active session、
当前BASE/SYSTEM/模式ACK与echo一致、无fault/timeout/急停/inhibit，才可授权。
新轴目标还要求经机械批准的停稳阈值和连续样本。
正式命令软限位、停稳阈值仍待机械确认；1444.4mm/2094mrad只是理论参考，
不能填作默认参数。Host默认spray_enabled=false，其余标定值=-1，保持拒绝。

事务等待200ms，最多重试5次/共6次；重试字节完全相同。
新目标取消旧重试、分配新seq；相同有效目标的重复应用请求不重启事务。
迟到、错seq、错session、错type响应不能确认当前目标。成功ACK detail必须0。
ACK仅表示接纳，绝不确认轴到位、真实出水或出泡沫。
严格逐命令完成关联仍unproven，target_complete保持false，不增造wire字段。

SPRAY_STATE周期20Hz，事件合并补发每50ms最多1帧，总计最多40Hz。
仅新合法seq刷新反馈；年龄>=300ms失效。重复/旧帧不能在stale后重新变“新”。
无独立spray heartbeat/lease/watchdog。CMD_VEL维持50Hz；
soft valid_ms默认100、raw钳位50..300ms，hard timeout500ms。
喷头或其他低频事务不刷新CMD_VEL watchdog。

ESTOP、soft/hard timeout、新session STOP接管、ERROR、硬件联锁、离开作业状态：
MCU必须关水/泡沫、取消目标和队列、清到位位，并按批准的HOLD/制动/受控停车处理。
不能统一DISABLE高度轴，不能把普通持续STOP当作撤销喷头。
Host反馈stale、ACK失败或不能可靠停喷时关闭授权，并请求现有session接管；
链路不可达依赖既有watchdog，不自动恢复旧目标。
反馈/零点/CAN反馈失效、MCU最大动作时间超限走FAULT_INTERNAL=0701、
BASE bit28、CLEAR bit9；FAULT_SERVO=0401只属于Camera。
上电水/泡沫0、无目标、到位位0、安全保持；不能自动作业。

## 本次最小修正

- 将错误放在Protocol 4.4 transition中的喷头撤销钩子移入Protocol 5。
- session/boot/context失效后重新积累喷头停稳样本。
- ACK处理前更新安全context，并拒绝stale和最终期限后的ACK。
- 喷头错误长度计入length诊断；非法water/foam不更新反馈。
- 移除stale后的seq重置，防止duplicate恢复虚假新鲜度。
- 控制器补充session0解码拒绝、重复应用命令幂等、拒绝/ACK/NACK/超时计数。
- 扩充现有诊断：目标/反馈、seq/age、pending/authorized、标定参数、
  session/boot/mode/state/fault和安全gate；不改变控制消息API。
- 增加黄金帧、范围、重试、ACK关联、超时、失效撤销及只读工具测试。
- debug仅新增50子菜单、入口和函数，不重写原流程。

## 操作

在 /home/sunrise/ros2_ws 执行：

```bash
bash debug.sh 50
WASHBOT_DRY_RUN=1 bash debug.sh 50.1
PROTOCOL5_SPRAY_DURATION=10 bash debug.sh 50.1
PROTOCOL5_SPRAY_DURATION=10 bash debug.sh 50.2
bash debug.sh 50.3
```

50.1先只读检测本机base_driver_node进程：恰有一个时，仅在检查器进程内
匹配该驱动的ROS_DOMAIN_ID、ROS_LOCALHOST_ONLY及DDS发现配置，再订阅真实ROS数据。
没有驱动时明确报告DRIVER_NOT_RUNNING和ROS NOT_TESTED，转入与50.2相同的
UDP纯接收。这个降级不代表ROS驱动验收通过，也不会启动任何控制驱动。
多个驱动或无法读取驱动环境时拒绝猜测；接口仍不可见时只报根因，
其余依赖项标为NOT_TESTED，不连带输出几十项缺数据FAIL。
如需严格只检查ROS，使用python3 src/washbot_base_driver/tools/protocol5_spray_check.py --source ros。
50.2不依赖ROS；直接独占绑定固定端口，只recvfrom，不设置SO_REUSEADDR。
端口已用即FAIL，不能杀已有节点或抢占。只显示真实接收帧，不发布为ROS数据。
50.3仅显示动作授权前置条件和停止条件，不含可执行运动命令。
duration合法范围3..120秒；dry-run、非法输入均不会接触控制接口。

PASS/FAIL检查实际源、version/type/len/CRC、独立seq、新鲜度、时间戳、
整段窗口的零速/关输出、identity、故障、安全gate及实际ROS类型。
观察不到的ACK或动作完成始终NOT_TESTED，整个被动验收最多PASS_WITH_WAIVER。
20/40Hz为发送器合同；接收时序仅报告观测值，不伪称验证MCU内部调度。
`FAULT_INTERNAL`或无SPRAY_STATE时整体FAIL，不用正常其他telemetry掩盖。

## 构建与软件测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon build --packages-select washbot_msgs washbot_base_driver --executor sequential
colcon test --packages-select washbot_msgs washbot_base_driver --return-code-on-test-failure --ctest-args -R '^(test_protocol5_spray|test_protocol5_spray_check|test_protocol5|test_protocol5_runtime|test_protocol5_node_surface|test_protocol4)$' --output-on-failure
colcon test-result --test-result-base build/washbot_base_driver --verbose
bash -n debug.sh
```

仅上述相关codec/controller/source-contract测试，不启动fake MCU，也不启动真实driver。
原始全树git diff包含他人已有和并发修改；本任务差异需以备份及task_only.diff为准。

## 真实设备发现与现场限制

2026-09-14首次5秒只读采集：BASE251、IMU250、ULTRASONIC100、
SYSTEM50、DEVICE5，CRC/version/length/source错误0，SPRAY0。
DEVICE profile5.0、capabilities1B。
BASE/SYSTEM boot1、session0；实际vx/wz=0。
SYSTEM mode0/ERROR4/fault0701；BASE safety4、flags10000000。
因此通用P5帧正常，但喷头反馈/完整设备验收FAIL。
不能仅凭0701推断具体电机、CAN、零点或反馈故障；需要现场进一步排查。
未清故障、未启动driver、未发STOP/SPRAY/MODE/SET，未烧录固件。

现场先排查并消除0701及反馈缺失，签署软限位/停稳/HOLD条件。
随后有人员监督、急停可达、底盘固定、喷射区无人、软管和碰撞包络安全。
人工逐项授权会话/rearm/模式；先水/泡沫0下最小批准轴动作，分别核对ACK和反馈。
喷水/泡沫另行授权、观察真实流体；本协议不能证明流量。
意外运动/喷液、反馈>=300ms、通信异常、故障、限位/碰撞风险或急停异常：
立即按现场安全流程停止，必要时现场急停；禁止自动恢复旧目标。
READY_FOR_PHYSICAL_TEST仅表示代码路径和清单准备，不代表当前设备允许动作。

## 最终验证记录（2026-09-14）

- bash -n debug.sh：PASS；50.1/50.2 dry-run：只报告NOT_TESTED、不启动控制。
- 非法duration与非法50子项：均退出2，PASS（正确拒绝）。
- washbot_msgs、washbot_base_driver构建：PASS；最后增量构建也PASS。
- 本次实际执行6个CTest入口、129个用例，全通过：
  protocol4=61、protocol5=21、spray=15、runtime=13、node_surface=9、spray_check=10。
- colcon test-result显示198个结果、0错误/失败；其中69个为历史结果，
  不将其计为本次重跑或真实设备测试。
- 原有函数（除新增菜单/分发入口）逐项比对无变化；
  mode29、31–34、41/42相关隔离函数hash一致；并发新增Nav2 mode49完整保留。
- 最后10秒真实UDP：BASE500、IMU499、ULTRASONIC200、SYSTEM100、DEVICE10，
  CRC/version/length/source错误0；SPRAY仍0，fault0701、BASE bit28仍置位，整体FAIL。
- 最后ROS只读：仅观察者节点，无driver/喷头接口，正确FAIL；没有擅自启动driver。
- 实机ACK、动态timeout/急停触发、机械HOLD、喷水/轴运动：NOT_TESTED。
- 最终结论：FAIL（真实喷头状态和当前设备健康条件未满足，软件验证通过）。

归档目录 /home/sunrise/protocol5_spray_backup.2TKfSD：
原始工作树备份、tracked.before.diff、task_only.diff、build/rebuild/final_build/test_logs、
udp_real_final.log、ros_readonly_final.log。task_only.diff不包含他人新增的Nav2功能。
不应直接用原始debug.sh备份覆盖当前文件，否则会覆盖并发工作；
恢复本任务时应审核task_only.diff并仅反向应用本任务hunk。

## 50.1 环境问题修正

实际根因：本机无base_driver_node进程且UDP20001空闲，不是CRC错误或ROS安装损坏。
本次只修改debug入口、只读工具、其测试和本文档，不更改控制驱动、安全参数或固件。
自动模式不会启动驱动；匹配ROS环境只修改观察者子进程，不改变终端或其他节点。
无法确定唯一驱动或读取其环境时拒绝猜测。纯接收转入明确显示ROS NOT_TESTED。
原始ROS严格模式保留；接口缺失时提前报告根因，跳过依赖检查，不降低设备验收条件。
结束提示改为PHYSICAL_TEST_BLOCKED，避免被误解为允许动作。

验证：bash语法通过；16项只读工具测试通过；受影响包增量构建和选定colcon测试通过。
50.1真实5秒采集：BASE251、IMU250、超声100、SYSTEM50、DEVICE5，无解析错误，
SPRAY仍0、FAULT_INTERNAL仍0701。因此环境入口修正生效，但设备完整验收仍FAIL。
运行中真实驱动的环境匹配分支仅通过软件测试；未为验证该分支擅自启动控制驱动。
本轮备份与日志：/home/sunrise/protocol5_spray_env_backup.moawwp。
