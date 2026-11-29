# 洗车机器人 Protocol 4.3 当前开发交接

更新时间：2026-07-31（Asia/Shanghai）

真实上位机：`sunrise@192.168.174.69`

工作空间：`/home/sunrise/ros2_ws`

仓库：`git@github.com:Aatrox114/washbot_ros2.git`

分支：`protocol4.3`

当前软件基线：`626a9af714df0ea572770c4ea93b1d3cc3972401`

本文是 Protocol 4.3 当前状态的唯一交接入口。较早的验收文档仍作为历史
证据保留，但不能覆盖本文的当前结论。

## 一、必须先知道的现场真相

当前下位机未开机，现场决定暂时保持关机。

2026-07-31 模式26在允许输入 `START` 之前执行零运动门控，结果为：

```text
BASE_STATE=0
/wheel/odom=0
ULTRASONIC_STATE=0
Range us0..us5=0
eth0 administratively UP
eth0 carrier=0 / NO-CARRIER
192.168.10.5不可达
```

现场已经确认根因是下位机未开机，不是上位机代码回归。因此：

- 没有输入 `START`；
- 没有创建真实非零速度命令；
- 没有提示现场人员摆放障碍物；
- Protocol 4.3-B真实运动只能写 `NOT TESTED`；
- 当前状态是 `BLOCKED_BY_LOWER_CONTROLLER_POWER_OFF`，不是运动PASS；
- 下位机重新上电前，不要重复调阈值、改网络参数或绕过超声门控。

本次零运动记录：

```text
/tmp/washbot_debug_sunrise_0/
protocol43b_pre_start_20260731_180652.json
```

`/tmp` 记录不是永久归档。恢复现场测试后，应把最终证据复制到持久目录并在
验收文档中记录 SHA-256。

## 二、当前完成度矩阵

状态只使用 `PASS`、`FAIL`、`PARTIAL`、`BLOCKED`、
`READY_FOR_SUPERVISED_TEST` 和 `NOT TESTED`。

| 项目 | 当前状态 | 说明 |
|---|---|---|
| Protocol 4.1基础通信 | PASS | 历史稳定基线 |
| Protocol 4.2真实里程计 | PASS | 历史真机验收；本轮下位机断电未重测 |
| C1雷达 | PASS | 历史完成 |
| EKF、SLAM框架 | PASS | 启动链和静态检查完成 |
| 模式14.1 | PASS | 保持Protocol 4.2稳定行为 |
| 模式24 | PASS / READY_FOR_SUPERVISED_TEST | 固定低速人工入口未被4.3改写 |
| Protocol 4.3-A六路采集 | PASS | 当前项目基线确认完成 |
| 模式25 | PASS（既有基线） | 本轮断电状态未重新执行真机采集 |
| 1000帧有效超声数据 | PASS（既有基线） | 最新有效产物路径需在下次复验时补充归档 |
| 模式26软件实现 | PASS | 方向停车、记录器、双重START门控已实现 |
| Protocol 4.3-B fake MCU | PASS | 独立ROS域、127.0.0.1，9/9场景通过 |
| Protocol 4.3-B真实运动 | BLOCKED / NOT TESTED | 下位机未开机；没有输入START |
| 前/后/左转/右转停车 | NOT TESTED | 必须现场监管运动 |
| 远离障碍退出 | 软件PASS；真机NOT TESTED | 不能用fake结果代替真机 |
| 障碍解除不恢复旧命令 | 软件PASS；真机NOT TESTED | 恢复后必须收到新命令 |
| 六路URDF/TF | BLOCKED | 缺少安装和型号实测数据 |
| 模式14.4安全人工建图 | PASS（软件）；真机BLOCKED | 真实4.3-B复核文件是硬门控 |
| 小范围闭环地图 | NOT TESTED | 不能在下位机断电时完成 |
| 模式27地图和pose graph保存 | PASS（软件）；真机NOT TESTED | 需要14.4产生真实地图 |
| 模式28保存地图定位 | PASS（软件）；真机NOT TESTED | 需要人工地图质量PASS |
| Nav2未激活框架 | PASS（静态）；运行NOT TESTED | 不连接真实底盘 |
| 最终速度安全链 | BLOCKED | `FINAL_MOTION_CHAIN_READY=0` |
| 模式16、17、自动洗车 | BLOCKED | 保持安全锁定 |

### 关于旧的2026-07-27记录

`docs/protocol43_real_acceptance_20260727.md` 记录的是一次较早的真实失败：
当时1100帧均为 `valid=0x00`、`fault=0x3F`。该文件应保留用于追溯，但它
不是当前4.3-A完成状态的最新结论。

当前交接基线明确给出模式25和1000帧有效数据已经PASS，但仓库文档尚未记录
后来那次有效1000帧采集的持久路径和SHA-256。下次下位机上电后应优先重新
执行模式25并补齐归档，避免以后再次混淆“历史失败”和“当前通过”。

## 三、正式协议与安全职责

正式规范来源：
`origin/main@47e01fc:docs/protocol4_stages/protocol4_3_ultrasonic_basic_stop.md`。
当前 `protocol4.3` 分支没有复制这份文件；交接人必须从上述只读来源核对，
不得用代码注释或旧验收记录替代正式规范。

Protocol 4.3继续复用Protocol 4共享帧格式：

```text
frame header = AA 55
wire version = 0x01
CRC = CRC16-MODBUS
transport = UDP
ULTRASONIC_STATE type = 0x03
payload length = 29 bytes
full frame length = 39 bytes
```

不要创建 `version=0x43`、第二套CRC或第二套FrameCodec。

下位机负责：

- 距离阈值；
- 正式方向 `active_mask`；
- 连续帧触发和释放滞回；
- 写零电机目标和实际停车；
- 人工维护模式下向远离障碍方向退出；
- ESTOP、驱动和编码器硬件安全。

上位机负责：

- 严格解析 `ULTRASONIC_STATE`；
- 六路连续健康启动门和300 ms失联门；
- 诊断、Range发布和验收记录；
- stop/fault/失联时清除旧命令；
- 恢复后保持零速，等待新的合法CMD_VEL；
- 在任何真实运动入口前审计速度publisher和底盘订阅者。

上位机不得复制、放宽或覆盖下位机正式距离阈值和方向停车策略。

## 四、六路正式方向与缺失安装数据

坐标约定：`+x`向前、`+y`向左、`+z`向上，俯视逆时针yaw为正。

| 通道 | 正式方向 | yaw | 参与方向 |
|---|---|---:|---|
| US0 | 正前 | 0° | 前进、旋转 |
| US1 | 左前 | +60° | 前进、旋转 |
| US2 | 左后 | +120° | 后退、旋转 |
| US3 | 正后 | 180° | 后退、旋转 |
| US4 | 右后 | -120° | 后退、旋转 |
| US5 | 右前 | -60° | 前进、旋转 |

正式方向mask：

```text
forward = 0x23 = US5 + US0 + US1
reverse = 0x1C = US2 + US3 + US4
rotation = 0x3F = US0..US5
```

当前不能创建 `base_link -> ultrasonic_us0..us5` 空间TF，因为缺少：

- 每路实测 `x/y/z`；
- 每路实测 `roll/pitch`；
- 安装误差确认；
- 传感器型号；
- 厂商或实测FOV；
- 确认后的 `min_range/max_range`。

已知方向yaw不能替代缺失的平移和型号数据。状态保持：

```text
BLOCKED_BY_INSTALLATION_DATA
```

缺少六路空间TF不会阻止协议、方向门控和模式26软件验收，但会阻止六路空间
可视化和正式URDF验收。

## 五、已实现的软件入口

### 模式25：Protocol 4.3-A无运动验收

- 只启动4.3 base_driver；
- 不创建速度publisher；
- 检查BASE_STATE、wheel odom、六路聚合消息、六个Range和diagnostics；
- 要求零速度、ODOM VALID、六路健康和无基础故障；
- 输出严格JSON。

### 模式26：Protocol 4.3-B受监督方向停车

固定合同：

```text
protocol_version=4.3
cmd_topic=/cmd_vel_real_test
publish_tf=false
autonomous_mode=false
max_vx=0.05 m/s
max_wz=0.10 rad/s
```

START前和START后都会重新执行零运动门控。任何检查失败时保持零速并拒绝
键盘。只有现场用户本人可以输入：

```text
START
W S A D
Space
Q
```

`protocol43_obstacle_recorder` 是只读记录器。它不订阅速度话题，而是读取
BASE_STATE命令回显，因此 `/cmd_vel_real_test` 仍只有base_driver一个
订阅者。记录器不会自动推断真实运动PASS。

真实4.3-B完成后，由现场复核人员基于原始记录填写：

```text
模板：docs/protocol43b_acceptance_template.json
运行文件：acceptance/protocol43b_latest.json
```

检查器验证人工结论、八项用例、真实硬件声明、原始记录SHA-256和测试软件
Git祖先关系。默认 `NOT_TESTED` 模板不能打开14.4。

### 模式14.4：Protocol 4.3安全人工建图

启动顺序固定为：

```text
验证真实4.3-B acceptance
-> Protocol 4.3 base_driver
-> 六路/里程计零运动门控
-> C1和robot_state_publisher
-> /scan及固定TF门控
-> EKF
-> /odom及odom->base_footprint门控
-> SLAM Toolbox
-> /map及map->odom门控
-> 只读rosbag
-> START前再次全栈门控
-> 用户本人键盘
```

超声只参与下位机近距离停车，不进入里程计、EKF或地图数据。

### 模式27：地图和pose graph成套保存

仅在14.4完整受管栈、零速门控和SLAM仍健康时运行。保存：

```text
<prefix>.yaml
<prefix>.pgm 或 <prefix>.png
<prefix>.posegraph
<prefix>.data
<prefix>.manifest.json
```

manifest包含Git SHA、分支、参数文件哈希、地图产物哈希、4.3-B验收文件哈希
和rosbag路径。创建结果固定为：

```text
CREATED_NOT_QUALITY_ACCEPTED
```

文件保存成功不等于地图质量PASS。

### 模式28：保存地图定位验收

模式28要求真实闭环地图质量文件：

```text
模板：docs/protocol43_mapping_acceptance_template.json
运行文件：acceptance/protocol43_mapping_latest.json
```

它验证地图manifest及全部文件哈希、Git祖先关系、闭环质量项目和实测回起点
误差，然后启动4.3底盘、C1、EKF和SLAM localization。

模式28每个launch都显式固定：

```text
start_nav2=false
autostart=false
```

脚本不会自动发布 `/initialpose`，不会自动移动机器人。

## 六、软件测试与证据

最终fake MCU命令：

```bash
PROTOCOL43B_TEST_DOMAIN_ID=151 \
  bash scripts/test_protocol43b_fake_mcu.sh
```

隔离边界：`ROS_LOCALHOST_ONLY=1`、独立ROS domain、`127.0.0.1`和非生产
UDP端口，不连接 `192.168.10.5`。

结果为9/9 PASS：

```text
normal
front
rear
rotate_left
rotate_right
fault
timeout
recovery
profile42
```

最终fake记录：

```text
/tmp/washbot_protocol43b_fake_sunrise_151_14274
```

目标包最终结果：

```text
colcon build：7 packages finished
washbot_base_driver：112 tests，0 failure
washbot_cmd_adapter：3 tests，0 failure，1 skipped
washbot_bringup：6 tests，0 failure，1 skipped
bash -n debug.sh：PASS
git diff --check：PASS
```

全局 `colcon test-result --verbose` 仍汇总为12个failure，全部来自历史
`washbot_description/launch/washbot_scan_test.launch.py`：1个E501和10个E122
被CTest/xunit重复汇总。本轮没有修改该文件、删除结果或降低检查规则。

模式19静态检查已经通过：

- mapping/navigation launch参数可解析；
- 导航URDF通过 `check_urdf`；
- 5个YAML可加载；
- controller和behavior只输出 `/cmd_vel_nav`；
- 默认 `start_nav2=false`、`autostart=false`；
- launch不包含 `/cmd_vel_selected`、`/cmd_vel_final`或真实底盘连接。

详细本轮记录：`docs/protocol43b_status_20260731.md`。

## 七、Git交付

本轮开发前SHA：

```text
a5d3112d7f0d262e20e7176b6ec2546d442984ee
```

软件和原始状态文档提交：

```text
1003f8daeedd4eae49b9b85a73b06b9ce0878b27
feat(protocol43): add supervised directional stop workflow

7f50e50fd1b90c57fd13d300e58fa3da0303502b
feat(mapping): add gated protocol43 mapping and localization

626a9af714df0ea572770c4ea93b1d3cc3972401
docs(protocol43): record obstacle and mapping readiness
```

推送后已确认：

```text
local HEAD = origin/protocol4.3 = GitHub remote
工作区干净
跟踪分支正确
force push未使用
```

## 八、Nav2与最终速度链边界

目标规划仍是：

```text
/cmd_vel_nav
-> cmd_vel_arbiter
-> velocity_smoother
-> collision/safety gate
-> motion_gate
-> /cmd_vel_final
-> base_driver
```

当前只有 `cmd_vel_arbiter` 的隔离框架，完整链路尚未实现和真机验收。
Protocol 4.3下位机超声安全必须始终独立存在，不能被Nav2绕过。

必须保持：

```text
FINAL_MOTION_CHAIN_READY=0
Nav2 autostart=false
Nav2不连接真实底盘
模式16锁定
模式17锁定
自动洗车锁定
```

不要把模式15或 `/cmd_vel_nav` 手工重映射到 `/cmd_vel_real_test`。

## 九、下位机以后上电后的唯一执行顺序

先同步代码：

```bash
ssh sunrise@192.168.174.69
cd /home/sunrise/ros2_ws
git switch protocol4.3
git pull --ff-only origin protocol4.3
git status --short --branch
source /opt/ros/humble/setup.bash
source install/setup.bash
```

然后按顺序执行：

1. 确认eth0恢复carrier，`ping 192.168.10.5`成功；
2. 确认场地清空、急停可触及、机器人旁有人监管；
3. 运行 `bash ./debug.sh 25`，重新归档当前六路有效1000帧证据；
4. 运行 `bash ./debug.sh 26`；所有门控通过后才由用户本人输入 `START`；
5. 用户本人按 `W/S/A/D/Space/Q`，现场人员逐项控制障碍；
6. 审核模式26 JSON，填写 `acceptance/protocol43b_latest.json`；
7. 运行 `bash ./debug.sh 14.4`，由用户本人执行短直线、低速90°转弯、小矩形
   或小闭环、回到起点附近、`Space`、`Q`；
8. 检查闭环对齐、双墙、重影、地图旋转、撕裂、转弯漂移和回起点误差；
9. 运行 `bash ./debug.sh 27` 保存地图、pose graph和manifest；
10. 审核地图和rosbag，填写 `acceptance/protocol43_mapping_latest.json`；
11. 运行 `bash ./debug.sh 28`，现场设置初始位姿，再由用户本人做小范围定位
    恢复测试；
12. 继续保持Nav2未激活，不进入模式16、17或自动洗车。

Codex和自动脚本不得代替用户输入真实 `START` 或任何非零方向键。

## 十、明确禁止的做法

- 不得用fake MCU结果声明真实停车PASS；
- 不得在下位机关机时写 `READY_FOR_SUPERVISED_PROTOCOL43B_TEST`；
- 不得降低阈值、关闭门控或跳过测试制造PASS；
- 不得使用模式24代替Protocol 4.3-B验收；
- 不得根据方向角编造六路平移、型号、FOV或量程；
- 不得让Nav2直接发布到 `/cmd_vel_real_test` 或 `/cmd_vel_final`；
- 不得提前进入Protocol 4.4、模式16、模式17、行为树或自动洗车；
- 不得 `reset --hard`、`clean -fd`、force push或覆盖未知用户修改。

## 十一、接手者开始工作前检查清单

```text
[ ] 已完整阅读本文
[ ] 已阅读Protocol 4.3正式规范
[ ] 已阅读docs/protocol43b_status_20260731.md
[ ] 已确认下位机当前上电状态
[ ] 已确认protocol4.3与origin一致、工作区干净
[ ] 已确认没有速度publisher或未知底盘进程
[ ] 已确认现场监管和急停条件
[ ] 已理解真实4.3-B未完成
[ ] 已理解六路空间TF仍缺安装数据
[ ] 已理解Nav2和最终速度链仍未就绪
```
