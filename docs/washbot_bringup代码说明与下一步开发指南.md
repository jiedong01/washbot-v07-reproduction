# washbot_bringup 代码说明与下一步开发指南

更新时间：2026-08-04（Asia/Shanghai）

适用分支：`protocol4.3`

适用阶段：不做仿真、不连接真实底盘，仅进行代码阅读、实现、构建和自动测试。

## 1. 先看结论

`washbot_bringup` 是 Washbot ROS2 工程的系统集成包。它不负责解析下位机
UDP协议，也不直接实现洗车业务，而是把底盘里程计、雷达、TF、EKF、SLAM、
Nav2、速度仲裁和未来的运动安全组件组织成一套受控启动链。

当前包内已经具备：

- C1雷达、机器人固定TF、EKF、SLAM Toolbox的启动框架；
- 保存地图定位和未激活Nav2的启动框架；
- `/cmd_vel_teleop`、`/cmd_vel_task`、`/cmd_vel_nav` 三路速度仲裁器；
- 已实现并完成ROS2包装的失效关闭 `motion_gate`；
- 已接入平滑器和碰撞监控、但不连接底盘的阶段D独立软件链；
- 地图、pose graph、参数和验收文件的哈希归档工具；
- 自主工位建图的只读规划入口和严格运动锁。

阶段D完成后的最终速度安全链状态如下：

```text
/cmd_vel_nav、/cmd_vel_task、/cmd_vel_teleop
                    |
                    v
             cmd_vel_arbiter
                    |
                    v
          /cmd_vel_selected
                    |
                    v
           velocity_smoother       已接入并由专用生命周期管理器激活
                    |
                    v
           collision_monitor       已接入，参数尚未真机验收
                    |
                    v
              motion_gate          已实现，部署输出锁定
                    |
                    v
            /cmd_vel_final         尚未成为正式入口
                    |
                    v
             base_driver           当前禁止连接
```

阶段E也已经完成：`debug.sh` 现在提供模式29，一键启动并检查阶段D软件链，模式8
负责安全清理。下一步应进入真实接入前的评审和验收准备，而不是直接连接底盘；
Nav2、模式16、模式17和自主洗车仍保持锁定。

## 2. 这个包在系统中的位置

项目中几个主要包的职责大致如下：

| 包 | 主要职责 |
|---|---|
| `washbot_base_driver` | Protocol 4.1/4.2/4.3通信、底盘状态、里程计、超声和底层命令门控 |
| `washbot_description` | 机器人URDF、网格和固定结构关系 |
| `washbot_decision` | 工位识别、任务状态机、候选目标和未来洗车决策 |
| `washbot_bringup` | 启动、配置、话题接线、TF所有权和系统级安全边界 |

`washbot_bringup` 的核心价值不是某一个算法，而是保证多个ROS节点按照正确
参数和安全顺序运行。例如：

- `washbot_base_driver` 发布 `/wheel/odom`；
- EKF读取 `/wheel/odom`，发布 `/odom` 和 `odom -> base_footprint`；
- `robot_state_publisher` 发布 `base_footprint -> base_link` 和
  `base_link -> rplidar_link`；
- SLAM Toolbox读取 `/scan` 和 `/odom`，发布 `map -> odom`；
- Nav2读取地图、定位和雷达，生成 `/cmd_vel_nav`；
- 最终速度安全链决定Nav2或人工命令能否到达底盘。

如果这些组件被随意重映射，可能产生重复TF、多个底盘速度订阅者、绕过安全门
或旧速度在故障恢复后重新生效。因此，本包的修改重点应该是“接口合同和失效
行为”，而不是只追求节点能够启动。

## 3. 目录结构

```text
src/washbot_bringup/
├── washbot_bringup/       Python节点和命令行工具
├── launch/                ROS2系统组合与启动入口
├── config/                EKF、SLAM、Nav2和工位建图参数
├── test/                  单元测试和代码规范检查
├── resource/              ament Python包索引标识
├── setup.py               Python节点注册和文件安装
├── setup.cfg              ROS2 Python脚本安装目录
├── package.xml            ROS2依赖声明
└── NAVIGATION_FRAMEWORK.md 导航架构和安全边界说明
```

## 4. Python节点和工具

### 4.1 `washbot_bringup/cmd_vel_arbiter.py`

这个节点负责速度源仲裁。

默认输入：

```text
/cmd_vel_teleop   人工遥控
/cmd_vel_task     任务层速度
/cmd_vel_nav      Nav2速度
```

默认输出：

```text
/cmd_vel_selected
/cmd_vel_arbiter/active_source
```

默认优先级：

```text
teleop > task > nav
```

现有实现会：

- 分别保存三路命令及其接收时间；
- 检查速度是否包含NaN或Inf；
- 只保留差速底盘使用的 `linear.x` 和 `angular.z`；
- 根据配置的优先级选择仍在有效期内的输入；
- 在活动速度源变化时发布状态；
- 所有输入超时后停止发布 `/cmd_vel_selected`。

“超时后停止发布”是有意设计，不是遗漏。它让下游能识别上游命令已经丢失。
但是 Nav2 `velocity_smoother` 可能在上游停止后继续输出一段减速命令，所以不能
只依赖平滑器。现有 `motion_gate` 已独立观察 `/cmd_vel_selected` 的接收时间。

当前建议：

- 暂时不要重写仲裁逻辑；
- 增加对优先级、输入超时、非法浮点数和输入源切换的单元测试；
- 不要把它的输出直接重映射到 `/cmd_vel_final` 或真实底盘。

### 4.2 `washbot_bringup/mapping_artifacts.py`

这个工具负责地图产物的来源追溯和人工验收门控。它与运动控制链没有直接关系。

创建地图manifest时，它检查并记录：

- `<prefix>.yaml`；
- `<prefix>.pgm` 或 `<prefix>.png`；
- `<prefix>.posegraph`；
- `<prefix>.data`；
- 底盘、EKF、SLAM、Nav2和导航URDF参数文件；
- 当前Git SHA、分支和工作区状态；
- Protocol 4.3-B人工验收文件及其SHA-256；
- 可选的rosbag路径。

它固定输出：

```text
CREATED_NOT_QUALITY_ACCEPTED
```

意思是“文件创建成功，但地图质量还没有被人工判定为通过”。检查模式还会验证
地图文件、参数和验收文件是否被修改，以及记录的Git SHA是否属于当前代码历史。

当前建议：保持不动。除非地图产物格式或正式验收schema发生变化，否则不要在
开发 `motion_gate` 时顺带修改该工具。

### 4.3 `washbot_bringup/__init__.py`

空的Python包标识文件，没有运行逻辑，通常不需要修改。

## 5. Launch文件

### 5.1 `launch/c1_lidar_tf.launch.py`

这是一个较早的独立C1雷达调试入口。它启动C1驱动，并直接发布：

```text
base_link -> rplidar_link
base_link -> left_wheel_link
base_link -> right_wheel_link
```

重要限制：不要把它与新的 mapping/navigation launch 同时启动。新的导航URDF
也会提供 `base_link -> rplidar_link`，同时运行会造成重复TF发布者。

当前建议：不作为最终速度链的修改目标。以后可以单独整理参数化和重复TF防护，
但优先级低于 `motion_gate`。

### 5.2 `launch/washbot_mapping.launch.py`

这是二维人工建图基础启动文件，可按参数分别启动：

- 导航专用 `robot_state_publisher`；
- C1雷达；
- `robot_localization` EKF；
- SLAM Toolbox mapping；
- RViz。

它不启动 `washbot_base_driver`，也不创建键盘速度publisher。真实Protocol 4.3
人工建图由根目录 `debug.sh 14.4` 分阶段启动底盘、传感器、EKF和SLAM，并在
每个阶段执行零运动门控。

当前建议：不要为了新增速度安全链直接修改它。建图框架与自动速度链应保持解耦。

### 5.3 `launch/washbot_navigation.launch.py`

这是保存地图定位和Nav2服务器的组合入口，可启动：

- 导航URDF和固定TF；
- C1雷达；
- EKF；
- SLAM Toolbox localization；
- Nav2 controller、planner、behavior、BT navigator、waypoint follower；
- Nav2 lifecycle manager；
- RViz。

当前Nav2的 controller 和 behavior 都被重映射为只输出：

```text
/cmd_vel_nav
```

它们不会直接连接 `/cmd_vel_real_test`、`/cmd_vel_final` 或底盘。

安全默认值为：

```text
start_nav2=false
autostart=false
```

当前建议：不要把 `motion_gate` 直接添加到这里。阶段C已经建立独立的
`washbot_motion_chain.launch.py` 进行隔离检查，并且没有改变模式15、模式19和
模式28对“Nav2与底盘断开”的静态合同。

### 5.4 `launch/washbot_motion_chain.launch.py`

这是阶段C创建、阶段D补齐的独立软件运动链。当前默认启动：

```text
cmd_vel_arbiter
velocity_smoother
collision_monitor
motion_gate（output_enabled=false）
motion_chain_lifecycle_manager
```

生命周期管理器只负责配置并激活平滑器和碰撞监控，不会启动或激活Nav2导航服务。
当前默认值为：

```text
start_velocity_smoother=true
start_collision_monitor=true
connect_base_driver=false
```

`connect_base_driver=true` 会在任何节点动作被创建前拒绝。虽然阶段D已产生
`/cmd_vel_collision_safe`，但launch再次显式覆盖 `output_enabled=false`，门控仍保持
`deployment_locked`，不会发布 `/cmd_vel_final`。这个launch没有加入 `debug.sh` 或
现有navigation/workbay入口。

### 5.5 `launch/washbot_workbay_mapping.launch.py`

这个launch把以下三部分组合起来：

```text
washbot_mapping.launch.py
washbot_navigation.launch.py
washbot_decision/workbay_mapping_manager
```

它用于自主工位建图的规划框架，但本次交付故意保持运动锁定：

```python
FINAL_MOTION_CHAIN_READY = False
```

并且默认：

```text
plan_only=true
allow_autonomous_motion=false
start_nav2=false
autostart_nav2=false
```

在 `FINAL_MOTION_CHAIN_READY` 为false时，请求启动自主运动会直接抛出错误。
即使有人误把常量改为true，代码仍有第二层保护，说明当前交付没有正式的自主
执行入口。

当前建议：不要解除这里的锁。完成纯代码开发并不等于最终速度链已通过真实底盘
低速验收，因此不能把常量改成true。

## 6. 配置文件

### 6.1 `config/ekf_localization.yaml`

该文件配置 `robot_localization/ekf_node`：

- 输入 `/wheel/odom`；
- 输出 `/odom`；
- 发布 `odom -> base_footprint`；
- 使用二维模式；
- 当前只融合底盘直接报告的 `linear.x` 和 `angular.z`；
- 不重复融合由相同编码器积分得到的位姿；
- IMU接口仅作为注释预留。

当前建议：没有真实IMU、轮径、轮距和协方差标定数据前，不要启用IMU或随意调整
滤波参数。这个文件不是当前纯代码开发重点。

### 6.2 `config/slam_toolbox_mapping.yaml`

该文件用于在线建图，定义：

- `map`、`odom`、`base_footprint`和 `/scan`；
- 地图分辨率和雷达范围；
- scan matching参数；
- 回环检测和相关匹配参数；
- pose graph保存能力。

这些参数最终需要通过真实小闭环地图观察重影、双墙、撕裂和回起点误差后调整。
只阅读代码时不要凭感觉修改。

### 6.3 `config/slam_toolbox_localization.yaml`

该文件用于加载已经保存的pose graph进行定位。它要求配套的：

```text
<path>.posegraph
<path>.data
```

当前 `map_start_pose: [0.0, 0.0, 0.0]` 只是调试起点，真实初始位姿必须由现场
人员设置和核对。不能在没有真实地图的情况下把这个值当成正式配置。

### 6.4 `config/nav2_params.yaml`

该文件配置Nav2的：

- DWB局部控制器；
- Navfn全局规划器；
- local/global costmap；
- 激光障碍层和膨胀层；
- 恢复行为；
- waypoint follower；
- lifecycle manager。

当前轮廓只是底盘网格推导出的临时 `0.40 m x 0.40 m` 方形，明确没有包含刷臂、
保险杠、软管、运动机构和安装误差。速度上限、加速度、膨胀半径、激光有效范围
和控制器参数也没有完成真实自主运动验收。

当前建议：可以检查语法和接口，但不要把临时参数标记为可用于真实自主洗车。

### 6.5 `config/workbay_autonomous_mapping.yaml`

这是 `washbot_decision/workbay_mapping_manager` 的配置，包含：

- 工位墙面RANSAC检测；
- 墙线合并、入口识别和几何稳定性判断；
- 候选目标和安全距离；
- 动态障碍判断；
- 地图保存和任务超时；
- 未来运动模式需要的安全健康话题。

它已经预留：

```text
/localization_health
/base/safety_state
/motion_gate/allow_motion
/workbay_mapping/dynamic_obstacle
```

其中 `/motion_gate/allow_motion` 是本次要实现的关键接口之一。

需要特别注意一个当前接口差异：

- `washbot_base_driver` 实际发布的 `/base/safety_state` 类型是
  `std_msgs/msg/UInt8`；
- `workbay_mapping_manager` 当前把同名话题声明为 `std_msgs/msg/String`，并按
  `ready/safe/ok/enabled` 等字符串判断。

ROS2中同名话题的消息类型必须一致。这一差异不会影响当前 `plan_only=true` 的
只读入口，但未来启用运动前必须解决。推荐让 `motion_gate` 直接读取底盘的UInt8
状态和 `washbot_msgs/BaseState`，再统一发布自己的Bool允许状态及String原因；
任务管理器不应自行解释另一套底盘安全语义。

### 6.6 `config/motion_chain.yaml`

这是阶段C新增、阶段D扩展的独立运动链参数文件，统一定义仲裁器、平滑器、碰撞监控
和门控的话题、超时、优先级、速度上限与底盘阻塞位。当前关键合同是：

- 仲裁输出固定为 `/cmd_vel_selected`；
- 平滑器输出固定为 `/cmd_vel_smoothed`；
- 碰撞监控读取 `/cmd_vel_smoothed` 和 `/scan`，输出
  `/cmd_vel_collision_safe`；
- 门控候选输入固定为 `/cmd_vel_collision_safe`；
- 权威底盘状态固定为 `/base/state`；
- 未来最终出口固定为 `/cmd_vel_final`；
- `output_enabled=false`；
- 只允许 `SAFETY_NORMAL=0`，且正式故障掩码不得被删减；
- 仲裁优先级保持 `teleop > task > nav`。

碰撞监控的停止区来自当前临时 `0.40 m x 0.40 m` 底盘轮廓，仅用于接口与启动
检查，不代表完整机器人几何，也没有经过真实停车距离、雷达盲区或水渍地面验收。

配置文件中的输出锁之外，launch还有一次 `output_enabled=false` 覆盖，避免只修改
YAML一个位置就意外开放正式输出。

## 7. 打包和测试文件

### 7.1 `setup.py`

负责安装launch/config，并把Python函数注册为ROS2可执行程序。目前注册：

```text
cmd_vel_arbiter
mapping_artifacts
motion_gate
```

### 7.2 `package.xml`

声明运行和测试依赖。当前已有 `rclpy`、`geometry_msgs`、`std_msgs`、
`washbot_msgs`、`nav2_velocity_smoother`、`nav2_collision_monitor` 和导航依赖，
已经满足 `motion_gate` 读取
`washbot_msgs/BaseState` 的要求。当前没有读取diagnostics，因此没有额外增加
`diagnostic_msgs`。

### 7.3 `setup.cfg` 和 `resource/washbot_bringup`

前者指定Python节点安装到 `lib/washbot_bringup`，后者是ament包索引标识。
新增普通Python节点时通常不需要修改这两个文件。

### 7.4 `test/`

当前测试包括：

- `test_mapping_artifacts.py`：地图产物和人工验收门控；
- `test_motion_gate.py`：不依赖ROS图的门控状态机合同；
- `test_motion_gate_node.py`：ROS包装参数、消息转换、输出锁和发布行为；
- `test_motion_chain_launch.py`：阶段C YAML、话题图、节点数量和后续组件硬锁；
- `test_flake8.py`：Python代码格式；
- `test_pep257.py`：docstring规范；
- `test_copyright.py`：版权检查，目前跳过。

`motion_gate` 的纯逻辑与ROS包装已有功能测试；阶段C还增加了静态launch合同测试。
`cmd_vel_arbiter` 仍缺少独立功能测试，可在阶段D接线前补充其超时、优先级和非法
输入测试，但不需要因此重写现有仲裁器。

## 8. 下一步应该开发什么

### 8.1 已完成目标：独立 `motion_gate` 和阶段C脚手架

已经新增：

```text
src/washbot_bringup/washbot_bringup/motion_gate.py
src/washbot_bringup/washbot_bringup/motion_gate_node.py
src/washbot_bringup/test/test_motion_gate.py
src/washbot_bringup/test/test_motion_gate_node.py
src/washbot_bringup/test/test_motion_chain_launch.py
src/washbot_bringup/config/motion_chain.yaml
src/washbot_bringup/launch/washbot_motion_chain.launch.py
```

并已小范围修改：

```text
src/washbot_bringup/setup.py
src/washbot_bringup/package.xml
src/washbot_bringup/NAVIGATION_FRAMEWORK.md
```

这些阶段始终没有修改：

```text
FINAL_MOTION_CHAIN_READY=0
washbot_workbay_mapping.launch.py中的运动锁
debug.sh中的模式16/17锁
真实base_driver的cmd_topic
Nav2的autostart默认值
```

### 8.2 建议的 `motion_gate` 输入输出

建议输入：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/cmd_vel_collision_safe` | `geometry_msgs/Twist` | collision monitor处理后的候选速度 |
| `/cmd_vel_selected` | `geometry_msgs/Twist` | 独立监测仲裁器命令的新鲜度 |
| `/base/safety_state` | `std_msgs/UInt8` | 底盘正式安全状态 |
| `/base/state` | `washbot_msgs/BaseState` | ESTOP、故障、实际/命令速度和状态flags |
| `/localization_health` | `std_msgs/Bool` | 未来自主模式的定位健康门控，可先配置为可选 |

建议输出：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/cmd_vel_final` | `geometry_msgs/Twist` | 唯一最终速度出口，开发期不得连接真实底盘 |
| `/motion_gate/allow_motion` | `std_msgs/Bool` | 供任务管理器和健康面板读取 |
| `/motion_gate/reason` | `std_msgs/String` | 明确报告阻塞原因 |

候选输入话题名字可以调整，但必须保证接口唯一且在配置和launch中一致。

### 8.3 `motion_gate` 必须具备的状态逻辑

建议至少定义以下状态：

```text
STARTUP_BLOCKED
WAITING_FOR_FRESH_COMMAND
ALLOWED
BLOCKED_COMMAND_TIMEOUT
BLOCKED_BASE_STATE_TIMEOUT
BLOCKED_BASE_SAFETY
BLOCKED_ESTOP
BLOCKED_BASE_FAULT
BLOCKED_INVALID_COMMAND
```

基本规则：

1. 节点启动时默认不允许运动。
2. 没有收到新鲜的 `/cmd_vel_selected` 时不得放行。
3. collision-safe命令本身也必须新鲜、有限且只包含支持的自由度。
4. 底盘安全状态或BASE_STATE超时应立即关闭门控。
5. ESTOP、驱动、编码器、过流、欠压、过温和通信故障应关闭门控。
6. 关闭门控时清除缓存的旧运动命令。
7. 故障解除后保持禁止，直到收到故障解除之后的新命令。
8. 不得因为恢复前缓存的非零命令仍存在而自动恢复运动。
9. 发布到 `/cmd_vel_final` 的速度必须再次检查NaN、Inf和配置上限。
10. 节点退出时应尽最大努力发布有限次数零速，但不能把退出零速当成唯一安全机制。

### 8.4 零速发布还是停止发布

这里需要明确区分两种情况：

- 上游命令超时：最终目标是让底盘驱动自己的命令watchdog触发QUICK_STOP，因此
  长期不断发布零速可能掩盖“上游已经失联”；
- 门控刚从允许切换为禁止：可以发送一个短暂、有限次数的零速burst，用于快速
  清除正常链路中的非零命令，之后停止发布，让底盘watchdog继续提供独立保护。

具体burst次数和时间需要形成明确参数，并通过测试验证。不能无限发布零速度并
宣称已经具备完整的失联安全。

### 8.5 为什么先实现 `motion_gate`

`velocity_smoother` 和 `collision_monitor` 都有Nav2现成节点，可以先通过配置
接入；真正缺少的项目专属逻辑是：

- 同时理解上游命令是否新鲜；
- 理解底盘Protocol 4状态；
- 在故障恢复后要求新命令；
- 提供统一的 `allow_motion` 和原因；
- 确保 `/cmd_vel_final` 是唯一受控出口。

因此先把 `motion_gate` 状态机和测试写清楚，后续接入平滑器和碰撞监控时更容易
验证整条链路，而不是只得到一串“能启动但安全语义不确定”的节点。

## 9. 推荐开发顺序

### 阶段A：定义合同和纯逻辑测试

实施状态：**已完成（2026-08-04）**。

实际新增文件：

```text
src/washbot_bringup/washbot_bringup/motion_gate.py
src/washbot_bringup/test/test_motion_gate.py
```

本阶段没有新增ROS节点入口、publisher、subscriber、launch或真实底盘接线。
`motion_gate.py` 当前是完全不依赖 `rclpy` 的纯逻辑模块，供阶段B包装成ROS2节点。

已经确定的合同：

- 默认只允许Protocol 4 `SAFETY_NORMAL=0`；
- 复用底盘启动门控的通信、ESTOP、超声、编码器、驱动、电气、里程计和控制循环
  故障位；
- `/cmd_vel_selected` 和未来collision-safe命令分别进行新鲜度判断；
- 默认两路命令超时均为0.25秒，BASE_STATE超时为0.50秒；
- 默认最大 `linear.x=0.30 m/s`、`angular.z=0.60 rad/s`；
- 非有限值、超限速度和不支持的Twist分量直接拒绝，不静默裁剪；
- 进入底盘阻塞、退出底盘阻塞、BASE_STATE超时或遥测间隔超时时清除两路命令；
- 恢复后必须重新收到两路合法命令，不能复用故障前或失联期间的命令。

纯逻辑测试覆盖启动禁止、正常放行、两路独立超时、BASE_STATE超时、遥测间隔、
NaN/Inf、非差速分量、速度超限、ESTOP、正式故障位、非正常安全状态和恢复后
新命令要求。阶段A完成不改变 `FINAL_MOTION_CHAIN_READY=0`。

原定步骤如下，均已落实：

1. 确认输入输出话题和消息类型。
2. 定义底盘安全状态、故障flags和超时规则。
3. 编写不依赖ROS执行器的状态机类。
4. 先写 `test_motion_gate.py`，覆盖允许与拒绝路径。

至少覆盖：

- 启动默认禁止；
- 新鲜正常命令可以放行；
- NaN和Inf拒绝；
- selected命令超时；
- collision-safe命令超时；
- BASE_STATE超时；
- ESTOP和基础故障；
- 故障解除后旧命令不能恢复；
- 故障解除后新命令才能重新放行；
- 输入速度超过上限时拒绝或保守裁剪；
- 不支持的 `linear.y` 等分量不能静默进入底盘。

### 阶段B：实现ROS2节点包装

实施状态：**已完成（2026-08-04）**。

实际新增和修改：

```text
新增 src/washbot_bringup/washbot_bringup/motion_gate_node.py
新增 src/washbot_bringup/test/test_motion_gate_node.py
修改 src/washbot_bringup/setup.py
修改 src/washbot_bringup/package.xml
```

节点已经注册为：

```bash
ros2 run washbot_bringup motion_gate
```

阶段B当时没有加入任何launch、`debug.sh` 或真实底盘启动流程。阶段C现在只把它
加入独立的 `washbot_motion_chain.launch.py`，仍未加入 `debug.sh`、navigation、
workbay或真实底盘启动流程。节点参数
`output_enabled` 默认且安装后仍为false。在该默认值下，节点可以订阅和评估状态，
但只发布：

```text
/motion_gate/allow_motion = false
/motion_gate/reason = deployment_locked
```

不会向 `/cmd_vel_final` 发布速度消息。以后即使在隔离测试中显式打开输出，仍需
同时满足阶段A状态机的BASE_STATE、故障、两路命令新鲜度和命令合法性检查。
阶段B还禁止在 `output_enabled=true` 时继续使用正式 `/cmd_vel_final`；隔离测试
必须显式改用例如 `/cmd_vel_motion_gate_test` 的非生产话题，否则节点拒绝启动。

阶段B实际接口：

| 方向 | 话题 | 类型 |
|---|---|---|
| 输入 | `/cmd_vel_selected` | `geometry_msgs/msg/Twist` |
| 输入 | `/cmd_vel_collision_safe` | `geometry_msgs/msg/Twist` |
| 输入 | `/base/state` | `washbot_msgs/msg/BaseState` |
| 输出 | `/cmd_vel_final` | `geometry_msgs/msg/Twist` |
| 输出 | `/motion_gate/allow_motion` | `std_msgs/msg/Bool` |
| 输出 | `/motion_gate/reason` | `std_msgs/msg/String` |

`/base/state` 是阶段B唯一权威的底盘安全输入，因为它同时包含 `safety_state` 和
`status_flags`。节点没有再次订阅内容重复的 `/base/safety_state` UInt8副本，避免
两个底盘状态话题到达顺序不同而产生互相矛盾的新鲜度判断。

ROS包装层使用 `time.monotonic()`、线程锁和定时器。状态输出使用可靠、
transient-local QoS；速度输入和输出使用普通volatile QoS，不让历史速度传给
后来加入的订阅者。从允许切换为禁止时，若输出已在隔离测试中显式打开，只发送
有限次数的零速burst，随后停止速度发布，不用无限零速掩盖上游失联。

阶段B还增加了一项命令时序要求：新的 `/cmd_vel_selected` 到达后，必须等待时间
不早于它的collision-safe输出，旧的碰撞检查结果不能授权更新后的源命令。

参数化不等于可以放宽安全合同。阶段B只允许缩短超时时间、降低速度上限或增加
阻塞故障位；不能允许非NORMAL安全状态、删除正式阻塞位、延长最大超时或提高
`0.30 m/s`、`0.60 rad/s` 的阶段上限。

原定步骤如下，均已落实：

1. 创建订阅者和publisher。
2. 使用单调时间执行新鲜度判断。
3. 定时发布门控状态和原因。
4. 保证回调并发时状态更新有锁或采用单线程执行器合同。
5. 把话题名、超时和速度上限全部参数化。

阶段B完成时仍不改变：

```text
FINAL_MOTION_CHAIN_READY=0
Nav2 autostart=false
没有motion chain launch（阶段C随后新增隔离launch）
没有真实base_driver连接
模式14.3、16、17继续锁定
```

### 阶段C：加入独立launch和配置

实施状态：**已完成（2026-08-04）**。

实际新增：

```text
src/washbot_bringup/config/motion_chain.yaml
src/washbot_bringup/launch/washbot_motion_chain.launch.py
src/washbot_bringup/test/test_motion_chain_launch.py
```

`washbot_motion_chain.launch.py` 当前支持：

```text
start_arbiter=true
start_velocity_smoother=false
start_collision_monitor=false
start_motion_gate=true
connect_base_driver=false
```

默认launch只创建仲裁器和部署锁定的门控，不创建底盘、平滑器或碰撞监控节点。
`connect_base_driver=true`、`start_velocity_smoother=true`、
`start_collision_monitor=true` 都会在节点启动前被硬拒绝。

阶段C没有 `/cmd_vel_collision_safe` publisher，因此即使忽略部署锁，门控状态机也
不能得到完整的新鲜输入；同时YAML和launch两处都保持 `output_enabled=false`。
默认隔离启动已确认两个节点能够初始化，门控报告 `deployment_locked`。阶段C没有
修改 `debug.sh`，也没有改变：

```text
FINAL_MOTION_CHAIN_READY=0
Nav2 autostart=false
没有真实base_driver连接
模式14.3、16、17继续锁定
```

### 阶段D：接入Nav2标准组件

实施状态：**已完成（2026-08-04）**。

已经增加：

- `nav2_velocity_smoother` 参数和 `/cmd_vel_selected -> /cmd_vel_smoothed`；
- `nav2_collision_monitor` 参数和
  `/cmd_vel_smoothed -> /cmd_vel_collision_safe`；
- 全链的超时、恢复和话题唯一性测试。

独立launch增加了 `motion_chain_lifecycle_manager`，仅管理并激活
`velocity_smoother` 和 `collision_monitor`。隔离启动已确认两个节点完成
`Configuring -> Activating`，管理器报告 `Managed nodes are active`。

阶段D仍保持 `/cmd_vel_final` 与真实底盘断开，YAML和launch继续双重强制
`output_enabled=false`，并且 `connect_base_driver=true` 会被硬拒绝。阶段D没有修改
`debug.sh`、navigation launch或workbay launch。

### 阶段E：更新调试脚本的隔离入口

实施状态：**已完成（2026-08-04）**。

`debug.sh` 新增模式29，只启动安全链、不连接底盘，并验证：

- 没有真实base_driver；
- 没有生产地址连接；
- `/cmd_vel_final` 没有真实底盘订阅者；
- 每个速度话题只有预期的publisher和subscriber；
- `motion_gate` 保持 `output_enabled=false` 和 `deployment_locked`；
- `FINAL_MOTION_CHAIN_READY` 仍为0。

模式29使用现有的工作流锁、PID/PGID/SID身份记录和安全回滚机制。任何节点缺失、
lifecycle未激活、话题数量错误、出现额外速度源或门控锁失效，都会关闭本模式记录的
整个launch进程组。检查成功后软件链保持运行，使用模式8进行安全清理。

实际隔离检查结果：

```text
/velocity_smoother active
/collision_monitor active
/cmd_vel_selected       publishers=1 subscribers=2
/cmd_vel_smoothed       publishers=1 subscribers=1
/cmd_vel_collision_safe publishers=1 subscribers=1
/cmd_vel_final          publishers=1 subscribers=0
/motion_gate output_enabled=false
/motion_gate/reason=deployment_locked
```

这里 `/cmd_vel_final` 的1个publisher是锁定状态的 `motion_gate` endpoint；由于
`output_enabled=false`，它不发送速度，而且没有任何底盘订阅者。

## 10. 当前不要做的事情

- 不要把 `FINAL_MOTION_CHAIN_READY` 改成1；
- 不要解除模式14.3、16、17和自动洗车锁；
- 不要把 `/cmd_vel_nav` 直接重映射到 `/cmd_vel_real_test`；
- 不要把 `/cmd_vel_selected` 直接接到base_driver；
- 不要在没有真实车体外廓时确认Nav2 footprint；
- 不要凭方向角编造六路超声的安装坐标、FOV和量程；
- 不要通过无限零速发布掩盖上游失联；
- 不要用纯代码测试结果声明真实运动安全链PASS。

## 11. 构建和测试方法

修改ROS2代码后执行：

```bash
cd /home/bot/working_space/internship/washbot_ros2
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to washbot_bringup
source install/setup.bash
colcon test --packages-select washbot_bringup
colcon test-result --verbose
bash -n debug.sh
git diff --check
```

纯代码阶段可以确认：

- Python和launch可以解析；
- YAML可以加载；
- 状态机测试通过；
- 话题合同和默认锁定符合预期；
- 不会意外连接真实底盘。

纯代码阶段不能确认：

- 真实停车距离和制动延迟；
- 真实碰撞监控效果；
- 雷达盲区和车体完整安全外廓；
- 轮胎打滑、地面水渍和洗车机构对运动的影响；
- 最终自主运动安全性。

以后进行真实运动验收时，必须清空场地、安排现场监管人员，并确保急停始终可触及。

## 12. 下一项实际任务：真实接入前评审

下一项代码任务应限定为：

> 冻结A至E的软件合同，准备完整车体外廓、雷达覆盖、底盘最终速度入口、watchdog、
> 停车距离和急停验收方案。未完成书面评审、台架验证和现场低速验收前，不连接
> `/cmd_vel_final`，不解除 `motion_gate` 部署锁，也不修改
> `FINAL_MOTION_CHAIN_READY=0`。

阶段E仍只证明软件链结构、启动和隔离边界正确，不能证明真实碰撞安全。后续若进入
真实低速验收，必须清空场地、安排现场监管人员，并确保急停始终可触及。
