# Washbot 产品层扩展任务：Task / Waypoint / RobotState / Map Metadata

## 一、任务目标

本次开发在现有 `washbot_msgs` 与 `washbot_decision` 基础上继续扩展，不新建重复包。

目标是补齐 App / 产品层所需的：

1. 任务生命周期管理
2. 地图点位管理
3. 地图元数据管理
4. 机器人统一状态汇总

总体原则：

- 消息继续统一放在 `washbot_msgs`
- 产品决策与任务逻辑继续放在 `washbot_decision`
- 不新建 `washbot_task_manager`
- 不新建 `map_manager`
- 不新建新的消息包
- 已有 Protocol 5 安全准入逻辑必须复用，不允许重复实现
- 已有 Nav2、TF、Pose、地图管理能力优先复用
- 新增模块不得绕过现有运动安全链直接控制底盘

---

# 二、扩展 `washbot_msgs`

现有 `washbot_msgs` 已有：

```text
BaseState.msg
BaseLinkState.msg
BaseMaintenanceStatus.msg
MotionCommand.msg
MotionInhibit.msg
UltrasonicState.msg
...
```

本次第一版新增：

```text
Waypoint.msg
TaskState.msg
RobotState.msg
```

暂时不创建新的消息包。

---

## 2.1 `Waypoint.msg`

建议至少包含：

```text
string id
string name

string map_id

geometry_msgs/Pose pose

bool valid
```

用于表示产品层固定点位，例如：

```text
HOME
WASH_START
A
B
C
D
...
```

Waypoint 必须属于某一张明确地图。

---

## 2.2 `TaskState.msg`

建议至少包含：

```text
uint8 state
string task_type

float32 progress

uint8 lap_index
uint8 lap_total

string stage
string target_waypoint

string error
```

第一版任务状态至少覆盖：

```text
# 任务生命周期
IDLE
PREPARING
NAVIGATING_TO_START

# 洗车五圈（第 1 圈建图 + 后 4 圈清洗）
MAPPING          # 第 1 圈：建图
PRE_WASH         # 第 2 圈：预洗
RINSE_1          # 第 3 圈：冲水
MAIN_WASH        # 第 4 圈：正洗
RINSE_2          # 第 5 圈：冲水

PAUSED
NAVIGATING_HOME
COMPLETED
FAILED
```

五圈与 `lap_index` 对应关系：

```text
lap_index = 1  →  MAPPING   （建图）
lap_index = 2  →  PRE_WASH  （预洗）
lap_index = 3  →  RINSE_1   （冲水）
lap_index = 4  →  MAIN_WASH （正洗）
lap_index = 5  →  RINSE_2   （冲水）
```

`lap_total` 第一版固定为 `5`。`stage` 用于 App 展示当前阶段中文名或更细粒度子步骤（例如圈内进度）。

建议 enum 数值（统一定义，禁止散落 magic number）：

```text
IDLE                 = 0
PREPARING            = 1
NAVIGATING_TO_START  = 2

MAPPING              = 10
PRE_WASH             = 11
RINSE_1              = 12
MAIN_WASH            = 13
RINSE_2              = 14

PAUSED               = 20
NAVIGATING_HOME      = 30
COMPLETED            = 40
FAILED               = 50
```

`progress` 建议按圈次与圈内进度综合计算，例如：

```text
progress = ((lap_index - 1) + lap_progress) / lap_total
```

其中 `lap_progress` 为当前圈内完成比例 `[0.0, 1.0]`。

---

## 2.3 `RobotState.msg`

用于向 App / UI / 上层统一提供机器人整体状态。

第一版建议包含：

```text
TaskState task

bool communication_ready
bool motion_allowed
bool localized

float32 battery_voltage

uint8 safety_state
uint32 fault_flags

string navigation_state
```

注意：

`RobotState` 只是状态汇总消息，不负责重新判断底层安全状态。

如果某个字段当前没有可靠数据源，应明确表达 `UNKNOWN / UNAVAILABLE / INVALID`，或者增加 validity 机制，禁止为了“字段有值”而伪造正常状态。

---

# 三、继续使用现有 `protocol5_task_coordinator.py`

现有文件：

```text
washbot_decision/washbot_decision/protocol5_task_coordinator.py
```

该模块已经存在，本次禁止重写、复制或另起一套同类判断。

它负责回答：

> 当前硬件和安全状态是否允许进入任务？

例如综合：

```text
communication ready?
IMU ready?
camera ready?
mode correct?
motion gate allowed?
...
```

现有输出：

```text
/protocol5/task_admission/allowed
/protocol5/task_admission/reason
```

因此该模块职责明确为：

> Protocol 5 / 硬件安全准入层。

后续 `task_manager` 直接消费 admission 结果，不得自己重新判断：

```text
IMU
通信
camera ready
mode
motion gate
...
```

---

# 四、新增 `task_manager.py`

路径：

```text
washbot_decision/washbot_decision/task_manager.py
```

职责：

> 管理“用户要求机器人执行什么任务”，维护任务生命周期和产品层状态机。

它不是安全控制节点。

第一版至少支持：

```text
start_task()

pause_task()

resume_task()

cancel_task()

goto_waypoint()

set_after_finish_action()
```

---

## 4.1 第一版任务状态机

完整洗车任务共 **5 圈**：第 1 圈建图，后 4 圈分别为预洗、冲水、正洗、冲水。

至少考虑：

```text
IDLE
 ↓
PREPARING
 ↓
NAVIGATING_TO_START
 ↓
MAPPING          （第 1 圈：建图）
 ↓
PRE_WASH         （第 2 圈：预洗）
 ↓
RINSE_1          （第 3 圈：冲水）
 ↓
MAIN_WASH        （第 4 圈：正洗）
 ↓
RINSE_2          （第 5 圈：冲水）
 ↓
NAVIGATING_HOME
 ↓
COMPLETED
```

各圈必须 **顺序执行**，不允许跳过某一圈直接进入下一圈（除非任务被取消或失败）。

每圈进入前，`task_manager` 应更新：

```text
state      → 当前圈对应 enum
lap_index  → 1 ~ 5
stage      → 可读阶段名（如 "建图" / "预洗" / "冲水" / "正洗"）
progress   → 综合进度
```

暂停：

```text
MAPPING / PRE_WASH / RINSE_1 / MAIN_WASH / RINSE_2 / NAVIGATING...
        ↓
      PAUSED
        ↓
      resume（恢复到暂停前的圈次与 state）
```

异常：

```text
FAILED
```

取消后应进入明确、可预测的结束状态，不允许状态机卡在中间态。

---

## 4.1.1 五圈清洗阶段说明

| 圈次 | `lap_index` | `state` enum | 阶段名 | 说明 |
|------|-------------|--------------|--------|------|
| 第 1 圈 | 1 | `MAPPING` | 建图 | 沿洗车区域绕行建图，生成/更新地图 |
| 第 2 圈 | 2 | `PRE_WASH` | 预洗 | 预洗喷淋与绕行 |
| 第 3 圈 | 3 | `RINSE_1` | 冲水 | 第一次冲水 |
| 第 4 圈 | 4 | `MAIN_WASH` | 正洗 | 主洗 |
| 第 5 圈 | 5 | `RINSE_2` | 冲水 | 第二次冲水 |

圈次完成判定由 `task_manager` 与现有巡逻/建图节点协作：

```text
圈内节点报告本圈完成
        ↓
task_manager 校验当前 lap_index
        ↓
切换至下一圈 state，或进入 NAVIGATING_HOME
```

若某圈执行失败，应进入 `FAILED` 并记录 `error` 与失败时的 `lap_index` / `stage`。

---

## 4.2 典型任务流程

```text
App 请求 start wash
        ↓
task_manager
        ↓
PREPARING
        ↓
读取 protocol5_task_coordinator admission
        ↓
allowed == true
        ↓
NAVIGATING_TO_START（如需先到达 WASH_START）
        ↓
┌─────────────────────────────────────────┐
│  第 1 圈  MAPPING    建图               │
│  第 2 圈  PRE_WASH   预洗               │
│  第 3 圈  RINSE_1    冲水               │
│  第 4 圈  MAIN_WASH  正洗               │
│  第 5 圈  RINSE_2    冲水               │
└─────────────────────────────────────────┘
        ↓
五圈全部完成
        ↓
after_finish == HOME
        ↓
调用 waypoint_manager / Nav2
        ↓
NAVIGATING_HOME
        ↓
到达 HOME
        ↓
COMPLETED
```

每圈内部的具体运动/喷淋/传感器逻辑由现有决策节点（如 `rect_patrol_node`、建图模块）执行；`task_manager` 负责 **圈次切换与产品层状态维护**，不重复实现圈内运动算法。

如果：

```text
allowed == false
```

则禁止进入实际任务执行阶段，并返回明确的：

```text
reason
```

---

## 4.3 明确禁止

`task_manager` 不得：

```text
重新判断 IMU 是否正常
重新判断通信是否正常
重新判断 motion gate
重新实现 P5 task admission
直接发布 cmd_vel 绕过现有安全链
```

它负责的是：

> 用户任务状态机。

不是：

> 底层安全判断。

---

# 五、新增 `waypoint_manager.py`

路径：

```text
washbot_decision/washbot_decision/waypoint_manager.py
```

职责：

> 管理用户定义的固定地图点位。

第一版至少支持：

```text
保存当前点
读取指定点
覆盖指定点
删除指定点
列出全部点
导航到指定点
```

例如：

```text
HOME
WASH_START
A
B
C
D
```

---

## 5.1 保存当前点

例如：

```text
save_current("HOME")
        ↓
确认 localization 有效
        ↓
查询 TF：

map → base_link
        ↓
获得当前 Pose
        ↓
读取当前地图 metadata
        ↓
绑定 map_id / map_hash / map_version
        ↓
持久化保存
```

第一版可使用：

```text
YAML
```

如果项目已有成熟 SQLite 基础设施，也可以复用 SQLite。

不要为了第一版额外引入复杂数据库系统。

---

## 5.2 保存失败条件

至少考虑：

- 当前没有有效 localization
- `map -> base_link` TF 不可用
- 当前没有有效地图
- 地图 metadata 不完整
- 点位名非法
- 重名点位且调用方未允许覆盖

重名点位必须定义明确策略：

```text
覆盖
或
拒绝
```

禁止静默产生不可预测结果。

---

# 六、Waypoint 必须与地图一起管理

Waypoint 不能脱离地图单独保存。

例如：

```text
HOME = (1.213, -0.823, 1.570)
```

只有在一张确定的地图坐标系中才有意义。

如果重新建图导致：

```text
地图原点改变
地图朝向改变
环境改变
地图内容改变
```

旧 waypoint 即使数值合法，也可能已经失效。

因此第一版要求：

> Waypoint 必须绑定 `map_id` 和 `map_hash`，并记录 `map_version`。

推荐持久化结构：

```yaml
map_id: washbay_001
map_hash: e712ac...
map_version: 1

recommended_home:
  x: 1.213
  y: -0.823
  yaw: 1.570

waypoints:
  HOME:
    x: 1.213
    y: -0.823
    yaw: 1.570

  A:
    x: 3.120
    y: 1.240
    yaw: 0.000
```

---

# 七、扩展现有 `workbay_mapping_manager.py`

现有文件：

```text
washbot_decision/washbot_decision/workbay_mapping_manager.py
```

不要创建新的：

```text
map_manager
map_metadata_manager
map_database
```

等重复模块。

直接在现有 `workbay_mapping_manager.py` 中补齐地图元数据能力。

至少维护：

```text
当前 map_id
当前 map_hash
当前 map_version
recommended_home_pose
```

保存地图时，同时生成并持久化这些 metadata。

---

## 7.1 `map_id`

`map_id` 表示逻辑地图身份。

例如：

```text
washbay_001
washbay_002
factory_test_area
```

注意：

`map_id` 不是 ROS `frame_id`。

ROS 坐标系仍然使用：

```text
map
```

`map_id` 只是产品层用于区分：

> 当前加载的是哪一张地图。

---

## 7.2 `map_hash`

`map_hash` 用于确认：

> 当前地图文件内容是否仍然是保存 waypoint 时对应的地图版本。

建议根据地图核心文件内容计算稳定 hash。

例如基于：

```text
map YAML
+
对应 occupancy image / map data
```

计算：

```text
SHA-256
```

不应使用以下内容冒充内容 hash：

```text
文件修改时间
随机 UUID
当前时间戳
```

---

## 7.3 `map_version`

用于记录同一个逻辑地图的版本。

例如：

```text
map_id: washbay_001
map_version: 1
```

正式重新建图或更新后：

```text
map_id: washbay_001
map_version: 2
```

第一版不需要开发复杂地图版本管理系统，只需要：

```text
能记录
能读取
更新规则明确
```

---

## 7.4 `recommended_home_pose`

现有 `workbay_mapping_manager` 已有：

```text
recommended_home_pose
```

因此不要重新实现第二套 HOME 推算算法。

推荐关系：

```text
workbay_mapping_manager
        ↓
recommended_home_pose
        ↓
用户确认 / 系统保存
        ↓
waypoint_manager
        ↓
HOME
```

即：

> `recommended_home_pose` 是地图模块计算出的推荐位置。

而：

> `HOME` 是 waypoint 系统正式持久化后的产品点位。

两者不要混为一个变量。

---

# 八、Waypoint 使用前必须校验地图

执行：

```text
goto("HOME")
```

之前至少检查：

```text
当前 map_id
==
waypoint 所属 map_id
```

并进一步校验：

```text
当前 map_hash
==
waypoint 保存时 map_hash
```

处理规则：

### `map_id` 不一致

```text
拒绝导航
```

### `map_id` 相同，但 `map_hash` 不一致

第一版默认：

```text
拒绝直接使用旧 waypoint
```

并返回明确错误，例如：

```text
WAYPOINT_MAP_MISMATCH
```

原因：

> 同名地图已经发生变化，旧 Pose 的空间意义无法保证。

禁止为了“还能跑”而静默使用旧 waypoint。

---

# 九、导航必须复用现有 Nav2 能力

现有：

```text
workbay_mapping_manager.py
```

已经使用：

```text
PoseStamped
TF
NavigateToPose
mapping_start_pose
recommended_home_pose
```

因此 `waypoint_manager` 不得重新开发路径规划和运动控制算法。

正确关系：

```text
waypoint_manager
      ↓
读取保存的 Pose
      ↓
生成 PoseStamped
      ↓
调用 Nav2 NavigateToPose
```

禁止：

```text
waypoint_manager
      ↓
自己规划路径
      ↓
自己发布 cmd_vel
```

尤其禁止绕过：

```text
Nav2
arbiter
collision monitor
motion gate
现有 cmd_vel 安全链
```

---

# 十、新增 `robot_state_aggregator.py`

路径：

```text
washbot_decision/washbot_decision/robot_state_aggregator.py
```

职责：

> 把系统中已经存在的真实状态转换、规范化并汇总成 App 容易消费的统一机器人状态。

它不是安全控制节点。

---

## 10.1 输入状态

第一版至少考虑订阅：

```text
/base/state
/base/link_state
/base/system_state

/protocol5/task_admission/allowed
/protocol5/task_admission/reason

task_manager 状态

Nav2 状态

localization 状态
```

具体 topic 名称以当前项目实际接口为准。

不要为了匹配本文而重复发布已有状态。

---

## 10.2 输出

统一输出：

```text
/robot/state
```

类型：

```text
washbot_msgs/RobotState
```

供：

```text
App
UI
日志
远程监控
上层产品逻辑
```

直接消费。

---

# 十一、`robot_state_aggregator` 不做安全决策

这是明确架构边界。

例如收到：

```text
/base/link_state:

imu_available = false
```

aggregator 可以转换成 App 可理解的状态：

```text
IMU = ERROR
```

并通过：

```text
/robot/state
```

输出。

但是它不能因此：

```text
发布 stop
禁止 cmd_vel
主动 cancel Nav2
修改 task admission
改变底盘状态
重新做一套安全决策
```

真正负责运动安全限制的仍然是：

```text
protocol5_task_coordinator
+
motion_gate
+
现有底盘安全链
```

---

## 11.1 `motion_allowed`

如果 `RobotState.msg` 中存在：

```text
bool motion_allowed
```

aggregator 必须读取系统中真实的安全状态源。

禁止自己重新实现：

```python
motion_allowed = imu_ok and communication_ok and ...
```

否则就会产生第二套安全判断。

正确关系：

```text
motion_gate / 已有安全输出
        ↓
motion_allowed
        ↓
robot_state_aggregator
        ↓
RobotState.motion_allowed
```

aggregator 只负责转发或规范化。

---

## 11.2 `communication_ready`

同样不得在 aggregator 中根据：

```text
消息多久没收到
seq 是否连续
boot_id
session_id
```

重新实现一套通信健康算法。

应该消费已有：

```text
Protocol 5
/base/link_state
```

等正式状态源。

---

## 11.3 `localized`

禁止仅根据：

```text
map → base_link TF 存在
```

就直接判定：

```text
localized = true
```

因为历史 TF、错误 TF、初始化过程都可能导致误判。

优先使用现有定位系统提供的可靠 localization health。

如果项目当前确实没有正式状态源，可以第一版使用明确的临时判定规则，但必须：

```text
写入代码注释
写入 README / 交接说明
明确标记为临时策略
```

未来有正式定位状态后替换。

---

## 11.4 未知状态

如果当前系统没有可靠来源提供：

```text
battery_voltage
navigation_state
localization health
某个 sensor health
```

禁止为了让 App 看起来“完整”而填：

```text
0
true
OK
IDLE
```

应明确表达：

```text
UNKNOWN
UNAVAILABLE
INVALID
```

或提供相应 validity 字段。

---

# 十二、推荐最终目录结构

完成后目录应接近：

```text
washbot_decision/
└── washbot_decision/
    ├── center_scan_odom_node.py
    ├── rect_patrol_node.py
    ├── workbay_geometry.py
    ├── workbay_mapping_manager.py
    ├── protocol5_task_coordinator.py
    ├── task_manager.py
    ├── waypoint_manager.py
    └── robot_state_aggregator.py
```

`washbot_msgs/msg/`：

```text
现有消息...
Waypoint.msg
TaskState.msg
RobotState.msg
```

---

# 十三、最终架构关系

```text
                         App / UI
                            │
               ┌────────────┴────────────┐
               │                         │
               ↓                         ↑
         task_manager              /robot/state
               │                         ↑
               │                robot_state_aggregator
               │                         ↑
        ┌──────┴──────┐          各真实状态源
        │             │
        ↓             ↓
P5 task admission   waypoint_manager
        │             │
        │             ↓
        │            Nav2
        │
        ↓
   任务安全准入
```

地图与 waypoint：

```text
workbay_mapping_manager
        │
        ├── map_id
        ├── map_hash
        ├── map_version
        └── recommended_home_pose
                    │
                    ↓
             waypoint_manager
                    │
                    ├── HOME
                    ├── WASH_START
                    ├── A
                    ├── B
                    └── ...
```

---

# 十四、职责边界

必须保持以下职责清晰：

```text
workbay_mapping_manager
= 地图保存、加载及地图元数据

waypoint_manager
= 地图上的产品点位

task_manager
= 用户任务生命周期

protocol5_task_coordinator
= Protocol 5 / 硬件任务准入

motion_gate
= 最终运动安全限制

robot_state_aggregator
= 状态汇总和 App 展示

Nav2
= 导航规划与执行
```

---

# 十五、明确禁止的设计

禁止：

```text
新建重复的 task_manager package

新建重复消息 package

新建 map_manager / map_metadata_manager

复制 protocol5_task_coordinator 功能

task_manager 重写 IMU / 通信 / motion gate 判断

waypoint_manager 重写路径规划

waypoint_manager 直接发布 cmd_vel

robot_state_aggregator 重新实现安全逻辑

robot_state_aggregator 重新实现通信健康判断

robot_state_aggregator 主动控制底盘

绕过现有 Nav2 / collision monitor / motion_gate / cmd_vel 安全链
```

---

# 十六、验收要求

## 16.1 编译与回归

- [ ] 全工作区编译通过
- [ ] 现有包无明显回归
- [ ] 现有 Protocol 5 安全链不被破坏
- [ ] 新增消息能够正常生成和导入

---

## 16.2 `washbot_msgs`

- [ ] `Waypoint.msg` 正常生成
- [ ] `TaskState.msg` 正常生成
- [ ] `RobotState.msg` 正常生成
- [ ] TaskState enum 有统一定义
- [ ] 不存在散落的 magic number

---

## 16.3 Task Manager

- [ ] `start_task()` 正常
- [ ] `pause_task()` 正常
- [ ] `resume_task()` 正常
- [ ] `cancel_task()` 正常
- [ ] `goto_waypoint()` 正常
- [ ] `set_after_finish_action()` 正常
- [ ] admission=false 时不得进入实际任务
- [ ] admission=false 时能返回明确原因
- [ ] admission 恢复后任务可正常启动
- [ ] 五圈顺序执行：MAPPING → PRE_WASH → RINSE_1 → MAIN_WASH → RINSE_2
- [ ] 每圈切换时 `lap_index`、`state`、`stage`、`progress` 正确更新
- [ ] 暂停/恢复后停留在正确的圈次与 state
- [ ] 完成后可执行 `after_finish = HOME`
- [ ] 异常路径可以进入明确 `FAILED` 状态
- [ ] cancel 后状态机不会卡死

---

## 16.4 Waypoint

- [ ] 可以保存当前机器人位置为 `HOME`
- [ ] 可以保存 `A/B/C/...`
- [ ] 可以查询 waypoint
- [ ] 可以列出 waypoint
- [ ] 可以删除 waypoint
- [ ] 可以覆盖 waypoint
- [ ] 重名处理规则明确
- [ ] 节点重启后 waypoint 仍存在
- [ ] 无定位时禁止保存
- [ ] TF 不可用时禁止保存
- [ ] 无有效地图时禁止保存
- [ ] 能够调用 Nav2 导航到 waypoint
- [ ] 不直接发布底盘速度

---

## 16.5 地图 Metadata

- [ ] 保存地图时生成并持久化 `map_id`
- [ ] 保存地图时生成并持久化 `map_hash`
- [ ] 能够记录 `map_version`
- [ ] `map_hash` 基于稳定地图内容计算
- [ ] `recommended_home_pose` 与当前地图 metadata 关联
- [ ] waypoint 保存时记录所属地图身份
- [ ] waypoint 与当前 `map_id` 不一致时禁止导航
- [ ] `map_id` 相同但 `map_hash` 不同时默认禁止使用旧 waypoint
- [ ] 地图 mismatch 返回明确错误
- [ ] 节点重启并重新加载同一地图后，原 waypoint 仍可正常使用

---

## 16.6 Robot State Aggregator

- [ ] 持续输出 `/robot/state`
- [ ] 类型为 `washbot_msgs/RobotState`
- [ ] 数据可追溯到真实输入状态源
- [ ] task 状态能正确反映
- [ ] communication 状态能正确反映
- [ ] motion_allowed 能正确反映
- [ ] localization 状态能正确反映
- [ ] Nav2 状态能正确反映
- [ ] IMU 等设备异常时 App 能看到真实异常
- [ ] 不重新实现 P5 admission
- [ ] 不重新实现 motion gate
- [ ] 不重新实现通信健康判断
- [ ] 不主动发布底盘运动控制指令
- [ ] 缺少数据源的字段不得伪造正常状态

---

## 16.7 自动化测试

至少为以下内容补基础测试：

- [ ] TaskState 状态转换（含五圈顺序：MAPPING → PRE_WASH → RINSE_1 → MAIN_WASH → RINSE_2）
- [ ] 每圈 `lap_index` / `progress` 更新
- [ ] admission=false 拒绝任务
- [ ] pause / resume（含圈内暂停恢复）
- [ ] cancel
- [ ] waypoint 保存 / 读取 / 删除 / 覆盖
- [ ] waypoint 持久化
- [ ] map_id mismatch
- [ ] map_hash mismatch
- [ ] TF 不存在
- [ ] localization 无效
- [ ] RobotState 字段映射
- [ ] UNKNOWN / UNAVAILABLE 状态处理

---

# 十七、最终交付说明

提交时必须说明：

```text
1. 修改了哪些文件

2. 新增了哪些文件

3. 新增了哪些 topic / service / action

4. TaskState 状态机完整定义

5. 每个 TaskState enum 的数值

6. waypoint 的持久化格式与文件路径

7. map_id 的生成规则

8. map_hash 的计算范围和算法

9. map_version 的更新规则

10. 地图 metadata 的保存路径和格式

11. waypoint 与地图的绑定方式

12. 地图不匹配时的处理策略

13. recommended_home_pose 与 HOME 的关系

14. RobotState 每个字段对应的真实数据源

15. 哪些 RobotState 字段当前仍使用临时判定

16. task_manager 与 protocol5_task_coordinator 的接口关系

17. waypoint_manager 与 Nav2 的接口关系

18. robot_state_aggregator 与安全链之间的边界

19. 自动化测试结果

20. 实机 / 仿真测试结果

21. 当前仍未完成或必须实车验证的项目
```

---

# 十八、最终目标

最终希望形成清晰的产品层数据闭环：

```text
App
 ↓
task_manager
 ↓
P5 task admission
 ↓
任务执行 / Nav2
 ↓
机器人真实状态
 ↓
robot_state_aggregator
 ↓
/robot/state
 ↓
App
```

同时：

```text
地图保存
 ↓
workbay_mapping_manager
 ↓
map_id / map_hash / map_version
 ↓
waypoint_manager
 ↓
HOME / WASH_START / A / B ...
 ↓
Nav2
```

整个实现必须遵循：

> 上层负责任务意图，下层负责安全约束；状态汇总只反映事实，不重新决策；点位属于地图，导航复用 Nav2，不绕过现有安全链。
