# Washbot 产品层扩展 — 交付总结

> 对应任务书：[`washbot_product_layer_task.md`](./washbot_product_layer_task.md)  
> 日期：2026-08-25  
> 状态：第一版已实现并通过单元测试；P5 协调器延后；运动链仍锁定时建议 `plan_only:=true`

---

## 0. 一句话结论

在现有 `washbot_msgs` / `washbot_decision` 内补齐了任务生命周期、地图点位、地图元数据与统一机器人状态；五圈流程为 **建图 → 预洗 → 冲水 → 正洗 → 冲水**，导航复用 Nav2，不绕过现有安全链。

---

## 1. 修改了哪些文件

| 包 | 文件 | 变更 |
|----|------|------|
| `washbot_msgs` | `CMakeLists.txt` | 注册新 msg/srv |
| `washbot_decision` | `package.xml` | 增加 `washbot_msgs` 依赖 |
| `washbot_decision` | `CMakeLists.txt` | **恢复**；安装产品层脚本与测试 |
| `washbot_decision` | `workbay_mapping_manager.py` | SAVE_MAP 写入 map_id/hash/version；发布 `/workbay_mapping/map_metadata` |
| `washbot_bringup` | （无核心逻辑修改，仅新增 launch） | 见下节 |

---

## 2. 新增了哪些文件

### 2.1 washbot_msgs

```
msg/Waypoint.msg
msg/TaskState.msg
msg/RobotState.msg
srv/ManageWaypoint.srv
srv/GotoWaypoint.srv
srv/SetString.srv
```

### 2.2 washbot_decision

```
washbot_decision/map_metadata.py
washbot_decision/nav2_goal_client.py
washbot_decision/patrol_path.py
washbot_decision/waypoint_store.py
washbot_decision/waypoint_manager.py
washbot_decision/wash_patrol_executor.py
washbot_decision/task_state_machine.py
washbot_decision/task_manager.py
washbot_decision/robot_state_aggregator.py

scripts/nodes/waypoint_manager
scripts/nodes/wash_patrol_executor
scripts/nodes/task_manager
scripts/nodes/robot_state_aggregator

test/test_map_metadata.py
test/test_task_state_machine.py
test/test_waypoint_store.py
test/test_patrol_path.py
test/test_robot_state_fields.py

PRODUCT_LAYER.md
```

### 2.3 washbot_bringup

```
launch/washbot_product_layer.launch.py
```

### 2.4 工作区文档

```
washbot_product_layer_summary.md   # 本文档
```

---

## 3. 新增 topic / service / action

### Topic（发布）

| Topic | 类型 | 发布者 |
|-------|------|--------|
| `/task/state` | `washbot_msgs/TaskState` | task_manager |
| `/robot/state` | `washbot_msgs/RobotState` | robot_state_aggregator |
| `/wash_patrol/state` | `std_msgs/String` | wash_patrol_executor |
| `/wash_patrol/progress` | `std_msgs/Float32` | wash_patrol_executor |
| `/wash_patrol/phase` | `std_msgs/String` | wash_patrol_executor |
| `/workbay_mapping/map_metadata` | `std_msgs/String` (JSON) | workbay_mapping_manager |

### Service

| Service | 类型 | 节点 |
|---------|------|------|
| `/task/start` | `std_srvs/Trigger` | task_manager |
| `/task/pause` | `std_srvs/Trigger` | task_manager |
| `/task/resume` | `std_srvs/Trigger` | task_manager |
| `/task/cancel` | `std_srvs/Trigger` | task_manager |
| `/task/set_after_finish` | `washbot_msgs/SetString` | task_manager |
| `/task/goto_waypoint` | `washbot_msgs/GotoWaypoint` | task_manager |
| `/waypoint/manage` | `washbot_msgs/ManageWaypoint` | waypoint_manager |
| `/waypoint/goto` | `washbot_msgs/GotoWaypoint` | waypoint_manager |
| `/wash_patrol/start` | `washbot_msgs/SetString` | wash_patrol_executor |
| `/wash_patrol/abort` | `std_srvs/Trigger` | wash_patrol_executor |

### Action（客户端，复用现有 Nav2）

| Action | 使用方 |
|--------|--------|
| `/navigate_to_pose` | waypoint_manager、wash_patrol_executor（及既有 workbay_mapping_manager） |
| `/compute_path_to_pose` | 同上（两阶段：先规划再导航） |

产品层 **不新增** Action server，也 **不发布** `/cmd_vel`。

---

## 4. TaskState 状态机完整定义

```
IDLE
  ↓ start (admission=true)
PREPARING
  ↓
NAVIGATING_TO_START   （可选，默认 skip）
  ↓
MAPPING          第1圈 建图      → workbay_mapping_manager
  ↓
PRE_WASH         第2圈 预洗      → wash_patrol_executor
  ↓
RINSE_1          第3圈 冲水      → wash_patrol_executor
  ↓
MAIN_WASH        第4圈 正洗      → wash_patrol_executor
  ↓
RINSE_2          第5圈 冲水      → wash_patrol_executor
  ↓
NAVIGATING_HOME  after_finish=HOME
  ↓
COMPLETED

任意可暂停态 → PAUSED → resume 回到原圈次
异常 → FAILED
取消 → IDLE（error=cancelled）
```

进度公式：

```text
progress = ((lap_index - 1) + lap_progress) / 5
```

---

## 5. 每个 TaskState enum 的数值

| 常量 | 数值 | 圈次 |
|------|------|------|
| `IDLE` | 0 | — |
| `PREPARING` | 1 | — |
| `NAVIGATING_TO_START` | 2 | — |
| `MAPPING` | 10 | 1 |
| `PRE_WASH` | 11 | 2 |
| `RINSE_1` | 12 | 3 |
| `MAIN_WASH` | 13 | 4 |
| `RINSE_2` | 14 | 5 |
| `PAUSED` | 20 | — |
| `NAVIGATING_HOME` | 30 | — |
| `COMPLETED` | 40 | — |
| `FAILED` | 50 | — |

定义位置：`washbot_msgs/msg/TaskState.msg`，代码侧对齐：`task_state_machine.py`。

---

## 6. Waypoint 持久化格式与路径

**路径：** `{data_dir}/{map_id}.yaml`  
**默认 data_dir：** `/home/sunrise/washbot_data/waypoints`

**格式示例：**

```yaml
map_id: washbay_001
map_hash: e712ac...
map_version: 1
waypoints:
  HOME:
    x: 1.213
    y: -0.823
    yaw: 1.570
  WASH_START:
    x: 2.000
    y: 0.000
    yaw: 0.000
  A:
    x: 3.120
    y: 1.240
    yaw: 0.000
```

实现：`waypoint_store.py` + `waypoint_manager.py`。

---

## 7. map_id 生成规则

- 第一版：`map_id = map_name`（经安全字符校验）
- 合法字符：`^[A-Za-z0-9][A-Za-z0-9_.-]*$`
- `map_id` **不是** ROS `frame_id`；坐标系仍为 `map`

实现：`map_metadata.generate_map_id()`。

---

## 8. map_hash 计算范围与算法

```text
map_hash = SHA256(
    hex(SHA256(map.yaml 内容)) + "\n" + hex(SHA256(occupancy image 内容))
)
```

- 参与文件：地图 YAML + 对应 occupancy 图（`.pgm` / `.png`）
- **不使用**：mtime、随机 UUID、时间戳

实现：`map_metadata.compute_map_hash()`。

---

## 9. map_version 更新规则

| 场景 | 结果 |
|------|------|
| 新 `map_id` | `map_version = 1` |
| 同一 `map_id` 再次 SAVE_MAP | `map_version = 旧值 + 1` |

---

## 10. 地图 metadata 保存路径与格式

- 写入既有：`{output_directory}/{map_name}_workbay_geometry.yaml`
- 在原有 geometry 字段基础上增加：

```yaml
map_id: washbay_001
map_hash: <sha256>
map_version: 1
recommended_home_pose: [x, y, yaw]
# ... 既有 geometry / validation / saved_files ...
```

- 同时 latched 发布：`/workbay_mapping/map_metadata`（JSON）

---

## 11. Waypoint 与地图的绑定方式

保存点位时记录：

```text
map_id + map_hash + map_version
```

当前地图身份来自 `/workbay_mapping/map_metadata`（或已加载的 store）。

---

## 12. 地图不匹配时的处理策略

| 条件 | 行为 | 错误码 |
|------|------|--------|
| `map_id` 不一致 | 拒绝导航 / 拒绝加载 | `WAYPOINT_MAP_MISMATCH` |
| `map_id` 相同但 `map_hash` 不同 | 第一版默认拒绝 | `WAYPOINT_MAP_MISMATCH` |

禁止静默使用旧 waypoint。

---

## 13. recommended_home_pose 与 HOME 的关系

| 概念 | 含义 | 归属 |
|------|------|------|
| `recommended_home_pose` | 建图模块算出的推荐位姿 | `workbay_mapping_manager` / geometry YAML |
| `HOME` | 用户确认后正式持久化的产品点位 | `waypoint_manager` |

两者 **不混为一个变量**。推荐流：geometry 推荐 → 用户确认/保存 → `HOME` waypoint。

---

## 14. RobotState 每个字段对应的真实数据源

| 字段 | 数据源 | 说明 |
|------|--------|------|
| `task` | `/task/state` | 直接转发 |
| `motion_allowed` | `/motion_gate/allow_motion` | **只转发**，不重算 |
| `communication_ready` | `/base/link_state` | `transport_connected && session_ready` |
| `localized` | `/localization_health` | 见 §15 临时策略 |
| `battery_voltage` | `/base/state`.battery_mv / 1000 | 带 validity |
| `safety_state` | `/base/state`.safety_state | 带 validity |
| `fault_flags` | `/base/state`.status_flags | 带 validity |
| `navigation_state` | mapping/patrol/task 阶段字符串 | 可读汇总 |

无样本前：`battery_voltage_validity` 等为 `VALIDITY_UNAVAILABLE=0`，禁止伪造正常值。

---

## 15. 哪些 RobotState 字段当前仍使用临时判定

| 字段 | 临时策略 | 后续替换 |
|------|----------|----------|
| `localized` | 直接镜像 `/localization_health` Bool | 正式 localization health 接口 |

代码与交付说明中已标注 **TEMPORARY**。

---

## 16. task_manager 与 protocol5_task_coordinator 的接口关系

| 项 | 现状 |
|----|------|
| `protocol5_task_coordinator.py` | **仓库中不存在，本版延后** |
| 第一版准入 | 订阅 `/motion_gate/allow_motion` + `/motion_gate/reason` |
| 约定 | `admission=false` 时不得进入实际五圈执行，并返回明确 reason |
| 后续迁移 | 改为消费 `/protocol5/task_admission/allowed|reason`，**不在 task_manager 内重写 IMU/通信/gate 判断** |

---

## 17. waypoint_manager 与 Nav2 的接口关系

```text
waypoint_manager / wash_patrol_executor
        ↓
nav2_goal_client
        ↓
ComputePathToPose  （可选路径安全校验）
        ↓
NavigateToPose
```

- **禁止** 自己规划路径后直接发 `/cmd_vel`
- **禁止** 绕过 Nav2 / motion_gate / 现有 cmd_vel 安全链

---

## 18. robot_state_aggregator 与安全链之间的边界

aggregator **可以**：

- 汇总并规范化状态给 App（`/robot/state`）

aggregator **不可以**：

- 发布 stop / `cmd_vel`
- 主动 cancel Nav2
- 修改 task admission
- 重新实现 motion_gate / 通信健康 / P5 准入

真正运动限制仍由：`motion_gate` + 既有底盘安全链（以及未来的 P5 coordinator）负责。

---

## 19. 自动化测试结果

执行环境：`colcon test --packages-select washbot_decision`（2026-08-25）

| 测试 | 结果 |
|------|------|
| `test_map_metadata` | 5 passed |
| `test_task_state_machine` | 5 passed |
| `test_waypoint_store` | 4 passed |
| `test_patrol_path` | 2 passed |
| `test_robot_state_fields` | 3 passed |
| 既有 `test_workbay_*` / polygon_planner 等 | 同次运行一并通过 |

覆盖点：五圈顺序、admission 拒绝、pause/resume/cancel、map_hash 稳定性、waypoint 持久化与 mismatch、RobotState validity 常量。

---

## 20. 实机 / 仿真测试结果

| 项 | 结果 |
|----|------|
| 消息包编译 | 通过 |
| decision / bringup 编译 | 通过 |
| 产品层节点安装 | 通过（`task_manager` 等已进入 install） |
| 全链路实机洗车 | **未做**（运动链仍锁定） |
| Nav2 真机巡航 | **未做**（需解锁 `FINAL_MOTION_CHAIN_READY` / launch 硬锁） |

接口级验证建议：

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch washbot_bringup washbot_product_layer.launch.py plan_only:=true
```

`plan_only:=true` 时巡航执行器可走接口完成路径（不调 Nav2 运动）。

---

## 21. 当前仍未完成或必须实车验证的项目

1. **`protocol5_task_coordinator`**：尚未实现；准入暂用 motion_gate  
2. **运动链解锁**：`FINAL_MOTION_CHAIN_READY` 与 workbay launch 硬锁仍阻止实机自主运动  
3. **第 2–5 圈喷淋/清洗工艺**：当前仅矩形 Nav2 巡航占位，未接真实清洗执行器  
4. **HOME 到达确认**：第一版在 home goto **dispatch 成功**后即标 COMPLETED，需实车改为等待 Nav2 真正到达  
5. **`localized` 正式源**：临时用 `/localization_health`  
6. **从 recommended_home 一键写入 HOME**：流程已区分概念，App/服务编排可再补一键确认  
7. **C++ planner / dock FSM 源码完整性**：不在本产品层范围；CMakeLists 已按现有源文件可选编译  

---

## 架构总览

```text
App
 ├─ task_manager ──► motion_gate(admission)
 │       ├─ workbay_mapping_manager   (lap1 MAPPING)
 │       ├─ wash_patrol_executor      (lap2-5)
 │       └─ waypoint_manager → Nav2
 └─ /robot/state ◄── robot_state_aggregator ◄── 各真实状态源

地图 SAVE
 └─ workbay_mapping_manager
       ├─ map_id / map_hash / map_version
       └─ recommended_home_pose
             └─（用户确认）→ waypoint_manager → HOME / A / B ...
```

---

## 快速验收命令

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 编译（如需）
colcon build --packages-select washbot_msgs washbot_decision washbot_bringup --symlink-install

# 单元测试
colcon test --packages-select washbot_decision
colcon test-result --all | grep -E 'map_metadata|task_state|waypoint_store|patrol|robot_state'

# 启动产品层（接口验证）
ros2 launch washbot_bringup washbot_product_layer.launch.py plan_only:=true

# 示例：启动任务（需 motion_gate allow=true）
ros2 service call /task/start std_srvs/srv/Trigger
ros2 topic echo /task/state --once
ros2 topic echo /robot/state --once
```

---

## 相关文档

- 任务规格：[`washbot_product_layer_task.md`](./washbot_product_layer_task.md)
- 包内英文交付笔记：[`src/washbot_decision/PRODUCT_LAYER.md`](./src/washbot_decision/PRODUCT_LAYER.md)
