# 交接：语义拍照点云 + 轮定位第二圈停点 + 第一圈侧向激光绕圈

- **日期**: 2026-08-26
- **范围**:
  - `washbot_sight`：语义 capture / 累积点云 / 轮定位
  - `washbot_decision`：第一圈贴车绕圈、建图后 localize、PRE_WASH 轮前停点
  - `washbot_bringup`：C1 雷达 180° 裁剪（`scan_fov_stitch`）
- **坐标系**: 语义与轮停点全部 map 系（与 RTAB 云图对齐）

---

## 1. 我们聊过什么（需求演进）

### 1.1 语义点云（不是给 RTAB 云贴 tag）

最初诉求是「RTAB 建图时在特定位置拍照，给点加 tag」。澄清后目标是：

- 对**同一帧 RGB**做分割，按与 RTAB 相同的像素反投影逻辑生成 map 系点云；
- 每个点形如 `(x, y, z, rgb, tag)`；
- **不是**事后给 `/rtabmap/cloud_map` 贴标签。

生产默认模型：`best0.onnx`（SegFormer-B2 merged8，8 类，CPU ORT，单帧约十几秒）。

| ID | 标签 |
|----|------|
| 0 | background |
| 1 | foreground |
| 2 | plate |
| 3 | **wheel** |
| 4–7 | front/back/side_window, door |

### 1.2 拍照时机与排队融合

进一步约定：

- **何时拍**：只由人工/上层调用服务决定，不依赖 RTAB 自动触发；
- **忙时入队**：上一帧还在分割时，新 capture FIFO 排队，算完再处理；
- **算完融合**：体素多数票并入累积点云再发布，而不是只发当前单帧。

### 1.3 轮定位作为第二圈停止点

第一圈完整建图（多次语义 capture）后：

- 将 `tag=wheel` 点投影到地面，得到轮区簇；
- 结合车体先验估 4 轮，外推轮前停点；
- **第二圈 PRE_WASH** 依次导航到这些停点，使车停在轮子前面。

讨论后锁定方案：

- 高度带过滤 + xy 聚类 + 主轴密度峰（中间密两边疏）；
- 车体 PCA / 车牌定朝向 + 四角模板吸附，缺轮对称补全；
- 停点 = 轮心沿车体外法向外推 **`standoff_m=0.3`**，yaw 指向轮心；
- 范围 **B**：sight 算点 + decision 建图结束后自动 localize，预洗走轮停点。

### 1.4 第一圈建图：侧向激光贴车绕圈（替代工位墙面 Nav2）

原 `workbay_mapping_manager`（拟合工位左/后/右墙 → 离散 Nav2 goal）**源码缺失**，且与实车需求不符。后续明确：

- 用车上 **C1 2D 激光**（经裁剪后的 **`/scan`**），安装方向与**前进垂直**，箭头侧**对着车身**；
- **P 控制保持侧向 0.3 m**，慢速绕车一圈（不发 Nav2 墙面 goal）；
- **起点/终点**：NFC（`/washbot/station/nfc_tag`，如 `bay_start`）+ 累计转角 ≥330° + 回起点；
- 绕圈期间每 **0.8 m** 短停后语义 capture，一圈 `COMPLETED` 后接 localize → 第二圈 PRE_WASH。

**C1 雷达 180° 裁剪（已实现，贴车节点直接订 `/scan`）**

```text
sllidar_node → /scan_raw (360°) → scan_fov_stitch → /scan (~180°, θ'∈[-90°,+90°])
```

| 项 | 说明 |
|----|------|
| 裁剪节点 | `washbot_bringup/scan_fov_stitch.py` |
| 文档 | `washbot_bringup/docs/C1_LIDAR_ARROW_FOV.md` |
| 保留 | `\|θ\|>90°` 箭头侧半圈，经 `θ'=θ-π` 拼成连续 180° |
| θ'=0 | 箭头 = `rplidar_link` +X ≈ `base_link` +Y（**侧向对着车**） |
| 下游 | SLAM / Nav2 / collision / **贴车跟随** 均用 `/scan`，**不用** `/scan_raw` |

贴车扇区默认 **`scan_angle_min/max = ±25°`**（绕 θ'=0 取窄扇区算侧距）。**180° 裁剪与 TF 不必重标**（除非重装雷达）；实机只需微调扇区角、侧距、控制增益、NFC（见 §5.2）。

---

## 2. 做了什么（已落地）

### 2.1 排队拍照 + 体素累积（sight）

| 组件 | 路径 |
|------|------|
| 主节点 | `washbot_sight/geometry/tagged_keyframe_node.py` |
| 反投影提取 | `washbot_sight/geometry/part_cloud_extractor.py` |
| 体素多数票 | `washbot_sight/geometry/voxel_cloud_accumulator.py` |
| PointCloud2 | `washbot_sight/geometry/point_cloud_builder.py`（字段 `x,y,z,rgb,tag`，`point_step=20`） |
| 配置 | `config/tagged_keyframe.yaml` |
| Launch | `launch/tagged_keyframe.launch.py`（已同时起 wheel_stop） |

**行为要点**

- 服务 `/washbot/semantic/capture`：静止门控 + 锁 TF → 入队；返回 `queued depth=N`；仅队列满失败（默认深度 16）。
- Worker 串行：infer → extract → `accumulator.update` → 发布**整份累积**云。
- `/washbot/semantic/reset`：只清 accumulator，**不清**待处理队列。
- `/washbot/semantic/export_cloud`：把当前累积点云导出为 PLY/PCD（+JSON）到 `~/ros2_ws/maps/semantic/exports/`；也可用 `ros2 run washbot_sight export_vehicle_parts_cloud` 或 **debug 41.5**。
- 发布：`/washbot/map/vehicle_parts_cloud`（累积）、markers、snapshot、diagnostics。
- 每次 capture 另写 YAML 元数据到 `~/ros2_ws/maps/semantic/`（**不是**整朵云文件）。

### 2.2 轮定位（sight）

| 组件 | 路径 |
|------|------|
| 纯算法 | `washbot_sight/geometry/wheel_stop_localizer.py` |
| ROS 节点 | `washbot_sight/geometry/wheel_stop_node.py` |
| 配置 | `config/wheel_stop.yaml` |

**算法流水线**

1. 解析累积云，分出 wheel(3) 与车体先验 tags；
2. 高度带 `z ∈ [0.05, 0.45]` m；
3. 纯 NumPy 网格+BFS 聚类（无 sklearn）；
4. 簇内主轴 1D 密度峰 → 轮心；
5. 车体 PCA + plate 定车头 → 轴距/轮距（或缺省 2.6 / 1.6）；
6. 四槽 `FL/RL/RR/FR` 吸附，缺失对称补全；
7. 外推 0.3 m 得 stop；质量门控：观测轮 **≥2** 才 `ok`。

**接口**

| 名称 | 类型 | 说明 |
|------|------|------|
| `/washbot/semantic/localize_wheels` | `std_srvs/Trigger` | 触发定位并发布 |
| `/washbot/map/wheel_stop_poses` | `PoseArray`（latched） | 停点顺序 FL→RL→RR→FR |
| `/washbot/map/wheel_stop_markers` | `MarkerArray` | 轮心球 + 停点箭头 |
| `/washbot/map/wheel_stop_snapshot` | `String` JSON | 分数/坐标/车体 yaw |
| 落盘 | `~/ros2_ws/maps/semantic/{map_name}_wheel_stops.yaml` | 调试回放 |

### 2.3 决策侧接入（decision）

| 改动 | 文件 |
|------|------|
| 建图完成后先 localize 再进第二圈 | `washbot_decision/task_manager.py` |
| 预洗阶段走轮停点 | `washbot_decision/wash_patrol_executor.py` |

**task_manager**

- 参数：`require_wheel_stops_before_pre_wash`（默认 `true`）、`wheel_localize_timeout_sec`（默认 15）。
- `/workbay_mapping/state == COMPLETED` → 调 `/washbot/semantic/localize_wheels` → 成功才 `_advance_or_home()` 进入 PRE_WASH；失败则 `fail`，不盲跑第二圈。

**wash_patrol_executor**

- `SetString` 数据为 **`预洗`** 且 `pre_wash_use_wheel_stops=true` 时：从 latched `wheel_stop_poses` 建路径；
- 其它阶段（冲水/正洗等）仍用 `wash_task.yaml` 矩形巡航；
- PoseArray 为空或 &lt;2 → start 失败 `wheel_stops_unavailable`。

### 2.4 第一圈：侧向激光贴车绕圈（decision）

| 组件 | 路径 |
|------|------|
| 纯算法 | `washbot_decision/vehicle_lidar_follow.py` |
| ROS 节点 | `washbot_decision/vehicle_lidar_follow_node.py` |
| 配置 | `washbot_decision/config/vehicle_lidar_follow.yaml` |
| NFC 占位 | `washbot_decision/nfc_tag_sim_node.py` |
| C1 180° 裁剪 | `washbot_bringup/scan_fov_stitch.py` |
| Launch | `washbot_bringup/launch/washbot_workbay_mapping.launch.py` |

**行为**

- 订阅 **`/scan`**（已裁 180°）+ `/odom` + NFC + `motion_gate/allow_motion`
- P 控制侧距 **0.3 m**，发布 **`/cmd_vel_task`**
- 复用 `/workbay_mapping/start|abort|state|progress`（`task_manager` 兼容）
- 绕圈每 **0.8 m**：仅当 `enable_semantic_capture:=true` 时短停 → `/washbot/semantic/capture`
- `COMPLETED` 时拟合轨迹并发布 `/washbot/map/vehicle_envelope`（不足则回退 `wash_task.yaml`）
- 结束：转角 ≥330° + NFC + 回起点 → `COMPLETED`
- `workbay_mapping_manager` executable 名仍指向本节点
- 绕圈线速度默认 **0.15 m/s**（高于语义静止门控 0.05，故必须短停再 capture）

### 2.5 测试

- sight：`test/test_wheel_stop_localizer.py`（4 轮外推、2 轮对称补全、过少失败）+ 既有 queue/voxel/part 测试。
- decision：`test/test_vehicle_lidar_follow.py`、`test/test_wheel_stop_path.py`、`test/test_wheel_localize_flow.py`、`test/test_rectangle_wheel_stops.py`。
- 调试：`bash debug.sh 48`（矩形/语义双模式）；说明见 `washbot_decision/docs/WHEEL_STOP_MODES.md`。

---

## 3. 端到端数据流（五圈任务）

```text
【第一圈 MAPPING】
NFC 起点 + motion_gate 授权
    → /workbay_mapping/start
    → vehicle_lidar_follow（/scan 180° 扇区侧距 0.3 m，/cmd_vel_task）
    → 采样轨迹；COMPLETED 时发布 /washbot/map/vehicle_envelope
    → （可选）start_semantic:=true 时每 0.8 m 短停 → /washbot/semantic/capture
    → （可选）tagged_keyframe 累积 /washbot/map/vehicle_parts_cloud
    → 一圈结束 COMPLETED

【建图后】
    → task_manager 调 /washbot/semantic/localize_wheels
    → start_semantic:=true：wheel_stop_node（mode=auto，语义优先，失败回退矩形）
    → start_semantic:=false：rectangle_wheel_stop_node（轨迹内缩矩形模拟四轮）
    → /washbot/map/wheel_stop_poses

【第二圈 PRE_WASH】
    → wash_patrol_executor 按 4 轮前停点 Nav2（standoff 0.3 m）

【第 3–5 圈】
    → 仍用 wash_task.yaml / vehicle envelope 矩形巡航
```

### 3.1 分割可选（矩形模拟四轮）

| `start_semantic` | 第一圈 capture | localize 提供者 | 轮停点来源 |
|------------------|----------------|------------------|------------|
| `false`（默认） | 关闭（不进 capture hold） | `rectangle_wheel_stop_node` | 轨迹 OBB 内缩 `target_lateral_m`；不足则 `wash_task.yaml` |
| `true` | 每 0.8 m 短停 capture | `wheel_stop_node`（`wheel_stop_mode:=auto`） | 分割找轮；失败则用 envelope 矩形 |

矩形四轮：轴距/轮距与语义局部器同构（`0.55*L` / `0.85*W` 限幅），外侧 `standoff_m=0.3`，顺序 FL→RL→RR→FR。

---

## 4. 怎么用

### 4.1 debug.sh 分两路（推荐）

**41（建图+分割）** 与 **42（贴车绕圈）** 独立；`washbot_workbay_mapping.launch.py` 的 `start_semantic` **默认 false**（几何/贴车常开，语义按需 `start_semantic:=true` 或 41.1）。

| 模式 | 内容 |
|------|------|
| **41.1** | `tagged_keyframe` + `wheel_stop`（默认隔离域 142；实机 `WASHBOT_SEMANTIC_REAL=1`） |
| **41.2** | `check_semantic_wheel_stops.sh` |
| **41.3** | 手测 capture → localize → echo 停点 |
| **41.4** | 运动方式：缺栈自动起 41.1；1=26-DRIVE / 2=42 follow |
| **41.5** | 导出累积点云 PLY/PCD → `~/ros2_ws/maps/semantic/exports/` |
| **42.1–42.2** | `vehicle_lidar_follow`（`start_semantic:=false`），42.2 含 NFC sim |
| **42.3** | `check_vehicle_lidar_follow.sh` |
| **42.4** | 受监督 `/workbay_mapping/start` 说明 |
| **42.5** | **模式26-DRIVE** 快速受监督底盘（`PROTOCOL43B_DRIVE_MODE=1`：复用底盘、门控~1.5s、可与语义/贴车共存） |

```bash
# 仅验分割栈（隔离域）
bash debug.sh 41.1 && bash debug.sh 41.2

# 实机运动：直接 41.4（自动 WASHBOT_SEMANTIC_REAL + 缺栈起 41.1）
bash debug.sh 41.4
# → 选 1：模式26-DRIVE 快速挪车，手动 capture
# → 选 2：自动起 42 follow，授权后 workbay_mapping/start
# 仅起语义栈（仍可用）：WASHBOT_SEMANTIC_REAL=1 bash debug.sh 41.1

# 只验贴车、不要分割
bash debug.sh 42.2 && bash debug.sh 42.3
# 贴车流程中要手控底盘（快速路径）：
bash debug.sh 42.5
# 正式超声障碍停车验收（完整门控，较慢）：
bash debug.sh 26
```

**41.4**：进入即切实机 domain；`semantic_stack` 缺失则自动 41.1。分支 2 仍需 `/washbot/semantic/capture`、C1 `/scan`；`FINAL_MOTION_CHAIN_READY=0` 时只起 follow + 打印手动 start。

### 4.2 直接 ros2 launch

```bash
# 编译
cd ~/ros2_ws
colcon build --packages-select washbot_sight washbot_decision washbot_bringup --symlink-install
source install/setup.bash

# 第一圈：贴车绕圈（默认不起语义）；需要关键位分割时加 start_semantic:=true
ros2 launch washbot_bringup washbot_workbay_mapping.launch.py \
  start_semantic:=true start_nfc_sim:=true   # 实机去掉 nfc_sim，接硬件 NFC

# motion_gate 授权后启动第一圈
ros2 service call /workbay_mapping/start std_srvs/srv/Trigger {}

# 也可单独起语义栈（调试 capture / localize）
ros2 launch washbot_sight tagged_keyframe.launch.py

# 手动 capture（绕圈时也会自动按里程 capture）
ros2 service call /washbot/semantic/capture std_srvs/srv/Trigger {}

# 清空累积云（不影响队列）
ros2 service call /washbot/semantic/reset std_srvs/srv/Trigger {}

# 手测轮定位
ros2 service call /washbot/semantic/localize_wheels std_srvs/srv/Trigger {}
ros2 topic echo /washbot/map/wheel_stop_poses

# C1 雷达快速自检（180° 裁剪是否正常）
ros2 topic echo /scan --once    # angle_min≈-1.57, angle_max≈+1.57
# 挡对着车一侧：/scan 中部 θ'≈0 应变近；挡背面：/scan 几乎不变
```

产品五圈任务：确保 `task_manager`、`wash_patrol_executor`、`vehicle_lidar_follow_node`、语义栈同时在线；第一圈 `COMPLETED` 后自动 localize 再进预洗。

---

## 5. 第一圈雷达与标定说明

### 5.1 C1 180° 裁剪（不必重复标定）

详见 [`C1_LIDAR_ARROW_FOV.md`](../../washbot_bringup/docs/C1_LIDAR_ARROW_FOV.md)。

| 项 | 说明 |
|----|------|
| 输入 | `/scan_raw` 全周 360°（`sllidar_node`） |
| 输出 | `/scan` 约 180°，`angle_min/max ≈ ±90°`，点数约减半 |
| θ' 含义 | 0° = 箭头 = 侧向对着车（`base_link` +Y） |
| TF | `base_link→rplidar_link` yaw=π/2（+X=+Y 正左），与 stitch 配套 |

**贴车节点只订 `/scan`**，扇区 `±25°` 是在 θ'=0 附近取车身回波，默认与安装一致。

### 5.2 还要标定什么？

**不必标定（除非重装雷达）**

- 180° FOV 裁剪（`scan_fov_stitch`）
- `base_link→rplidar_link` 平移/yaw（文档已有实测值）
- 业务链路用 `/scan` 而非 `/scan_raw`

**建议实机微调**

| 参数 | 标什么 | 怎么验 |
|------|--------|--------|
| `scan_angle_min_deg` / `scan_angle_max_deg` | 扇区是否只覆盖车身 | RViz `/scan`：挡侧面 vs 挡前/墙，减少杂回波 |
| `target_lateral_m` | 实际贴车是否 0.15 m | 卷尺/RViz；与 `wheel_stop standoff_m` 可独立调 |
| `kp_lateral` / `forward_speed` / `max_angular_z` | 跟随稳定性 | 绕一圈侧距波动 <5 cm，角点不 `lost_target`；`forward_speed` 默认 0.15，关键位短停 capture |
| `expected_start_tag_id` | NFC tag 字符串 | 与硬件发布一致 |
| `finish_position_tolerance_m` / `finish_yaw_deg` | 一圈能否 COMPLETED | 回起点 NFC 时状态机 |
| `lost_target_timeout_sec` | 是否误 abort | 正常绕圈不频繁中断 |

### 5.3 第一圈节点要点（摘要）

- 输出 `/cmd_vel_task`（经 arbiter → collision → motion_gate）
- NFC：`/washbot/station/nfc_tag`；bench 可用 `nfc_tag_sim`
- 配置：`washbot_decision/config/vehicle_lidar_follow.yaml`（含注释）

---

## 6. 关键参数速查

**tagged_keyframe.yaml**：`capture_queue_size: 16`，`voxel_size_m: 0.05`，`part_class_ids: [2,3,4,5,6,7]`，静止线/角速度阈值 0.05，`idle_sync_stride: 5`。

**wheel_stop.yaml**：`standoff_m: 0.3`，高度带、聚类、默认轴距/轮距、最少观测轮数。

**task_manager**：`require_wheel_stops_before_pre_wash:=false` 可跳过定位门控（调试）。

**wash_patrol_executor**：`pre_wash_use_wheel_stops:=false` 可回退预洗为矩形。

**vehicle_lidar_follow.yaml**：`target_lateral_m: 0.15`；扇区默认 **θ'±25°**（对着车）；订 **`/scan`**（180° 已裁）；NFC tag；`forward_speed: 0.15`；`enable_semantic_capture`（launch 随 `start_semantic` 注入）；`capture_interval_m: 0.8`；`capture_hold_dwell_sec: 0.5`；`vehicle_envelope_topic: /washbot/map/vehicle_envelope`。180° 裁剪不必重标，见 §5.2。

**wheel_stop.yaml**：`wheel_stop_mode: auto`；`envelope_topic: /washbot/map/vehicle_envelope`；`standoff_m: 0.3`。

---

## 7. 未做 / 已知缺口

1. **实机验收**：扇区角 / 侧距 / 控制增益微调；NFC 硬件接入；motion_gate 授权后低速绕圈。
2. **未做实机验收（语义/轮停）**：RViz 叠加、多视角 capture 后 4 轮质量需上车验证。
3. 轴距/轮距默认值、高度带、外推距需按实车微调。
4. 推理仍偏慢（CPU ORT）；轮定位在建图结束后跑一次，不依赖实时分割帧率。

---

## 8. 后续建议（给接手人）

1. RViz 标定激光扇区；接实机 NFC 替换 `nfc_tag_sim`。
2. 实车：绕圈 capture → localize → PRE_WASH 四停点；量 0.15 m 侧距与停点误差。
3. 缺远侧轮时检查对称补全；分数低时可第二圈补拍。
4. 确认 protocol5 运动链（arbiter → gate）对 `/cmd_vel_task` 已授权。

---

## 9. 相关计划文件（仅作背景，以代码为准）

- `~/.cursor/plans/排队拍照与点云融合_76952006.plan.md`
- `~/.cursor/plans/轮定位与第二圈停点_7124dab6.plan.md`
- `~/.cursor/plans/侧向激光绕车第一圈_02ab75ba.plan.md`
