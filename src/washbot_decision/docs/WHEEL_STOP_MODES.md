# Protocol 5 历史菜单 48 的轮停点双模式

下列编号和命令记录旧菜单的操作方式。当前实机功能见 `src/washbot_debug_control/scripts/debug-v2 list`。

推荐顺序：**48.1/48.2 自动底盘+确认绕圈 → 48.3 导出**（未 COMPLETED 也可只存 SLAM 地图；COMPLETED 才导出轮停点）。

| 模式 | 建图时 | 停点怎么来 |
|------|--------|------------|
| **rectangle** | `start_semantic:=false` | 轨迹内缩车体矩形 → 模拟四轮 → 外推 `0.3 m` |
| **semantic** | `start_semantic:=true` | 短停拍照分割 `wheel` → 聚类 → 外推停点 |

**48.1 / 48.2**：自动起 Protocol 5 `base_driver`（`/cmd_vel_real_test`）+ 贴车建图栈；输入 `START` 后调用 `/workbay_mapping/start`；运行中按 `q` abort。侧距目标默认 **0.15 m**。

---

## 菜单 48

```bash
bash debug.sh 48
```

| 子项 | 作用 |
|------|------|
| **48.1** | 【矩形】自动底盘 + 贴车建图（确认后 start，q 中止） |
| **48.2** | 【语义】自动底盘 + 贴车建图（确认后 start，q 中止） |
| **48.3** | ① 有 SLAM 则 `map_saver`+`serialize_map` 存图 ② 仅 `COMPLETED` 时 `localize_wheels` 导出停点；无 SLAM 才假 envelope |

```bash
bash debug.sh 48.1   # 或 48.2；按提示输入 START
# 中途 abort 或 COMPLETED 后均可：
bash debug.sh 48.3   # 未完成：只存地图；COMPLETED：地图+停点
```

地图落盘：`~/ros2_ws/maps/lap1/workbay_lap1_<时间戳>.{yaml,pgm,posegraph,data}`  
后几圈定位：`posegraph_path:=` 该前缀（无扩展名）。

停点（仅 COMPLETED）：`/washbot/map/wheel_stop_poses`，以及 `~/ros2_ws/maps/semantic/`。

---

## 菜单 49（消费 48.3）

```bash
bash debug.sh 49
```

输入 48.3 的 `posegraph` 前缀 + `*_wheel_stops.yaml`（空则取 `~/ros2_ws/maps/semantic` 最新），启动定位/Nav2（`autostart:=false`）与 `washbot_planner_follow`（envelope→Path→FollowPath）。默认 `execution_enabled:=false`，不接底盘；确认后才可发 `/washbot_planner/execute_path`（仍仅 `/cmd_vel_nav`）。
