# RPLidar C1 箭头半边 FOV 裁剪与拼接

## 背景

WashBot 实机上 C1 因安装遮挡，外壳**箭头朝向**的约 180° 可用，**箭头背面**约 180° 无用。

2026-08-14 在 `/scan`（`sllidar_node`，`inverted:=false`，`frame_id=rplidar_link`）上实测：

| 物理半边 | 驱动原始角 θ（裁剪前） | 处理 |
|----------|------------------------|------|
| 箭头背面（无用） | `\|θ\| ≤ π/2` | **删除** |
| 箭头侧（有用） | `\|θ\| > π/2` | **保留** |

验收记录：`acceptance/lidar_fov/back_block_thorough_20260814.json`（彻底挡背面后，`|θ|≤π/2` 整半圈无效，`|θ|>π/2` 仍见环境）。

资料默认曾假设「箭头 = `|θ|≤π/2`」；**本机安装以实测为准**，与该默认相反。

## 拼接策略（下游友好）

有用数据在角度上跨过 `±π` 断点（两翼）。直接删中间会留下两段，Nav2 / slam_toolbox 不便处理。

流水线：

1. `sllidar_node` 仍发完整 360° → 话题 **`/scan_raw`**
2. `scan_fov_stitch`：
   - 丢弃 `|θ| ≤ π/2`
   - 角平移：`θ' = wrap(θ − π)`，使有用半边变成连续的约 **`[-π/2, +π/2]`**，**θ'=0 对准箭头**
   - 按 θ' 排序后发布 **`/scan`**
3. TF：`base_link → rplidar_link` 的 **yaw = π/2**，使 ROS 约定 **LaserScan angle 0 = `rplidar_link` +X = 箭头 = `base_link` +Y（正左）**。不要用旧的 +π（4.712，会指到 −Y）

```text
C1 硬件 ──► sllidar_node ──► /scan_raw (360°)
                                │
                                ▼
                         scan_fov_stitch
                                │
                                ▼
                         /scan (~180°, θ'∈[-π/2,π/2])
                                │
                    slam_toolbox / Nav2 / collision_monitor ...
```

## 代码与启动入口

| 项 | 路径 |
|----|------|
| 拼接节点 | [`washbot_bringup/scan_fov_stitch.py`](../washbot_bringup/scan_fov_stitch.py) |
| 纯函数（可单测） | 同文件 `stitch_arrow_fov()` / `wrap_to_pi()` |
| Launch | [`launch/sllidar_c1_arrow_fov.launch.py`](../launch/sllidar_c1_arrow_fov.launch.py) |
| TF（导航 URDF） | [`washbot_navigation.urdf.xacro`](../../washbot_description/urdf/washbot_navigation.urdf.xacro) 中 `base_link_to_rplidar_link` |
| 静态 TF 备用 | [`launch/c1_lidar_tf.launch.py`](../launch/c1_lidar_tf.launch.py) |

建图 / 导航 launch 已改为 include `sllidar_c1_arrow_fov.launch.py`，下游仍只订 **`/scan`**，一般**不必改** costmap / slam 配置。

## TF 数值

现场量测（`base_link`：+X 前进，+Y 左侧 / 雷达正对，+Z 向上）：
`xyz = (0, 0.1515, 0.24665)` m，即 `(0, 151.5, 246.65)` mm；
`yaw = π/2 ≈ 1.570796`（`rplidar_link` +X = `base_link` +Y = 箭头 / 正左）。

配合 `scan_fov_stitch` 后，`/scan` 的 θ'=0 沿该 +X（正左）。旧值 `1.5708+π≈4.712` 会把 +X 指到 −Y，已废弃。
`base_footprint` 在 `base_link` 正下方，高度 `0.085` m。

## 消息形态（裁剪后）

典型（原始约 720 点、±π）：

- `angle_min ≈ -π/2`，`angle_max ≈ +π/2`
- 点数约一半（~360）
- `frame_id` 仍为 `rplidar_link`

实现用 `|θ|` 判断，**不要写死索引**；点数随 `angle_compensate` / 转速变化。

## 下游注意

- **所有订 `/scan` 的程序必须接受约 ±90°（角跨度约 π）**；不要假设全周 360° 或 `len(ranges)==720`。
- 需要原始 360° 时订 **`/scan_raw`**（调试 / 复验遮挡）；业务 SLAM / Nav2 / collision 只订 `/scan`。
- 真机入口（建图/导航 launch、`debug.sh` 联合检查）必须走 `sllidar_c1_arrow_fov.launch.py`，禁止把未拼接的 360° 直接发到 `/scan`。
- 离线合成 fixture 应发已是 180° FOV 的 `/scan`（与线上一致），不要再假定全周 360。
- 若重新安装雷达导致箭头与壳的关系变化，须重做遮挡验收并改 `stitch_arrow_fov` 的保留条件。
- 契约见 `mapping_validation/config/validation_contract.yaml`：`fov_rad ≈ π`。

## 快速自检

```bash
# 裁剪后应为约 180°、点数约减半
ros2 topic echo /scan --once | head -30

# 原始全周仍在
ros2 topic hz /scan_raw
ros2 topic hz /scan
```

挡**箭头背面**时：`/scan` 应几乎不变（背面已删）；挡**箭头前方**时：`/scan` 中部（θ'≈0）应出现近距。
