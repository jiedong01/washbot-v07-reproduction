# WashBot 实机场地地图 · 2026-11-24

供 ROS 2 Humble 在离线电脑上加载局部场地。Nav2 使用 `occupancy/map.yaml`，仿真静态 TF 使用 `calibration/washbot_navigation.urdf`。占据栅格已观测区域约 29.64 m²。现场工位周界、HOME 和绝对定位精度缺少实测数据。[地图预览](preview/occupancy.png)

## 采集记录

RDK X5 在 `install_v2` 上经 `debug-v2` 菜单 4 运行 RTAB 手动建图。会话 `20261124T100833_modertab_8844f3abf011` 从 10:08:33.607 到 10:12:33.809 UTC。RTAB 数据覆盖 10:08:56.875 至 10:12:25.429。任务记录有 `save_requested=true`，RTAB 正常退出，产物清单登记数据库。两个随后的实机导出任务都引用该数据库的 SHA-256，产生逐字节相同的彩色 PLY。

采集时 `refactor/debug-control-plane-v2-delivery` 的 HEAD 为 `189c2b0c9ffb15fbbe422c0356bcbdaf3f2bbb5a`。任务记录的受检范围有 15 项已跟踪修改及 62 项未跟踪文件。这里归档了与采集产物清单哈希匹配的现场配置，以及从当次运行参数取得的展开 URDF。离线加载本地图可直接使用这些文件。完整实机工作树仍待同步。

2026-11-25 实机源码复查对应 `8da22117b82af4f93202a0e9b4f8a9c116b3cacc`。在 RDK 的 `install_v2` 中展开当前导航 Xacro，五组固定关节的父子帧、平移和 RPY 与本目录 URDF 一致。采集时的导航 Xacro、RTAB、P6 输入和 EKF 参数与现在的现场文件逐字节相同。回放此地图使用本目录的 TF 和参数。原采集会话只记录了部分脏工作区，当时的每个业务源码字节缺少完整证据。

## 资产与坐标

| 文件 | 内容 |
|---|---|
| `occupancy/map.yaml`、`map.pgm` | 单元约 5 cm，203 × 167 格，图幅 10.15 × 8.35 m。像素 254 为自由、0 为占据、128 为未知。 |
| `pointcloud/rtab_cloud.ply.gz` | 187,319 个实机导出彩色点。解压得到原件，5,807,755 B，XYZ 跨度约 5.72 × 5.11 × 1.54 m。 |
| `pointcloud/laser_registered.ply.gz` | 36,112 个关键帧雷达回波，按优化位姿配准，含强度。雷达回波范围可越过用于栅格化的 6 m 距离限制。 |
| `graph/pose_graph.json`、`trajectory.csv` | 328 个里程计位姿、122 个优化位姿、247 对唯一约束。CSV 按 `source` 分列轨迹来源。 |
| `calibration/` | 实机导航 Xacro、运行时展开的 URDF、328 帧各自的相机模型。CSV 中的 3 × 4 行主序矩阵把光学系坐标变换到 `base_footprint`。 |
| `parameters/` | RTAB、P6 里程计/IMU 及 EKF 的实机配置，另存 RTAB 节点实际读回的参数与输入话题。 |
| `metadata.yaml`、`SHA256SUMS` | 采集时序、数据库和点云校验和、栅格几何及逐文件校验。 |

长度为米，角度为弧度。`map` 采用本次局部 SLAM 坐标，`odom` 为连续里程计坐标。车体 +X 向前、+Y 向左、+Z 向上，相机光学系 +X 向右、+Y 向下、+Z 向前。定位或 SLAM 提供 `map → odom`，现场 EKF 配置提供 `odom → base_footprint`，URDF 提供其余静态变换。`base_footprint → base_link` 的 0.085 m 高度沿用现场配置，仍待独立实测。雷达相对 `base_link` 的平移为 [0, 0.1605, 0.326]，相机机体系平移为 [0, 0.130, 1.945]。完整旋转见 URDF。

地图原点约为 [−5.375, −4.575, 0]，对应左下角单元的外角。图像向右为 +X，向上为 +Y。数据库没有保存全局栅格。这里将 122 帧 RTAB 局部空闲与障碍证据按存储的优化位姿投票合成，每帧每类每格至多一票。无观测和平票均为未知。将分类矩阵转换为 Nav2 trinary PGM 时保留所有格子与方向。自由 11,279 格，占据 577 格，未知 22,045 格。

## 在另一台电脑加载

在已安装 ROS 2 Humble 和 `ros-humble-nav2-map-server` 的 Linux 电脑上，从当前仓库根目录执行。验证程序只在回环 DDS 域内启动 Map Server，依次配置、激活、读回 `OccupancyGrid`，逐格核验后退出。

```bash
source /opt/ros/humble/setup.bash
site=maps/real_world/20261124_site_v1
(cd "$site" && sha256sum --strict -c SHA256SUMS)
python3 maps/verify_nav2.py "$site"
```

持续查看时，在仿真电脑的终端执行以下命令。第二个终端使用相同的两个 ROS 环境变量，再配置和激活节点。RViz 中的固定坐标系选 `map`，Map 显示订阅 `/map`。

```bash
# 终端 1，在仓库根目录
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$(realpath maps/real_world/20261124_site_v1/occupancy/map.yaml)"
```

```bash
# 终端 2
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

## 点云、原库及 Gazebo

用 `gzip -dc pointcloud/rtab_cloud.ply.gz > /tmp/washbot-rtab-cloud.ply` 可在本站点目录解压点云。原件 SHA-256 为 `49fe9040b8241049cf2b79d09be32d47be2cfac10589c592352df60752e5cf91`。点云采用 `map` 坐标系和米。准备 Gazebo 时可先在相同坐标系中用点云与栅格对齐，按已核实的实体拟合碰撞几何，再以实测高度和已知地标在 SDF 中验证位置。场地的未知区域需要补测。

原始 RTAB 0.24.2 数据库为 81,350,656 B，含 328 帧 RGB-D。私有数据分支 `archive/rtab-database-20261124` 保存单份无损 gzip 流，共 60,302,317 B，按顺序分为两卷。登录 GitHub 下载数据分支整包，解压后按其中的 README 恢复数据库。也可以从本工程的 Git 检出目录执行以下命令。[下载私有原库归档](https://github.com/Aatrox114/washbot_ros2/archive/f57efb07b7d6c3de201c13701296951f187215fd.zip)

```bash
set -euo pipefail
git fetch --no-tags --depth=1 origin refs/heads/archive/rtab-database-20261124
data_commit=f57efb07b7d6c3de201c13701296951f187215fd
test "$(git rev-parse FETCH_HEAD)" = "$data_commit"
out=$(mktemp -d)
for name in SHA256SUMS rtab_test.db.gz.part-00 rtab_test.db.gz.part-01; do
  git show "$data_commit:$name" > "$out/$name"
done
(cd "$out" && sha256sum --strict -c SHA256SUMS)
cat "$out/rtab_test.db.gz.part-00" "$out/rtab_test.db.gz.part-01" | gzip -dc > "$out/rtab_test.db"
(cd "$out" && echo '2ffa239c66b27450e5e091e67dc9f308b3fa0749599541e3d8e677b971d19350  rtab_test.db' | sha256sum -c -)
echo "$out/rtab_test.db"
```

现场可见地坪、标线和排水沟。点云存在条带和空洞，优化轨迹长约 9.88 m，全局回环为 0。实机 PLY 与同库重建的最近点残差 P95 约为 2.6 mm，该数值只衡量两种导出的一致性。此采集未找到独立 OctoMap、语义工位地图或测量过的 HOME。
