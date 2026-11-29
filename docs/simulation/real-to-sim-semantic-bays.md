# XPS-8940 现场地图仿真与工位确认

2026-11-26 在 XPS-8940 用 `20261124_site_v1` 完成实测。桌面已打开 Gazebo、RViz 和工位编辑器。一层得到一个工位候选，二层在真实图像中识别了白带、排水篦和地标，未找到足以确定四角的标线。现场文件交付时为第 0 版、等待人工确认。[在本机打开工位编辑器](http://127.0.0.1:8765/)

## 八个阶段

| 阶段 | 状态 | 此次实测 |
|---|---|---|
| 01 工程获取 | PASS | 固定标签、16 个归档文件、两个 LFS 模型、雷达依赖和 81,350,656 字节数据库均已核验 |
| 02 地图分析 | PASS | 全部 33,901 个像元中心往返通过，分析图对齐占据、两组点云与优化轨迹 |
| 03 2.5D 重建 | PASS | Fortress 加载了 75 个合并碰撞盒；在雷达平面重新投影，与全部 577 个占据格一致 |
| 04 简易底盘 | PASS | 双驱动轮带动车体前进、后退和双向转弯，激光、轮里程计和 IMU 均有真实仿真消息 |
| 05 Nav2 导航 | PASS | 连续定位、单点、多点、避障、不可达失败、返回起点和十分钟持续运行均有动作与真值轨迹 |
| 06 几何工位 | PASS | 找到一对有独立观测支持的长边，得到一个候选 `bay_01` |
| 07 视觉与 AI 校正 | PASS 实际推理，BLOCKED 现场四角校正 | 两次完整模型判读均为证据不足。五个定位锚点可复核，模型未提交可用四角 |
| 08 人工确认系统 | PASS 系统功能，PENDING 现场确认 | 实际浏览器已编辑、保存和重载独立测试文件。现场版等待操作人确认 |

## 在本机操作

工作区为 `/home/yuandong/work/washbot_real_to_sim`。本次运行目录为 `site_runs/20261124_site_v1`，下文的产物路径均相对于该目录。

1. 在网页左侧选中 `bay_01`。橙色虚线表示几何候选，青色的 L1、L2、P1 表示 AI 从实拍图中引用的特征，紫色表示当前可编辑边界。
2. 查看下方原始 RGB 缩略图。点击“查看模型使用的现场图像”可看带编号的实拍输入，点击“几何 / AI 对比图”可查两层依据。用“查找关键帧”点击地图，可按该区域的实际观测足迹查图。
3. 拖动多边形移动整个工位，拖角点改边界，拖圆柄转向。右侧可切换矩形与自由四边形，也可输入长度、宽度及朝向。覆盖率按与原始栅格的相交面积计算。若现场有第二个工位，可手动新增并结合未知比例判断。
4. “保存草稿”保留待确认状态。“确认并保存”经确认对话框后记录现场操作时间。页面可撤销未保存修改、恢复几何结果，模型给出有效四角时可恢复 AI 结果。

确认文件为 `review/bays.yaml`。文件保存四角、面积形心、无向长轴、长宽、覆盖、地图哈希、来源和 UTC 确认时间。每次写入使用文件锁、修订号与原子替换。来源文档在 `review-sources/` 按 SHA256 留存，原始模型响应另有独立校验。人工调整只写语义工位文件，导航地图继续使用归档 PGM。

## 基线与坐标

| 资产 | 固定标识 |
|---|---|
| Git 标签 | `washbot-offline-sim-20261125` → `914ce94671eb07c5b9b3cc458e9ddefc7e7a89e0` |
| 雷达外部仓库 | `34300099fadfc772965962dec837bf436706188f` |
| 原始数据提交 | `f57efb07b7d6c3de201c13701296951f187215fd` |
| 原始数据库 SHA256 | `2ffa239c66b27450e5e091e67dc9f308b3fa0749599541e3d8e677b971d19350` |
| PGM SHA256 | `dc2b7ad8197d9ffd5836614de183957dfab1b15ae8cba05f2ec510c41458e34c` |
| ROS 地图消息栅格 SHA256 | `63754169d14a780d8b9a5b663a8200bbf05b9f0e13e2145119927c24f3fe8cc7` |

数据库在 `/home/yuandong/work/washbot_real_data/rtab_test.db`，权限 0400，SQLite 完整性检查返回 `ok`。地图位于 `maps/real_world/20261124_site_v1`。场地坐标为局部米制 `map`，机器人 x 向前、y 向左、z 向上。采集没有测定绝对地理方向、HOME 点或完整场界。[正式基线获取说明](offline-baseline-20261125.md)

地图 203 × 167，分辨率 0.050000000745 m，左下外角为 (−5.37500008, −4.57500007) m，原点 yaw 为 0。整数图像坐标表示像元中心，图像行向下增大。设左下角为 O、二维旋转为 R、分辨率为 r，则 `map_xy = O + R × [(u+0.5)r, (H−v−0.5)r]`。图幅约 10.15 × 8.35 m，自由 11,279 格，占据 577 格，未知 22,045 格。已观测约 29.64 m²。122 个优化节点的轨迹长 9.885 m，全局回环数为 0。配准后的 36,112 个激光点中，34,586 点在图内，31,085 点落在占据格。

## 场地和底盘

占据格按相邻行列合并成长方体，写到一个静态链接。0.75 m 是统一挤出高度。雷达截面 z=0.411 m 的漏建、侵入自由区、侵入未知区均为 0 格。统一平面支撑底盘，只有已知自由区显示对应地表。橙色测试箱单独生成并按试验移除。未知区在导航地图仍为未知，全局规划器关闭未知通行并对未知邻域膨胀。

RGB-D 点云有 187,319 点，全图最低点 z=0.209 m，落在占据格上的 4,163 点高度 P05/P50/P95 分别约 0.813/1.044/1.253 m。该采集难以给出连续地坪、每处障碍物高度或未观测设施的位置。另用只含占据图与归档标定的输入运行生成器，同样得到 75 个碰撞盒与 0 个差异格。原场地的点云用作高度与投影参考。

底盘的 0.36 × 0.36 × 0.26 m、12 kg、0.30 m 轮距、0.06 m 轮半径、0.03 m 轮宽来自现有 WashBot 描述 Xacro。估计量为 0.035 m 离地间隙和两个半径 0.025 m 的低摩擦球形支撑。雷达在 `base_footprint` 的 (0, 0.1605, 0.411) m，yaw 约 π/2。Nav2 沿用 0.40 × 0.40 m footprint。测试起点 (0,0) 至最近非自由栅格中心约 1.061 m。

`/cmd_vel` → Fortress DiffDrive → 两个独立转动关节。编码器里程计 `/sim/wheel_odom` 与 `/sim/imu` 进入归档 EKF。AMCL 依据 `/scan` 与原归档地图发布 `map → odom`，EKF 发布 `odom → base_footprint`，归档 URDF 的五条静态 TF 由一个节点发布。沿用工程的 NavFn、DWB、两层 Costmap 与导航行为树。只在仿真副本覆盖时钟和未知通行等设置。`/sim/truth` 专供验收。实机驱动、P6 UDP、RDK 控制端均不参与。[Fortress 差速插件](https://gazebosim.org/api/gazebo/6/classignition_1_1gazebo_1_1systems_1_1DiffDrive.html)

## 导航实测

每轮从新仿真进程的空闲初始位姿出发。先测试前进约 0.188 m、后退约 0.189 m、原地双向旋转各约 0.50 rad，停止后一秒测得平移与转角漂移均为零。单独的正控制让底盘触碰测试箱，记录到 `body_collision` 与箱体的一次物理接触。该项独立于导航成功率统计。

| 场景 | 验收依据 |
|---|---|
| 雷达 | 初始 360 束中 257 束同时有限，命中/无返回分类 100% 一致，与碰撞盒射线的量程差 P95 为 0.0321 m |
| 单点与连续多点 | 导航到 (1.20,0.30)、(2.65,0.70)、(1.10,0.95) m 等目标，核对 Action 成功、实际里程、真值终点及停止 |
| 绕障 | 在 (1.15,0.26) m 加 0.36 × 0.40 m 测试箱。原规划线穿过箱体，激光发现后代价值达到 100，底盘绕行并到达 |
| 不可达与返回 | 深入未知区的 (−4.0,−3.9) m 触发 Action ABORTED=6，使用无恢复旋转的 Nav2 重规划树以观察失败传播。移除测试箱后真实导航返回 (0,0) |
| 定位连续性 | 比对实际真值与 AMCL/EKF 链，并从 DDS 写入者 GID 检查七条 TF 每条只有一个对应发布者 |

各轮数值见下表。定位误差用连续轨迹的 P95，终点误差按目标与停止后的 Gazebo 真值计算。最小净空逐样本计算有朝向的底盘碰撞体与地图及独立箱体的精确二维距离。运行日志另存有外接圆的保守下界。十分钟包含运动和目标结束后的静止连续监测。

| 轮次 | 可达成功 | 仿真 / 墙钟 s | 实时率 | 真值路径 m | 最小净空 m | 终点误差范围 m / rad | 定位 P95 m / rad | 碰撞 |
|---|---|---|---|---|---|---|---|---|
| 1 | 6/6 | 600.028 / 604.1 | 0.993 | 10.966 | 0.0658 | 0.115–0.182 / 0.123–0.148 | 0.035 / 0.018 | 0 |
| 2 | 6/6 | 600.028 / 604.4 | 0.993 | 10.926 | 0.0483 | 0.096–0.162 / 0.102–0.141 | 0.038 / 0.017 | 0 |
| 3 | 6/6 | 600.028 / 604.5 | 0.993 | 11.358 | 0.1222 | 0.087–0.169 / 0.127–0.162 | 0.047 / 0.022 | 0 |

## 工位、RGB-D 与判断边界

已有 `washbot_decision.workbay_geometry.detect_workbay` 拟合出 6.04、5.33、2.83 m 三段结构。其中两段独立相对长边支持一个工位。以尺寸、方向、自由覆盖、占据惩罚、两侧边界支撑和端部可通行率等权几何均值排序，候选之间另检交叠。原双工位模块对此范围返回 `two_bays_do_not_fit`。西侧扇形观测缺少第二组独立边界。

| 一层输出 | 实测 |
|---|---|
| ID、中心 | `bay_01`，(1.4074, 0.5855) m |
| 长、宽、长轴 | 6.0000 m，2.6650 m，0.178934 rad（10.25°，模 π） |
| 面积与评分 | 15.9900 m²，几何分 0.88886 |
| 四角，map 米 | (−1.3075,−1.2597)、(4.5967,−0.1918)、(4.1224,2.4306)、(−1.7818,1.3627) |
| 覆盖 | 自由 99.8824%，占据 0.0256%，未知 0.0921%，图外 0% |

评分表示几何约束满足程度。实际漆线的内缩量、开放端位置、工位总数需结合现场判断。[几何依据和参数](../../maps/site_geometry/README.md)

数据库有 328 对真实 640 × 400 RGB-D 图像。用 RTAB-Map 原库代码反序列化标定、解码注册深度，JPEG 原字节按 ID 保留。优化位姿按 `Admin.opt_ids` 与归档位姿双重核对；206 帧只保留 RGB-D、采集时间和内外参，地图位姿为空。相机光学系 x 右、y 下、z 前。节点 1 的内参约为 fx=452.846、fy=452.726、cx=337.445、cy=197.507 px。逐节点投影使用 `map_from_base × base_from_optical`。采集 URDF 的光心高 2.03 m、下俯 35°。数据库使用近似同步，无法从库中单独分离两路曝光时差。

正射按各帧实测地平面融合。局部空深度需邻域直接深度、相近颜色、合适入射角与无遮挡支持。未观测像元透明。相同外参下实测表面表现出约 29.84° 的中位倾角，P95 为 34.90°。缺少外部测量，现有数据无法把误差分解为安装、SLAM、深度与同步的各自贡献。[投影、遮挡和有效性规则](../../maps/site_vision/README.md)

| 正射指标 | 实测 |
|---|---|
| 图幅 | 812 × 668，约 0.0125 m/px；与原地图外边界相同 |
| 可见面积 | 22.695 m²，占全图 26.78%，覆盖已知自由区 39.32%，覆盖几何工位 65.82% |
| 深度与多视图支持 | 17.208 m² 有直接深度支持；可见像元中 87.86% 有多帧观测 |
| 跨帧一致性 | 252 个帧对，10,989 个双向匹配，XY 内部残差中位 0.174 m，P95 0.725 m |
| 漆线交点核验 | 节点 224、238 分别投影至 (3.302,−0.718)、(3.536,−0.800) m，相差 0.248 m |

模型最后一次真实输入为正射、几何引导和节点 269、238 的实拍地面片段。模型选中节点 269 的局部白带 L1、排水篦 L2，以及节点 238 的纹理交点 P1。五个观察锚点均由程序用各自像素、采集内参、位姿和地平面换算至 `map`，反向数值残差最大 1.28 × 10⁻¹³ px。现场空间一致性以实测跨帧残差衡量。

模型输出 `insufficient_evidence`，自评 0.42。E0 与所见白带的身份未确定，E1、E2、E3 缺少连续限定标线。排水边不能直接当工位边使用。二层四角为空，中心/逐角位移、朝向和长宽变化、IoU、占据/未知变化均为 N/A。网页与比较图展示模型所引用的位置，并保留一层候选。现场准确率尚无人工真值可评价。[模型协议、验证及审计文件](../../maps/site_semantics/README.md)

## 验收明细

| 编号 | 状态 | 实际检查与证据 |
|---|---|---|
| T01 基线 | PASS | 标签与固定提交一致，两个 LFS 对象、16 个归档文件、外部雷达、数据卷及原库全部核验，`validation/asset-checks.txt` |
| T02 地图坐标 | PASS | 所有 33,901 格正反转换、旋转原点的独立样例通过，`geometry/validation.json` |
| T03 场地重建 | PASS | 活跃 Fortress 场景、原始地图消息、真实雷达匹配与碰撞正控制 |
| T04 碰撞 | PASS | 从保存的 SDF 在采集雷达高度重新投影，全图差异 0 格，`sim/collision_comparison.png` |
| T05 底盘 | PASS | 轮关节角、速度指令和底盘真值同录，支持前后、反向轮转及停车 |
| T06 传感器 | PASS | 真实 LaserScan 射线对照、连续轮里程计和 IMU 消息，`validation/navigation.json` |
| T07 TF | PASS | 七条边、单一权威、连续采样，`validation/tf.json` 及 `tf_sources.tsv` |
| T08 Nav2 | PASS | 可达/不可达、往返、真实绕障与十分钟记录，见各轮 `navigation.json`、`clearance.json` 和 `telemetry.jsonl.gz` |
| T09 几何候选 | PASS | 真实地图 1 个，记录评分分量和数量依据；独立零及双候选样例通过 |
| T10 未知区域 | PASS | 原始 22,045 格保留，网页在缩放平移后对同一未知格读回 RGB (128,128,128) |
| T11 RGB 提取 | PASS | 全部 328 个 JPEG 与数据库字节逐一比较，122 组位姿关联与 206 个空位姿核验 |
| T12 正射拼接 | PASS | 真实 RGB 生成带透明区域和像素变换的彩色正射图 |
| T13 正射质量 | PASS | 观测/直接深度计数、逐像元来源、匹配明细、双帧地标对照均可读 |
| T14 真实模型推理 | PASS | 真实 New API 请求、响应、输入图、模型 ID 和网关账单已保存 |
| T15 模型坐标 | PASS 实测锚点 | 五个真实模型引用位置均完成像素与 map 转换。四角投影分支有独立测试样例 |
| T16 真实四角校正 | BLOCKED 四角；PASS 留存 | 模型返回证据不足。两次实际判断、几何层和带证据对比图均保留，现场四角及其指标待人工判定 |
| T17 网页图层 | PASS | 真实浏览器载入九个栅格图层、轨迹与三层工位，点开原帧、真实模型输入和比较图 |
| T18 图层对齐 | PASS | 同一投影变换；拖动与滚轮后独立读回三种 PGM 实际颜色和米制坐标 |
| T19 编辑 | PASS | 平移约 0.396 m、矩形角拖动 0.309 m、自由角拖动 0.317 m，旋转、数值和撤销通过 |
| T20 保存 | PASS | 测试库草稿与人工确认写盘，旧修订写入返回 409，自交图形返回 400 |
| T21 重载 | PASS | 浏览器刷新后角点、状态和时间一致，语义读取接口读回与网页相同的多边形 |
| T22 人工确认 | PASS 入口，PENDING 现场 | 只在独立测试目录点击了确认；现场入口和待确认 YAML 已就绪 |
| T23 重复运行 | PASS | 几何 JSON 与叠图同哈希；同库重做的 912 个视觉产物同哈希；真实响应离线重放输出相同证据及比较图；隔离导航另起进程复测 |
| T24 原始资产保护 | PASS | 原始目录相对基线无差异，原库 SHA256 和完整性复核通过。派生文件写到独立运行目录 |

## 资源、成本与部署位置

XPS 实测为 Ubuntu 22.04.5、i7-11700K、16 个逻辑核、约 30.9 GiB 内存、RTX 3070 8192 MiB、ROS 2 Humble、Gazebo Fortress 6.16.0。主工作区使用项目自己的 `build_v2`、`install_v2`、`log_v2`。缺少的 Git LFS 与官方 Humble EKF 等 Debian 软件包在相邻 `washbot_real_data/tools` 中解包复用，桌面其余工作空间继续使用原配置。

| 模块 | 运行位置与本次用量 |
|---|---|
| 地图重建 | XPS CPU，约 0.64 s，峰值 RSS 173 MiB |
| 几何候选 | XPS CPU，算法约 0.17 s，峰值 RSS 137 MiB。算法可独立移植，RDK 性能未测试 |
| RGB-D 解码、融合和核验 | XPS 单 OpenCV worker，完成一轮约 15.3 s；主进程峰值 RSS 约 234 MiB，子进程峰值约 143 MiB |
| Gazebo + RViz + ROS | XPS 桌面，静止采样 8.08 s，合计 PSS 1,532 MiB，平均 1.29 个逻辑核，进程 GPU 显存约 366 MiB |
| 视觉模型 | 使用现有本机 New API 网关及已配置的 `gpt-6.1-terra`、`max`。4 次 POST：1 次网关内存过载、1 次生成未完成、2 次完整；3 次有上游计量。合计输入 6,330、输出 17,616 token，网关计费 47,995 单位，折合 **US$0.095990**。最后一次生成 108.50 s，匹配缓存后无需新生成。上游 GPU 资源不可见 |
| 工位网页 | XPS 本地浏览器和 Python 服务。连续 15 次含证据的工位查询，中位约 3.9 ms，P95 4.3 ms，服务进程 PSS 约 84 MiB |
| 后续消费者 | 在机器人侧或服务器使用已安装的 `washbot_mapping.semantic_bays` 读取经过确认的语义文件。当前未在 RDK 或真实执行器上运行 |

首次网关 503 后，经操作人同意重启一次当前用户的动态壁纸服务，释放其长期占用的内存。网关模型和配置沿用现有设置。实际输入、返回包和账单均在本地运行目录。

## 可复现入口

在当前机器使用以下命令。已有桌面场景运行期间，`demo` 会让仿真底盘绕障并返回起点；网页可独立启动或继续使用当前实例。

```bash
cd /home/yuandong/work/washbot_real_to_sim
scripts/site-lab demo
```

| 入口 | 命令 |
|---|---|
| 隔离构建 | `scripts/site-lab build` |
| 地图与碰撞模型 | `scripts/site-lab map` |
| 一层识别 | `scripts/site-lab geometry` |
| 真实 RGB-D 与正射 | `scripts/site-lab vision` |
| 二层推理 | `scripts/site-lab ai` 按实际输入复用归档响应；`ai --replay` 禁止联网生成，`ai --refresh` 发起新的计费推理 |
| 所有离线产物 | `scripts/site-lab prepare` |
| 独立本地网页 | `scripts/site-lab web`，默认 127.0.0.1:8765 |
| Gazebo + RViz | `scripts/site-lab sim` |
| 全流程启动 | `scripts/site-lab all`，构建、派生数据、推理、网页、Gazebo、RViz |
| 浏览器读写测试 | `scripts/site-lab review-test`，每轮使用新的独立存档 |
| 自动化验收 | 先 `build`、`prepare`，再 `scripts/site-lab test`。默认另用域 88 与新场景运行至少 600 仿真秒 |

默认交互域为 87，ROS 与 Ignition 均限制为回环地址，Gazebo 有独立的用户/域分区。可用 `WASHBOT_DB`、`WASHBOT_SITE`、`WASHBOT_RUN`、`WASHBOT_DOMAIN`、`WASHBOT_TEST_DOMAIN` 覆盖对应路径和域。本机已启动的桌面由临时用户服务 `washbot-site-lab.service` 托管。用 `systemctl --user status washbot-site-lab` 查看。需要关闭这次桌面会话时用 `systemctl --user stop washbot-site-lab`，之后可直接运行 `scripts/site-lab all`。

迁移到另一台 XPS 或开发机时，先按正式离线基线说明取得 LFS、外部雷达和只读数据库，再取功能分支。ROS 包需要 Humble Nav2、ros_gz_bridge、robot_localization、RViz、xacro。视觉提取使用 RTAB-Map Core、rtabmap_python、SQLite 开发库、CMake、OpenCV、NumPy、SciPy 和 PyYAML。浏览器验收使用 Playwright、Chromium 和 ffmpeg。可用 `WASHBOT_BROWSER_PYTHON`、`WASHBOT_CHROMIUM` 指向本机已安装版本。

```bash
git fetch origin refs/heads/feat/real-to-sim-semantic-bays:refs/remotes/origin/feat/real-to-sim-semantic-bays
git switch feat/real-to-sim-semantic-bays
git log --oneline washbot-offline-sim-20261125..HEAD
```

从已构建的工作区读取正式工位。调用者可据此识别候选地面区域。车辆中心、车头方向和作业目标需要各自的测量及决策。

```bash
source /opt/ros/humble/setup.bash
source install_v2/local_setup.bash
/usr/bin/python3 - <<'PY'
from washbot_mapping.semantic_bays import load_confirmed_bays
bays = load_confirmed_bays(
    "site_runs/20261124_site_v1/review/bays.yaml",
    "maps/real_world/20261124_site_v1/occupancy/map.yaml",
)
print(bays)
PY
```

现场尚未确认时上述接口返回 `ValueError`。可在 `evidence/browser.json` 找到已验证读回的独立测试文件。本轮功能分六个开发提交，另附这份报告与实测摘要。分支保持独立，正式基线标签指向原提交。

## 运行文件索引

| 路径，相对 `site_runs/20261124_site_v1/` | 内容 |
|---|---|
| `sim/{site.sdf,analysis.json,map_analysis.png,collision_comparison.png}` | 场地、底盘、两种点云与真实碰撞截面对照 |
| `geometry/{candidates.json,overlay.png,validation.json}` | 一层的原始结果、覆盖和复现记录 |
| `vision/{orthomosaic.png,orthomosaic_raw.png,mask.png,quality.png,counts.png,source_ids.png}` | 真实地坪纹理、有效观测、覆盖强度、来源帧 |
| `vision/{frames.json,manifest.json,verification.json,landmark_check.png}` 和 `vision/{rgb,depth}/` | 时间、标定、优化位姿、逐帧图像与配准质量 |
| `ai/{result.json,comparison.png,verification.json}` 及 `ai/requests/` | AI 判读、叠加比较、原始请求/响应和输入图 |
| `review/bays.yaml` 及 `review-sources/` | 实际人工操作的存档与各层来源快照 |
| `validation/`、`full-test-final.log`、`evidence/browser.json` | 逐项导航验收、TF、净空、资源、网页与消费者验收 |
| `evidence/{gazebo.png,chassis.png,rviz.png,editor.png,editor-evidence.png}` | 真实桌面仿真与浏览器操作截图 |
| `evidence/navigation-and-bay-review.mp4` | 55 秒实录。前段同步显示 Gazebo/RViz 绕障和返回，后段用独立测试存档展示网页编辑与重载 |

同仓库的精简实测数据便于核对各次试验。原始数据库、模型请求体、帧图、中间构建和视频保存在获准的 XPS 运行目录。[实测数据摘要](20261124-site-acceptance.json)
