# WashBot 车辆定位与六个作业点交接

适用分支为 `feat/vehicle-localization-workpoints`，从上一阶段交付 `6b7a3a891abeacb9dba8bdc35e6f797e27481750` 派生。交付边界是给定车辆观测后得到六个带朝向、来源和局部有效性的底盘目标。XPS 桌面入口为 [车辆与作业点](http://127.0.0.1:8765/?view=vehicle&case=V13)。逐工况实测、失败记录与精度见[阶段 09–10 技术报告](../simulation/vehicle-localization-workpoints.md)。

后续仿真专项在 `feat/workpoint-tour-validation`，增加停车位搜索、完整访问顺序求解和三秒停稳执行。复现命令、原地图空间结果和实跑验收状态见本页末尾。

## 先在本机查看

工作树为 `/home/yuandong/work/washbot_real_to_sim`。在网页选择 V02 查看标准停车，选择 V11 和 V13 比较同一车姿旁的端部障碍，选择 V10 查看单视点遮挡。点击圆点或右侧 S1–E2 可见坐标、喷嘴距离、底盘净空与受阻原因。左侧可以独立开关真值、拟合轮廓、雷达和 footprint。网页中的工况下拉框切换已采集的观测，Gazebo 显示启动时选中的物理场景。“实时车辆与巡点”读取该物理场景的新扫描。上方“工位确认”保留原有人工编辑和保存功能。

```bash
cd /home/yuandong/work/washbot_real_to_sim
systemctl --user status washbot-vehicle-lab --no-pager
xdg-open 'http://127.0.0.1:8765/?view=vehicle&case=V13'
```

要切换桌面上的物理工况，先结束本次桌面演示，再在前台启动另一工况。Ctrl+C 会关闭这一组本地子进程。

```bash
systemctl --user stop washbot-vehicle-lab
scripts/site-lab vehicle-demo --test-bay --case V05
```

## 模块与数据流

| 模块 | 输入 → 输出 | 源码 |
|---|---|---|
| 工位与地图 | 当前人工工位文件、占据图 → 校验过的多边形、版本、文件哈希。显式测试模式绑定单独的 `sim_bay_01` | `src/washbot_mapping/washbot_mapping/semantic_bays.py`、`maps/site_vehicle/inputs.py` |
| 车辆语义 | BGR 图像 → `vehicle` 检测框与分数。有同步深度、外参和 map 位姿时可按可见点与工位相交关系关联 | `maps/site_vehicle/vision.py`、既有 `src/washbot_vehicle_detector/` |
| 仿真场景 | YAML 工况、工位与静态车辆几何 → Fortress 车身、四只车轮及其碰撞体；实验工具另读场景真值 | `src/carwash_sim/config/site_vehicles.yaml`、`src/carwash_sim/site/parked_vehicle.py`、`vehicle_fixture.cpp` |
| 雷达采集 | 实际 `/scan`、采样时刻的 `map ← laser` TF、空场扫描 → 分视点量程与 map 点集；同步留存真实全局 Costmap | `maps/site_vehicle/capture.py`、`src/carwash_sim/site/vehicle_trials.py` |
| 车身拟合 | 时间戳配准的扫描、空场栅格、工位和独立先验 → 中心、无向轴、长宽、四角、已观测段、估计段、残差与独立障碍格 | `src/washbot_mapping/washbot_mapping/vehicle_lidar.py` |
| 轮位与六点 | 车身拟合、可选轴参数或轮位观测、喷嘴参考变换 → 四只轮、四个侧点、两个端点、每点完整旋转 footprint | `src/washbot_mapping/washbot_mapping/vehicle_workpoints.py` |
| 局部有效性及读取 | 完整 footprint、车身、场地占据、未知和新增障碍 → 状态、净空、相交比例、最近障碍、原子存储与校验读取 | 同一模块的 `generate_workpoints`、`save_workpoints`、`load_workpoints` |
| 流程、评估与界面 | `VehiclePipeline.process` 串联感知和几何；独立评估器可访问真值。原网页和 RViz 显示观测与评价图层 | `maps/site_vehicle/{pipeline,evaluate,markers}.py`、`maps/site_review/vehicles.py`、`maps/site_review/web/vehicle.js`、`src/carwash_sim/site/vehicle_demo.py` |

车身取自工位内新增的雷达结构。配对扫描以两个栅格的量程差筛选新增回波，所在空场格须为已知自由；新记录同时校验测站原点与射线朝向。没有同站空场扫描时可从原图差分，并排除贴近原墙体的回波。对可见直线段分组，比较正交车面及视线对外缘的约束；现场方向仅用于接近同分的解释之间的选择。轮廓外有独立回波支持的格进入目标检查。仿真真值和实验用的车型配置只出现在场景控制与评估侧。B 组使用的普适先验独立保存于 `src/carwash_sim/config/vehicle_lidar.yaml`。

定位沿用 AMCL 的 `map → odom`、EKF 的 `odom → base_footprint` 和归档静态 TF。新增车辆会在仿真激光高度遮挡射线并进入 Nav2 的 obstacle layer。原始 PGM、实机 footprint 配置、P6 参数和安全限制沿用原版本。本模块没有 Nav2 Action 客户端或作业速度发布器。

## 接口契约

所有几何量在局部 `map` 中，以米和弧度表示，逆时针角度为正，Z 向上。车体原点为几何中心，局部 +X 选长轴在 `[-π/2, π/2)` 的代表，+Y 为左法向。方向在模 π 意义下等价。车身 B 组轮廓沿 `(+X,+Y)、(+X,−Y)、(−X,−Y)、(−X,+Y)` 环绕；真值的四角使用其模型自身的环绕顺序。跨源比较应对几何图形或按特征匹配。栅格图像列向右、行向下，`OccupancyMap` 负责原点、分辨率和旋转。轮位均为轮中心的地面 XY 投影。

| 接口 | 关键约定 |
|---|---|
| `load_confirmed_bays(path,map_yaml)` | 检查 `confirmation_status=confirmed`、确认时间、各工位状态及 YAML/PGM 的 SHA256。返回按 ID 索引的 `polygon,center,yaw,coverage` 等。交付时现场仍为 pending 第 0 版。测试文件另有作用域、ID、版本和哈希。 |
| `OnnxVehicleDetector.detect(bgr)` | 原分辨率 uint8 BGR，返回 `detections[].bbox` 左上/右下原图像素与 `score`。沿用 0.40 候选阈值，0.90 为菜单 6 业务阈值。`associate_bays` 需要同帧的已注册深度、内参、光学坐标到 base/map 变换。 |
| `VehicleConfirmation` | 沿用菜单 6 的同工位、同一车辆、静止且新鲜的连续 30 s、置信度至少 0.90 契约。超过 0.8 s 的观测缺口会中断累计。源码与正负例复现方法见[视觉接口说明](../../maps/site_vehicle/VISION.md)。 |
| `fit_vehicle(observation,bay,grid,prior)` | 输入 map 绑定的 `scans[]`，包含原量程、有效束索引、map 下原点与回波，允许同站的空场量程。返回车身或 None。记录 `vehicle_id,bay_id,stamp_ns,center_m,yaw_rad,length_m,width_m,corners_m,faces,observed_points_m,dimension_sources,fit_residual_m,fit_quality`。几何候选保留 `semantic_class_status`。同一静止目标方可合并独立视点。 |
| 轮位输入和输出 | `wheel_observations[]` 可提供同车测得的 `position_m,source`。可选 `axle_geometry` 包含 `wheelbase_m,track_m,source`，非对称情形可提供车体局部 `axle_x_m` 和定向 `axis_yaw_rad`。方向未知时保留轴位两种假设。输出 `vehicle.wheels[]` 逐轮标 `observed/estimated/unknown`。此次 B 组全部为 estimated。 |
| `generate_workpoints(vehicle,grid,context,config,obstacles)` | 空车输出空列表。有车时固定生成 S1、S2、S3、S4、E1、E2。前四项对应 (−X,+Y)、(+X,+Y)、(−X,−Y)、(+X,−Y) 轮，E1/E2 对应 ±X 端。ID 只用于引用。异向轴位且无法消歧的侧点保留候选姿态与 unknown。 |
| 局部状态 | `blocked` 有车身、静态占据格、独立障碍接触或作业距离/朝向冲突；`unknown` 含未知、图外或缺失支持目标面的尺寸信息；渐进证据可与接触同时出现，接触优先。`clearance_m` 为到已建模实体的最小欧氏间距。工位外的已知自由地面可以承载底盘。 |
| `load_workpoints(path,map_yaml,bays_path)` | 验证 schema、地图及工位哈希、修订号、工位和车辆 ID、每个点的身份、有限姿态及计数。现场默认拒绝仿真工位；仿真消费者须显式传 `allow_simulation_fixture=True`。返回整份结构化文档。 |

车体变换为 `p_map = center + R(yaw) × p_vehicle`。沿相应外法向 n 在车身外皮取喷嘴位置 `surface + d × n`。底盘朝向使喷嘴轴指向特征，底盘中心为喷嘴位置减去旋转后的机构偏移。独立配置 `src/carwash_sim/config/vehicle_workpoints.yaml` 使用仿真参考偏移 (0.18,0) m、喷嘴沿底盘 +X、喷嘴距外皮 0.37 m，所得底盘距车身 0.55 m 对应原菜单 6 的工作几何。自该配置读取 Nav2 两层一致的 0.40 × 0.40 m footprint。实际喷嘴变换待实机测量。

缺少轴参数时沿用 `washbot_decision.rectangle_wheel_stops.rectangle_to_wheel_stops` 的轴距、轮距估计，分别为限定在 [1.8,3.4] m 的 0.55×车长和限定在 [1.2,2.0] m 的 0.85×车宽。菜单 6 已有目标生成接口接受车长 2.5–5.5 m、车宽 1.2–2.5 m 及至少 1.5 m 且小于车长的轴距，超出范围会返回明确错误。四轮及两端沿用 `washbot_debug_control.dual_bay_core.service_targets` 的特征定义。历史 `washbot_sight.geometry.wheel_stop_localizer` 和 `dual_bay_observations.observed_wheels` 需要带轮标签及新鲜采集证据的点云。归档的历史累计点缺少本车新观测身份，当前仿真只提供二维量程。

在工作树根目录运行以下最小示例。读取器独立于网页、浏览器和 Gazebo。将两个测试文件路径替换成绑定同一现场工位的结果与 `review/bays.yaml`，并去掉测试标志，即为下一阶段正式读取方式。

```bash
source /opt/ros/humble/setup.bash
source install_v2/local_setup.bash
/usr/bin/python3 - <<'PY'
from pathlib import Path
from washbot_mapping.vehicle_workpoints import load_workpoints
root = Path("site_runs/20261124_site_v1/vehicle")
snapshot = load_workpoints(root/"cases/V13/workpoints.B.json",
    "maps/real_world/20261124_site_v1/occupancy/map.yaml",
    root/"test_bay.yaml", allow_simulation_fixture=True)
for p in snapshot["workpoints"]:
    print(p["id"], p["target_pose"], p["status"], p["reason"], p["clearance_m"])
PY
```

也可独立计算车身、轮位和作业点。下例沿用上面的工作目录和 Python 环境，仅使用 B 组输入。

```python
from pathlib import Path
from maps.site_vehicle.inputs import get_json
from maps.site_vehicle.pipeline import VehiclePipeline
from washbot_mapping.vehicle_lidar import fit_vehicle, independent_obstacles
from washbot_mapping.vehicle_workpoints import generate_workpoints

site = Path("maps/real_world/20261124_site_v1")
run = Path("site_runs/20261124_site_v1")
lab = VehiclePipeline(site, run, test_bay=True)
obs = get_json(run/"vehicle/cases/V13/observation.json")
car = fit_vehicle(obs, lab.bay, lab.grid, lab.prior)
solids = independent_obstacles(obs, car, lab.grid)
bound = dict(lab.context, stamp_ns=obs["stamp_ns"], observation_id=obs["observation_id"])
result = generate_workpoints(car, lab.grid, bound, lab.config, solids)
print(result["vehicle"]["wheels"], result["summary"])
```

文件采用 JSON，为 YAML 1.2 子集。顶层含 `schema_version,algorithm_version,frame_id,map_id,map_checksums,bay_id,bay_revision,bay_sha256,bay_source,vehicle_id,observation_id,stamp_ns,generated_at,parameters,summary`。每个作业点区分 `feature_position_m`、车身作用点 `body_surface_m`、`nozzle_position_m` 及 `target_pose{x,y,yaw}`，保留 `footprint_m,working_distance_m,feature_distance_m,clearances_m,coverage,surface_evidence,source,reasons`。无障碍类别的净空为 null。保存使用同目录临时文件和原子替换。仿真 `stamp_ns` 属于采集 ROS 时钟，各固定测站同时保存独立的 `clock_session`。三视点快照的顶层时间指最后一份输入。 `generated_at` 为 UTC 壁钟。

## 从私库重新部署

下例针对已经配置 ROS 2 Humble 及 Gazebo Fortress 软件源的 Ubuntu 22.04 x86_64。XPS 已有编译与推理环境，直接复用。对于新的开发机，在有私库权限的会话执行以下命令。

```bash
set -e
umask 077
sudo apt-get install git git-lfs gh build-essential cmake pkg-config libprotobuf-dev \
  libignition-transport11-dev libignition-msgs8-dev libignition-gazebo6-plugins \
  ros-humble-ros-gz ros-humble-nav2-bringup ros-humble-navigation2 \
  ros-humble-robot-localization ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-xacro python3-colcon-common-extensions python3-yaml python3-numpy \
  python3-opencv python3-scipy python3-pytest python3-venv ffmpeg
gh auth status -h github.com
gh auth setup-git -h github.com
GIT_LFS_SKIP_SMUDGE=1 git clone --branch feat/vehicle-localization-workpoints \
  https://github.com/Aatrox114/washbot_ros2.git washbot_real_to_sim
cd washbot_real_to_sim
git lfs install --local
git lfs pull
git lfs fsck
git rev-parse 'washbot-offline-sim-20261125^{commit}'
(cd maps/real_world/20261124_site_v1 && sha256sum --strict -c SHA256SUMS)
echo 'd13a98177a7efaba17641afa7bb27d559057556a5cca6952ca92e6c190f6343a  src/washbot_vehicle_detector/models/vehicle_pruned.onnx' | sha256sum -c -
scripts/site-lab build
```

正式离线标签应解析为 `914ce94671eb07c5b9b3cc458e9ddefc7e7a89e0`。本阶段 CPU 使用仓库已跟踪的单类 ONNX。 `washbot_sight` 的两个大型语义模型由 LFS 管理。需要完整历史建图环境时，沿用[固定外部雷达提交和数据库分卷恢复命令](../simulation/offline-baseline-20261125.md)。本阶段定位、六点与场景回放直接读取归档占据图；本机使用已有正射产物。新机若只复现 09–10，原网页也能在仅有 2.5D 图层和几何工位的条件下运行。

建立隔离视觉环境及浏览器，或分别指定既有解释器。XPS 的 `scripts/site-lab` 默认选择已有的两套解释器，工作副本使用 `install_v2`。如需在新机复现所有视觉组，按[视觉数据清单](../../maps/site_vehicle/VISION.md)提供已获准的现场留出图和视频；公开 COCO 子集可按固定哈希下载。缺少对应资产的组在结果文件中记录 BLOCKED。

```bash
/usr/bin/python3 -m venv .venv-vehicle
.venv-vehicle/bin/pip install numpy==1.24.4 opencv-python-headless==4.10.0.84 \
    onnxruntime==1.19.2 PyYAML==6.0.2 pytest==7.4.4 playwright==1.61.0
export WASHBOT_VISION_PYTHON="$PWD/.venv-vehicle/bin/python"
export WASHBOT_BROWSER_PYTHON="$WASHBOT_VISION_PYTHON"
"$WASHBOT_BROWSER_PYTHON" -m playwright install chromium
scripts/site-lab vehicle-vision --download-public
```

**从实测数据复算**。Git 中的小型证据包包含固定雷达观测、空场对应量程、独立场景真值、每站 Costmap 记录、测试工位及一个实际六点文件。将其解压到新目录，避免覆盖正在使用的现场结果。

```bash
mkdir -p "$PWD/site_runs"
export WASHBOT_RUN="$(mktemp -d "$PWD/site_runs/vehicle-replay-XXXXXXXX")"
tar -xzf docs/simulation/evidence/20261126-vehicle-observations.tar.gz -C "$WASHBOT_RUN"
scripts/site-lab map
scripts/site-lab vehicle-evaluate
scripts/site-lab web --port 8766
# 浏览器打开 http://127.0.0.1:8766/?view=vehicle&case=V13
```

**从物理仿真重新采集**。回到默认运行目录或选择另一个派生资产目录。首次运行时生成占据图和工位派生资产。以下入口默认只使用本机 DDS 域 87，传感器验收另起本机域 88。可通过 `WASHBOT_DOMAIN` 和 `WASHBOT_TEST_DOMAIN` 指定互异的空闲域。完成构建后再采集，使已安装的场景控制程序在整个采集期间可用。

```bash
unset WASHBOT_RUN
scripts/site-lab map
scripts/site-lab geometry
scripts/site-lab vehicle-capture --test-bay
scripts/site-lab vehicle-evaluate
scripts/site-lab vehicle-demo --test-bay --case V13
```

`vehicle-capture` 从相同空场地图分别启动三个已知自由的固定底盘初始位置，各自通过 AMCL/EKF 获取雷达位姿。车辆在每个窗口保持静止。场景在每轮移除车与独立障碍后采空场，再插入工况采当前扫描与 Costmap。保留 `vehicle/captures/<UTC>/<工况>/<测站>/` 原始文件。构建不涉及真实控制包启动。已有本机仿真占用同一域时可结束所属演示会话，或另用独立域、运行目录及网页端口。无桌面可加 `--headless`。

**独立调用与自动化验收**。下面是互相可单独运行的入口，采样命令需要正在运行的本地仿真。 `vehicle-test` 执行单测、A/B 评估、真实图像推理和实际浏览器操作；缺少采集时自动获取，`--recapture` 强制重采。 `review-test` 使用独立的人工确认测试副本。

```bash
run=site_runs/20261124_site_v1
scripts/site-lab vehicle-observe --out "$run/vehicle/manual-scan.json"
scripts/site-lab vehicle-locate --test-bay \
  --observation "$run/vehicle/cases/V13/observation.json" --out "$run/vehicle/example.json"
scripts/site-lab vehicle-vision
scripts/site-lab vehicle-web-test
scripts/site-lab vehicle-test --recapture
scripts/site-lab review-test
```

已有现场确认后，`vehicle-locate` 可移除 `--test-bay` 并指定 `--bay-id bay_01`。这时会绑定现场修订号与哈希。重确认工位后应以新版边界重新计算。仅使用网页时运行 `scripts/site-lab web`，无需启动仿真。RViz 默认显示 `/vehicle/workpoints_markers`，桌面例中的 V13 为三个真实采集的仿真视点；`/vehicle/live_markers` 单独显示实时单站估计；`/vehicle/truth_markers` 独立显示模拟器读回的参考几何。实时扫描超过五秒没有壁钟更新时，网页显示离线。

在「工位确认」选择工位和车辆雷达观测，点击「框选边界」并在地图上拖出矩形。松手后会按当前边界拟合车辆并预览六点。可用角点和旋转圆柄微调，然后点击「预览六点」重算。右侧列出各点状态及受阻或未知原因。

在「编辑」模式拖动作业点圆标。系统沿该点对应的车身面查找最靠近拖放位置的有效底盘位姿，保留喷嘴到车身面的法向距离并对准原作用点。整块旋转底盘轮廓须通过现有车身、占据栅格和独立障碍检查。找不到有效落点时保留当前点位。点击「确认并保存」会将当前点位一起保存到 `review/workpoints/<工况>/<工位>.json`。在已确认工位上调整点位会立即保存。修改边界后需重新计算。路线连通性由 Nav2 独立验证。

原场地图可在「生成方式」选「跟随工位框规划」，也可通过 `?observation=V07&layout=1` 直接打开。框选使用橙色几何工位的纵横轴，原图纵轴约为 10.25°。该模式用工况的车辆尺寸和工位框的中心、朝向规划泊车。重画、拖动或旋转工位框后会重算六点。

规划车身须全在已知自由区。底盘 footprint 各边按巡点配置留 0.01 m 加边。四个侧点使用巡点仿真的左侧喷嘴，底盘沿车身纵向平行停靠，喷嘴垂直指向车侧的轮胎范围。侧点优先选距车身最近的合格落点，下限由加边底盘的侧缘、喷嘴偏移和四分之一格分辨率计算。所有候选都检查完整底盘轮廓。端点的喷嘴距车身 37 cm，沿端面移动最多一个喷嘴作业距离。V07 在原图中心 `(0.95, 0.50)`、朝向约 10.25° 时，四个侧点的喷嘴距车身约 4.3 cm，六点均通过局部净空检查。确认后的规划点保存到 `review/planned-workpoints/<工况>/<工位>.json`。

规划页上的 S1–S4 箭头表示喷嘴方向，指向车侧。E2 沿车身纵轴朝向车端，可在原有端面范围内横向寻找合格落点。

## 下一阶段接手位置

1. 用正式读取接口绑定最新的人工工位、同车观测与地图。先做时间有效性和语义在位判断。现有图像与雷达独立验证，实机需补同一工位的同步连续样本。
2. 对当前有效的候选姿态做 Nav2 路径查询，在动态 Costmap 上验证全路径、姿态约束和净空。此处的 `valid` 只说明目标位姿的局部几何有效。
3. 以经过路径验证的候选组成成本矩阵，再做访问顺序选择。工位、轮位、特征 ID 都应与观测版本绑定，目标文件只存空间几何。
4. 由下一阶段执行模块发送 Nav2 目标并处理失败、取消和重新定位。由带时间证据的停稳检测执行每点连续 10 s，随后进入相应策略和返回现场确认过的 HOME。
5. 先验收单工位整车闭环，再增加双工位仲裁、占用状态和重试。实机上线前需测量喷嘴安装与作业距离，验证真实轮位、底盘参数、定位与碰撞情况，再接入 RDK。

## 已知边界

- 地图已观测约 29.64 m²，未知 22,045 格。单个几何工位宽 2.665 m，多数工况仅有零到一个局部有效点。工位确认不能改变地图覆盖。
- 旧正射跨帧纹理偏差 P95 约 0.725 m。旧 AI 指出局部白带和排水篦，四角证据不足。现场确认仍为 pending，本轮演示和验收均明确标注测试工位。
- 物理车辆为可配置静态几何，无真实车型 CAD。多视点来自独立初始化的静止场景，车面与地图均比真实停车环境规整。底盘为近似差速模型。
- 真实图像完成 CPU 推理；真实车辆持续 30 s 的工位记录、视觉与雷达同车融合、实际喷嘴外参、实车四轮测量及 RDK X5 部署验收仍待完成。单侧观测时，未见端面及依赖它的目标会降低为证据不足。

## 仿真六点巡航专项

### 原地图停车分析

设计基准采用库存 V07 乘用车，尺寸 4.15 × 1.78 m。上一轮 V17 小车的退出日志记录了 `vehicle_geometry_out_of_range`，退出前的实时文件包含约 4.60 × 1.20 m 的拟合和一个局部有效点。该车长来自 4.60 m 先验。用归档 V07 的实际仿真扫描复算，三个单站分别都使用 4.60 m 先验，中心误差约 0.225–0.227 m。合并三个固定站后估计 4.1494 × 1.7801 m，中心误差 0.0020 m，朝向误差 0.016°，观察到约 62.6% 周长。实时软件拒绝超出接口范围的拟合时保留原轮廓和错误原因，执行器在六点未满足时报告失败。

对原地图按 0.05 m 网格、3° 间隔枚举中心与朝向。车身矩形与占据格的分离轴筛选先排除不可停车姿态。对每个朝向保留作业点局部可放置数量和边界距离排序靠前的候选，再以完整旋转 footprint 核算六点。通行检测把车身和所有非自由格作为障碍，以底盘外接圆、额外 padding 及栅格误差构成保守扫掠距离场。相同连通分量只支持几何连通结论。实际执行还需要 Nav2 路径查询。

100%、95% 和 90% 的尺度分别筛过约 203 万网格姿态，进入精确比较的候选有 158、172、194 个。三组的最高局部有效数都是 4，同一保守扫掠连通区内分别最多覆盖所选方案的 2、4、4 点。采用正常尺寸的最佳比较姿态时，车身距已建模静态障碍约 0.009 m。S1、S2 的完整 footprint 涉及未知格。沿这两处法向，从车皮至首个非自由格的距离分别约 0.163 和 0.063 m；停靠所需 0.760 m，对应缺口约 0.598 和 0.698 m。提供任意朝向的原地转向空间需要约 0.847 m，对应缺口约 0.684 和 0.784 m。该缺口包括未知覆盖，不能解释为需要实际移动相同距离的墙。此结论适用于报告中的采样和尺寸范围。完整数值、目标坐标、朝向及逐点证据见[停车搜索与归档复算](../simulation/evidence/20261127-workpoint-tour-layout.json)。

| 项目 | 原场地基准 V07 | 原场地优化比较 | 独立标准工位 |
|---|---|---|---|
| 工位中心 (m) | (1.407, 0.585) | (1.200, 0.950) | (0, 0) |
| 工位尺寸 (m) | 6.000 × 2.665 | 4.35 × 1.98 的车辆关联范围 | 5.60 × 3.00 |
| 工位与泊车朝向 | 10.25° | 12.00° | 0° |
| 车辆位置及尺寸 | 工位中心，4.15 × 1.78 m | 工位中心，4.15 × 1.78 m | 工位中心，4.15 × 1.78 m |
| 膨胀半径与衰减 | 0.55 m / 3.0 | 0.55 m / 3.0 | 0.55 m / 3.0 |
| footprint 与额外 padding | 0.40 × 0.40 m / 0.010 m | 同左 | 同左 |
| 局部有效点 | 1/6，归档扫描复算 | 4/6，设计车身核算及两站实测复算 | 6/6，四站雷达实测 |
| 路径连通 | 原 V07 脚本曾到达 E1 | 2/6 同属保守扫掠分量 | 三轮 Nav2 各通过 36/36 条有向查询 |
| 实际完成点数 | 本机旧日志显示 1/6 | 未启动巡航 | 三轮各完成 6/6 |
| 单点停留 | 3 s | 3 s | 3 s |
| 整轮轨迹长度、净空、耗时与碰撞 | 无完整一轮证据 | 未形成完整路径 | 15.30–15.37 m，保守净空约 0.044–0.050 m，92.13–94.18 s，碰撞 0 |

窄通道演示旧开关曾采用 0.35 m 膨胀及 0.005 m padding。新专项两个场景统一以 0.55 m、3.0、0.010 m 为基准。5% 和 10%缩尺仅用于原地图敏感性分析，两个实跑入口使用同一正常尺寸车。底盘 +X 前进，喷头沿 +Y；仿真参考偏移为 (0, 0.18) m，作业距离为 0.37 m。原地图和人工工位文件在开始和结束均按 SHA256 校验。

### 启动和读证据

在可运行桌面 ROS 2 的工作树终端执行以下入口。本机工作树位于 `/home/d/wash/src/washbot_real_to_sim`。如果 EKF 依赖来自解包的 Humble 软件包，通过 `WASHBOT_ROS_DEPS` 指向它。

```zsh
export PYTHONNOUSERSITE=1 WASHBOT_DOMAIN=90 WASHBOT_TEST_DOMAIN=91
export WASHBOT_ROS_DEPS="$PWD/site_runs/ros-deps-W8ih61N3"
scripts/site-lab workpoints-design
scripts/site-lab workpoints-test --scenario site --runs 1
scripts/site-lab workpoints-test --scenario standard
scripts/site-lab workpoints-demo --scenario standard --port 8767
```

标准工位生成独立的 12 × 10 m 合成地图、外墙和黄色车位线，保持原档案的底盘、传感器外参与 EKF。测试前从四个固定测站分别实际采集空场与有车 LaserScan，读取单独 AMCL 会话中的 map TF，并保存机器人 Costmap 和 Gazebo 几何真值。执行目标由合并扫描重新拟合，写入 `workpoints.B.json`，在启动时经 `load_workpoints()` 校验地图和工位绑定。场景哈希确保采集和运行采用同一静止车身布置。Nav2 的代价地图使用独立 topic 里的激光拟合车身掩膜，原占据图继续供 AMCL 使用。两层实时障碍堆栈继续使用 `/scan`，路径执行时保留 Nav2 的在线重规划。

执行器查询起点至六点和点间的 36 条有向边，对每条返回的路径采样并计算全方向转向所需的净空。搜索六点的全排列并最小化 Nav2 路径总长度，同长度优先沿车辆周边连续访问。Nav2 Action 成功后，从连续实际里程计确认静止开始累计 3 s；完成后自动派发下一站。某站失效、规划不可行、Action 失败或到站后未能停稳都写明状态。标准场地的离线 NavFn 对照得到 E1 → S2 → S1 → E2 → S3 → S4，总长度约 16.48 m、保守最小扫掠净空 0.115 m。实际运行会用该次 Costmap 和观测重算顺序。

`site_runs/20261124_site_v1/workpoint-tour/` 下按运行生成独立目录。`vehicle/cases/V18/` 存放观测、真值、误差和六点。`trial-*/vehicle/live/tour-result.json` 保存规划边、导航发出时间、到达真值、停稳起止和下一发出时刻；`telemetry.jsonl.gz` 保存 Gazebo 位姿、实际速度及接触记录。执行验收同时检查实际轨迹、每站到达误差、三秒静止窗口和车体及轮组接触。标准桌面演示默认录制 `tour-desktop.mp4`，需要 X11 和 Pillow；允许用 `--no-video` 单独诊断启动。网页显示原工位、优化工位、预计顺序、实际轨迹和停留倒计时，桌面打开 [实时巡点](http://127.0.0.1:8767/?view=vehicle&case=live)。

本机三轮标准工位实跑顺序均为 E1 → S2 → S1 → E2 → S3 → S4，18 次连续静止窗口为 3.000–3.056 s。四站合并雷达估计车身 4.1442 × 1.7803 m，覆盖约 99.7% 周长，轮廓 IoU 0.9983。原地图优化位的诊断采集在第三站遇到 Nav2 行为服务生命周期超时，已采到的两站可独立复算。S3、S4、E1、E2 有效，S1、S2 涉及未知格及未观测车面。恢复原地图后的 V17 实时场景，E1 单点 Nav2 只读查路成功，路径约 1.10 m。逐站到达记录、停稳起止时间及两站失败证据见[实际运行记录](../simulation/evidence/20261127-workpoint-tour-runs.json)。

桌面恢复原地图时中止了标准工位演示。保留的 `standard-9q8gnlf9/tour-desktop.mp4` 约 75.3 s，记录至已完成四点、正在导航 S3。完整三轮的运动证据来自 Gazebo 物理仿真遥测。

| 检查 | 本次证据 |
|---|---|
| A01 原始地图保护 | PASS。归档清单与人工工位文件校验一致。RTAB 数据库本体未出现在当前检出。 |
| A02 工位重新规划 | PASS。保留原图分辨率、原点、自由区、未知区和障碍。留档正常尺寸车最佳比较位姿。 |
| A03 车辆定位 | PASS（标准工位四站雷达）；原地图优化位有两站实测记录。 |
| A04–A05 六点生成及局部有效 | PASS（标准工位 6/6）。原地图优化姿态为 4/6。 |
| A06 实时 Nav2 连通性 | PASS（标准工位三轮，各验证 36 条有向边）；原地图优化位未得到六点顺序。 |
| A07–A10 仿真连续运动、停稳、切换和碰撞 | PASS（标准工位）。三轮均有实际到站位姿、连续 3 s 静止、自动切换与零接触证据。 |
| A11 参数调整 | PASS。标准工位和原场地使用共同配置，缩尺只用于分析。 |
| A12 三轮独立运行及视频 | 三轮运行 PASS；完整桌面视频 PARTIAL。 |
