# WashBot 原场 V07 工位编辑与六点巡航

桌面验证目录为 `/home/d/wash/src2/washbot_v07_editor`，使用原场地图 `maps/real_world/20261124_site_v1` 和人工确认的第 14 版 V07 工位。这个独立仓库以源码提交 `9b13b3e8deb4c852ac91d3cf9d177803740e8027` 为基线，并带有该版工位框和六个作业点。所有启动命令都在各自检出的仓库根目录执行。[原场地图说明](maps/real_world/20261124_site_v1/README.md) · [第 14 版工位和作业点](docs/simulation/fixtures/confirmed-v07/review)
传上去的是 /home/d/wash/src2/washbot_v07_editor 里的代码，取自 feat/dj-1128 分支的 9b13b3e 提交。新仓库还带了这个目录里保存的第 14 版 V07 工位和六个作业


Private main verified at 872b4261ea5c6a7af5af2756c6f45ab721d4e35c
已把代码、原场地图和第 14 版 V07 工位及六个作业点推到你的私有仓库 jiedong01/washbot-v07-reproduction，分支为 main，提交为 872b426。新仓库

README 写明了在 /home/d/wash/src2/washbot_v07_editor 下如何启动 8768 框选页和 8769 Gazebo 巡航、运行后会看到什么，以及新检出如何编译和导入工位数据。查看 README

初版复现使用 Nav2 NavFn（A*）做全局规划。初版独立检出复跑通过，六站各停满 5 秒，最终回到 HOME，零碰撞。

`dynamic-roadmap` 分支使用 Dynamic Roadmap 做全局规划，由 Regulated Pure Pursuit 跟踪。规划器在出发前建立路网，根据雷达代价格的变化更新相关路段。切到这个分支后，先运行 `./scripts/site-lab build` 安装新的 Nav2 插件。

原远程 feat/dj-1128 在操作前后均指向 9b13b3e。本次只推送了你的新仓库

## 已准备好的演示电脑

### 8768 手动框选与保存

在桌面终端运行。[启动入口](scripts/site-lab)

```bash
cd /home/d/wash/src2/washbot_v07_editor
./scripts/site-lab web --port 8768
```

在「工位确认」选择 V07 和「跟随工位框规划」。点「框选边界」，在地图上拖出工位框，规划车身和六个作业点随之重算。切到「编辑」可单独拖点。点「确认并保存」后，在「车辆与作业点」选择 V07，即可看到保存的边界和六点。[打开 8768 工位确认](http://127.0.0.1:8768/?observation=V07&layout=1) · [网页后台](maps/site_review/server.py)

| 地图标记 | 含义 |
| --- | --- |
| 橙色粗虚线框 | 原场地图中的候选工位，提供框选的纵横轴方向 |
| 紫色框 | 手动框选并可确认保存的工位边界 |
| 浅蓝色半透明框 | V07 规划车身，切到「雷达定位」时显示雷达拟合车身 |
| 作业点旁的小框 | 机器人停在该点时的底盘占用范围，绿色有效、红色受阻、橙黄色未知 |

### 8769 Gazebo、RViz 和实时巡航

另开一个桌面终端，进入同一目录。下面是本次在 X11 桌面上验证的启动命令。该机的补充 ROS 依赖放在 `WASHBOT_ROS_DEPS` 所指目录。

```bash
cd /home/d/wash/src2/washbot_v07_editor
WASHBOT_DOMAIN=100 \
WASHBOT_ROS_DEPS=/home/d/wash/src/washbot_real_to_sim/site_runs/ros-deps-W8ih61N3 \
PYTHONNOUSERSITE=1 QT_QPA_PLATFORM=xcb \
./scripts/site-lab workpoints-demo --scenario confirmed --no-video --port 8769
```

启动会读取当时最新保存的 V07 工位和六点，打开 Gazebo、RViz 和默认浏览器里的实时巡航页。机器人执行 **HOME → E1 → S2 → S1 → E2 → S3 → S4 → HOME**。六站各停稳 5 秒，S4 完成后沿车头外侧直接回 HOME。行驶时的紫色虚线显示当前路段的最新计划，蓝色实线是 Gazebo 实际轨迹，完成后显示「已返回 HOME · 6/6」。改动工位并保存后，重新启动巡航即可读入新版本。[打开 8769 实时巡航](http://127.0.0.1:8769/?view=vehicle&case=live) · [巡航编排](src/carwash_sim/config/workpoint_tour.yaml)

如果本机已通过对应的 systemd 用户服务启动，用下列命令重开网页或重跑巡航。直接运行终端命令时，对应端口须空闲。

```bash
systemctl --user restart washbot-original-map-layout-web.service
systemctl --user restart washbot-v07-confirmed-tour.service
```

## 在新检出中复现

在装有 ROS 2 Humble 的 Ubuntu 22.04 桌面上使用 Gazebo Fortress、Nav2 和 RViz 2。本次验证使用 Ubuntu 22.04.5、Gazebo Sim 6.16.0 和 Nav2 1.1.20。已有 Humble 软件源的机器可按需安装这些依赖。

```bash
sudo apt install \
  build-essential cmake pkg-config git git-lfs \
  python3-colcon-common-extensions python3-numpy python3-opencv python3-scipy python3-yaml \
  ignition-fortress libignition-transport11-dev libignition-msgs8-dev libprotobuf-dev libboost-dev \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-regulated-pure-pursuit-controller \
  ros-humble-ros-gz-bridge ros-humble-ros-gz-interfaces ros-humble-robot-state-publisher \
  ros-humble-robot-localization ros-humble-xacro ros-humble-rviz2
```

```bash
git lfs install
git clone --branch dynamic-roadmap git@github.com:jiedong01/washbot-v07-reproduction.git
cd washbot-v07-reproduction

export PYTHONNOUSERSITE=1
./scripts/site-lab build
./scripts/site-lab map
./scripts/site-lab geometry

# 从新检出首次启动网页或巡航前，导入已验收的第 14 版。
run_dir=site_runs/20261124_site_v1
if [ ! -e "$run_dir/review" ]; then
  cp -R docs/simulation/fixtures/confirmed-v07/review "$run_dir/review"
fi
```

`build`、`map` 和 `geometry` 分别生成 `install_v2`、仿真场景及网页底图、候选工位。样例导入后继续在当前检出的根目录运行上述两个入口。ROS 依赖都已装进 Humble 时，巡航可用下面的命令。在同一台电脑同时验证另一份检出时，为它设置空闲的端口和另一 ROS 域。

```bash
# 终端 1
./scripts/site-lab web --port 8768

# 终端 2，位于同一个仓库根目录
WASHBOT_DOMAIN=100 PYTHONNOUSERSITE=1 QT_QPA_PLATFORM=xcb \
./scripts/site-lab workpoints-demo --scenario confirmed --no-video --port 8769
```

两个保存文件是 `site_runs/20261124_site_v1/review/bays.yaml` 和 `site_runs/20261124_site_v1/review/planned-workpoints/V07/bay_01.json`。两个文件的版本和校验和必须匹配。网页会把后续人工保存写入这一对本机文件。

## 巡航实际生效的规划器和控制器

| 职责 | Nav2 插件及有效参数 |
| --- | --- |
| 全局路径规划 | `/planner_server` 的 `GridBased`，插件 `carwash_sim::DynamicRoadmap`。规划器复用预建路网，通过代价格到路段的索引更新受阻边，再按 5 mm 代价格微调窄通道的折点。雷达确认空闲后，对应路段可以恢复。 |
| 局部路径跟踪 | `/controller_server` 的 `FollowPath`，插件 `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`。期望线速度 `0.30 m/s`，前视距离 `0.15 m`，控制频率 `20 Hz`，启用碰撞检测。到达判定使用 `SimpleGoalChecker`，位置容差 `0.15 m`，朝向容差 `0.15 rad`。 |
| 六点顺序和停留 | `WorkpointTour` 按 YAML 中的固定顺序发目标，先用 `ComputePathToPose` 逐段验证计划，再用 `NavigateToPose` 执行。每站从连续静止里程计开始计 5 秒。 |

确认工位场景使用 **24 cm × 18 cm** 的仿真底盘和 **5 mm** 的导航栅格。局部碰撞检查使用矩形底盘及 1 cm 外扩；全局规划用包住底盘转动范围的轮廓。两张代价地图均使用包含规划车身的 `/workpoint_map`。本场景的 `map → odom` 由 Gazebo 真值位姿和里程计计算。[启动时覆盖参数](src/carwash_sim/launch/site.launch.py) · [巡航逻辑](src/carwash_sim/site/workpoint_tour.py) · [巡航参数](src/carwash_sim/config/workpoint_tour.yaml)

运行期间可以从桌面终端在同一个仓库根目录读回插件。将域号设成实际巡航所用的值。

```bash
export WASHBOT_DOMAIN=100 PYTHONNOUSERSITE=1
./scripts/site-lab ros param get /planner_server GridBased.plugin
./scripts/site-lab ros param get /controller_server FollowPath.plugin
```

每轮启动都会写出 `site_runs/20261124_site_v1/workpoint-tour/confirmed-*/sim/navigation.yaml`，其中包含完整的有效参数。

## 桌面复现结果

2026-11-29 在原场地图第 14 版 V07 工位跑完整圈，验收为 **PASS**。六站静止区间为 **5.032–5.040 秒**，S4 到 HOME 按 Gazebo 位置采样累积 **约 1.735 m**，碰撞记录 **0 次**。用独立临时副本在 Edge 实测了重新框选、拖动 S1、确认保存，以及车辆页读回边界和六点。

本轮运行目录为 `site_runs/20261124_site_v1/workpoint-tour/confirmed-m7w5gd6o/`。其中 `vehicle/live/tour-result.json` 保存路线、到达误差、每站停留和验收结论，`vehicle/live/telemetry.jsonl.gz` 保存 Gazebo 位姿、里程计和接触记录。再次运行时，终端的 `Simulation evidence` 行会打印该轮新目录。

Dynamic Roadmap 在独立检出中使用同一张原图和仓库自带的第 14 版工位复测通过。六站各停稳 5 秒，S4 返程实走约 1.74 m，碰撞记录为 0。无界面验收入口为 `./scripts/site-lab workpoints-test --scenario confirmed --runs 1`。

---

<details>
<summary>其他 WashBot ROS 2 工作区用法</summary>

在已部署的 RDK X5 上，从正式入口打开调试菜单：

```bash
cd /home/sunrise/ros2_ws
src/washbot_debug_control/scripts/debug-v2
```

入口加载本工作区的 `install_v2`。用 `src/washbot_debug_control/scripts/debug-v2 list` 查看该版本登记的功能。根目录 `debug.sh` 转发到同一入口。项目开发规范见 [AGENTS.md](AGENTS.md)。
打开菜单不会启动 ROS 节点或运动。设备联机、标定及真实运动仍需完成相应现场验收。
历史 Bash 仅保存在 Git 历史与外部恢复备份中。

本仓库用于洗车机器人算法与上位机软件开发，当前主要包含：

- 洗车机器人 Gazebo / ROS2 仿真环境
- 机器人 URDF / xacro 描述文件
- 底盘串口驱动节点 `washbot_base_driver`
- 假下位机测试程序 `fake_mcu.py`
- 真实下位机测试脚本
- 雷达 SDK 第三方代码
- 洗车任务决策与巡航节点

当前项目暂时不使用 Docker，推荐在本机 Ubuntu 22.04 + ROS2 Humble 环境下直接运行。

---

## 1. 早期串口驱动与仿真集成状态

本节、早期目录示意和第 5 至 9 节保留初始集成背景。当前实机入口与部署路径见本折叠栏开头。实机底盘使用 P6 RC1。早期 P6 的定义见 [2026 年 11 月 4 日的 B 范围协议交接记录](docs/protocol6.md)。

当前已经完成：

- ROS2 C++ 底盘串口驱动节点
- `/cmd_vel` 到串口速度帧的转换
- 串口 odom 反馈帧解析
- `/odom` 发布
- `odom -> base_link` TF 发布
- `/base_status` 发布
- `fake_mcu.py` 虚拟下位机测试
- 虚拟串口闭环测试脚本
- 真实下位机串口测试脚本
- 仿真包、描述包、决策包上传
- 雷达 SDK 整理到 `third_party/unilidar_sdk2`

暂时未完成：

- 真实下位机实机联调
- 真实电机速度方向校准
- 真实编码器 / 里程计校准
- 实机雷达数据接入 ROS2
- SLAM / Nav2 完整闭环
- 洗车任务完整状态机

---

## 2. Repository Structure

```text
ros2_ws/
├── src/
│   ├── washbot_base_driver/      # ROS2 C++ 底盘串口驱动
│   ├── washbot_description/      # 机器人 URDF / xacro / launch
│   ├── washbot_decision/         # 洗车任务决策与巡航节点
│   └── carwash_sim/              # 洗车场景仿真 world / mesh
│
├── third_party/
│   └── unilidar_sdk2/            # 雷达 SDK 与 ROS/ROS2 驱动
│
├── tools/
│   └── fake_mcu.py               # 假下位机，用于无硬件测试
│
├── scripts/
│   ├── test_base_driver_fake_mcu.sh
│   └── test_base_driver_real_mcu.sh
│
├── docs/
│   └── base_serial_protocol.md   # 上下位机串口通信协议
│
├── debug.sh                      # 项目调试入口脚本
└── README.md
````

---

## 3. Environment

推荐环境：

```text
Ubuntu 22.04
ROS2 Humble
Gazebo / ros_gz
colcon
Python3
C++17
```

基础依赖安装：

```bash
sudo apt update

sudo apt install -y \
  build-essential \
  cmake \
  git \
  python3-pip \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  socat
```

ROS2 相关依赖建议安装：

```bash
sudo apt install -y \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-rviz2 \
  ros-humble-tf2-ros \
  ros-humble-teleop-twist-keyboard \
  ros-humble-ros-gz \
  ros-humble-rtabmap-ros
```

---

## 4. To Start

### 4.1 克隆仓库

```bash
cd ~
git clone git@github.com:jiedong01/washbot-v07-reproduction.git ros2_ws
cd ~/ros2_ws
```

已有检出先确认分支、工作区和上游差异：

```bash
cd ~/ros2_ws
git status --short --branch
git branch -vv
git fetch --prune
git rev-list --left-right --count 'HEAD...@{upstream}'
```

在目标分支上，工作区干净、没有本地独有提交且远端领先时，执行 `git merge --ff-only '@{upstream}'`。

---

### 4.2 初始化 ROS2 环境

每次打开新终端都需要：

```bash
source /opt/ros/humble/setup.bash
```

也可以写入 `~/.bashrc`：

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

### 4.3 安装工作空间依赖

```bash
cd ~/ros2_ws

rosdep update

rosdep install --from-paths src \
  --ignore-src \
  -r -y
```

如果 `rosdep update` 因网络问题失败，可以先跳过，后面根据报错补依赖。

---

### 4.4 编译工作空间

```bash
cd ~/ros2_ws

colcon --log-base log_v2 build --base-paths src --build-base build_v2 --install-base install_v2 --symlink-install
```

编译完成后：

```bash
source ~/ros2_ws/install_v2/setup.bash
```

正式入口会在自己的子进程中加载上述环境。

---

## 5. Test Base Driver without Real MCU

当前没有真实下位机时，可以使用 `fake_mcu.py` 进行虚拟闭环测试。

该测试链路为：

```text
/cmd_vel
  ↓
base_driver_node
  ↓
虚拟串口 /tmp/washbot_upper
  ↓
fake_mcu.py
  ↓
返回 odom 帧
  ↓
base_driver_node
  ↓
/odom + TF
```

一键测试：

```bash
cd ~/ros2_ws
./scripts/test_base_driver_fake_mcu.sh
```

测试通过时应看到：

```text
base_driver_node 能启动
fake_mcu 能收到 cmd_vel
/odom 能返回
```

可手动检查：

```bash
ros2 topic echo /odom --once
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
```

---

## 6. Test Base Driver with Real MCU

真实下位机接入后，先查看串口：

```bash
ls /dev/ttyUSB*
ls /dev/ttyACM*
```

假设设备为 `/dev/ttyUSB0`，临时给权限：

```bash
sudo chmod 666 /dev/ttyUSB0
```

先运行安全测试，不发运动速度：

```bash
cd ~/ros2_ws
./scripts/test_base_driver_real_mcu.sh /dev/ttyUSB0
```

确认下位机能收到速度帧、CRC 正常、急停可用后，再进行低速运动测试：

```bash
./scripts/test_base_driver_real_mcu.sh /dev/ttyUSB0 --move
```

第一次实机运动测试建议：

```text
轮子离地
速度设得很小
旁边有人看急停
先测试 vx=0 的停车帧
再测试很小的 vx
```

---

## 7. Base Driver

底盘驱动包位置：

```text
src/washbot_base_driver
```

主要功能：

* 订阅 `/cmd_vel`
* 通过串口发送速度控制帧
* 接收下位机 odom 反馈帧
* 发布 `/odom`
* 发布 `odom -> base_link` TF
* 发布 `/base_status`
* `/cmd_vel` 超时后自动发停车指令

启动方式：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash  # 早期串口驱动工作区

ros2 launch washbot_base_driver base_driver.launch.py
```

指定真实串口：

```bash
ros2 launch washbot_base_driver base_driver.launch.py serial_port:=/dev/ttyUSB0
```

指定虚拟串口：

```bash
ros2 launch washbot_base_driver base_driver.launch.py serial_port:=/tmp/washbot_upper
```

参数文件：

```text
src/washbot_base_driver/config/base_driver.yaml
```

常用参数：

```yaml
serial_port: "/dev/ttyUSB0"
baudrate: 115200
cmd_topic: "/cmd_vel"
odom_topic: "/odom"
status_topic: "/base_status"
odom_frame: "odom"
base_frame: "base_link"
publish_tf: true
cmd_timeout_s: 0.5
send_rate_hz: 50.0
max_vx: 1.0
max_vy: 1.0
max_wz: 2.0
```

---

## 8. Serial Protocol

通信协议文档：

```text
docs/base_serial_protocol.md
```

当前速度控制帧：

```text
AA 55 | 01 | 07 | seq | vx(int16, mm/s) | vy(int16, mm/s) | wz(int16, mrad/s) | CRC16
```

当前里程计反馈帧：

```text
AA 55 | 02 | 14 | seq | x(int32, mm) | y(int32, mm) | yaw(int32, mrad) | vx(int16, mm/s) | vy(int16, mm/s) | wz(int16, mrad/s) | status(uint8) | CRC16
```

基本约定：

```text
字节序：小端
校验：CRC16-MODBUS
默认波特率：115200
上位机发送频率：50Hz
超时保护：0.5 秒无速度帧，下位机应主动停车
```

---

## 9. Lidar SDK

雷达 SDK 放在：

```text
third_party/unilidar_sdk2
```

当前原则：

```text
雷达走网口
底盘控制走串口
二者不要混在同一个驱动节点里
```

雷达 SDK 编译示例：

```bash
cd ~/ros2_ws/third_party/unilidar_sdk2/unitree_lidar_sdk

mkdir -p build
cd build

cmake ..
make -j$(nproc)
```

如果要运行 SDK 示例，先进入 SDK 目录，根据实际雷达连接方式选择 UDP 或串口示例。

---

## 10. Simulation

仿真相关包：

```text
src/carwash_sim
src/washbot_description
src/washbot_decision
```

常用操作：

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install_v2/setup.bash
```

如果使用项目调试脚本：

```bash
src/washbot_debug_control/scripts/debug-v2
```

如果需要单独启动某个 launch 文件，可以先查找：

```bash
find src -name "*.launch.py" | sort
```

然后按实际 launch 文件启动，例如：

```bash
ros2 launch <package_name> <launch_file.launch.py>
```

</details>
