# 双工位自主作业与 Protocol 6 接手文档

交接日期：2026-11-04。软件开发、ARM64构建、原入口验证和板端隔离闭环已完成；**实机带运动验收待P6固件、实测标定及现场传感器接入**。六处作业均为到位停稳后连续10秒，全程不出水。STM32未修改、未烧录。

## 版本与现场状态

| 项目 | 已核实状态 |
|---|---|
| 实机 | `sunrise@washbot`，`10.10.32.112`，RDK X5 / ARM64 / Ubuntu22.04 / ROS2 Humble |
| 实际Git仓库 | `/home/sunrise/ros2_ws` |
| 分支 | `refactor/debug-control-plane-v2-delivery` |
| 现场原始基线 | `9c9c639dc7ecb9dbf30fe705f4f27209384a9b05` |
| 本轮实现提交 | `d145c9b814e5647bc24551f79f4be5fc1a4695d9`（50个文件） |
| 文档 | 本文件另作docs提交；用下面命令获取文档提交号 |
| 实际overlay | `/home/sunrise/ros2_ws/install_v2/local_setup.bash` |
| 原有未跟踪源码 | `src/washbot_vehicle_detector/`，保留原样，不在本轮提交中 |
| 运行状态 | 主验收结束COMPLETED/CLEANED；原STOP先于进程回收，无本会话残留进程、模拟端口或RAM快照 |
| 推送状态 | 仅本地提交，未推送远端 |

```bash
cd /home/sunrise/ros2_ws
git log -2 --oneline
git log -1 --format='%H' -- docs/dual_bay_handoff.md
git show --stat d145c9b814e5647bc24551f79f4be5fc1a4695d9
git status --short
```

本电脑 `/home/yuandong/work/washbot_dual_bay_20261103/ros2_ws` 是现场源码快照，原本地基线为`a527a94`；它不代替实机Git历史。提交在上述实机仓库完成。未把数据库、日志、build/install/log、备份、原检测包或模型权重加入Git。

已验收源码与实现提交逐文件核对。提交前仅清除了`online_coverage.py`的一处行尾空格，Python AST一致，随后再次运行133项受影响测试；未重新宣称完成一轮实机运动或新的完整模拟。原验收JSON内HEAD仍为基线、工作区为未提交改动，这是当时的真实快照；`git-implementation-commit.json`及`git-precommit-whitespace.json`提供提交与验收内容之间的哈希对应，历史证据未改写。

## 操作者入口

```bash
/home/sunrise/ros2_ws/src/washbot_debug_control/scripts/debug-v2
```

选择 **6. 双工位自主作业**，内部ID `dual_bay`，标为可运动。原1～5顺序保持。整轮沿用一个SessionRunner、Supervisor、运动授权、安全门与日志；不需要第二个总控脚本。真实运行保留START授权和现场急停流程。

原可执行bootstrap未改，SHA256：
`2354c7c5581e13d8fd52ca7130de2126cc9235d14363d35b27af56b7918d2bb4`。

```bash
entry=/home/sunrise/ros2_ws/src/washbot_debug_control/scripts/debug-v2
"$entry" list
"$entry" plan dual_bay
"$entry" run dual_bay --dry-run
```

当前真实启动在拉起运动驱动前阻断，已记录的原因包括：MCU网络绑定地址不可用、LEVEL/DOWN外参缺失、两档投影验证缺失、完整footprint未实测、C1设备节点不存在。现场C1/OAK实时输入也未完成验证。

## 实现位置与直接复用接口

| 已有入口 | 本轮接法 / 接手检查点 |
|---|---|
| `SessionRunner.execute`、`Supervisor.start/rollback` | 第六项仍为一个会话；故障/退出先STOP确认，再按进程组所有权回收 |
| `rtab.start_inputs`、`rtabmap_mapping.launch.py` | 组合输入启动函数，注入本会话P6驱动；禁用额外slam_toolbox；HOME绑定RTAB MapGraph固定keyframe并跟随优化 |
| `detect_workbay` | C1三墙/挡板末端与入口证据建立保守边界；8×7m仅为先验 |
| mapping包 `CoverageService` | 在线更新边界/障碍、保留已观测进度、选择已知可达前沿、输出未知/不可达/盲区 |
| `localize_wheel_stops` | 有合格当前轮位输入时直接复用；缺少实测轮点时明确保留估算标签 |
| `Nav2GoalClient`、ComputePathToPose、NavigateToPose | 原Navfn全局规划、已安装RPP局部控制与原BT；全路径边界/footprint检查、有限重规划、独立到位判定 |
| arbiter → smoother → collision monitor → motion gate | 单一`/cmd_vel_dual_final`出口；最终限幅后在原C++驱动转换成P6绝对航向 |
| `VehicleDetector.detect(BGR)`、X5 BPU `pyeasy_dnn` | 使用原交付包和原模型；补图像采集时间、工位/同车几何关联、30秒连续确认与离开解锁 |
| `dual_bay_feedback` | 只读接收BaseState/HeadingState/Odom，私有RAM快照保留原CDR及采集/接收时间；快照重读不刷新年龄 |

主工作流在`src/washbot_debug_control/washbot_debug_control/dual_bay.py`，ROS适配在`dual_bay_ros.py`，判定逻辑在`dual_bay_core.py`。LEVEL/DOWN采用独立完整外参和采集时间闸门；定时稳定等待记为机械到位未实测。模式参数为`src/washbot_debug_control/config/dual_bay.yaml`，生产两档外参仍为null。

## 已通过的证据及其范围

主会话：`20261104T081539_modedual_bay_3094f799c786`。

- 实际执行位置：RDK X5；同一个原入口、RTAB、Nav2、C++驱动和安全链。
- MCU为隔离运动学模拟端，位姿仅由收到的P6指令积分产生；C1/RGB-D/车辆几何为标注测试夹具。
- 结束状态COMPLETED/CLEANED，独立审核16/16 PASS。
- HOME实测整圈6.388rad；边界更新2次并保留进度；LEVEL/DOWN门控通过；双3×6m工位及六点模板已生成。
- 可达部分未知网格0；251个已观测不可达格，独立几何解释为200个边界净空、51个已观测障碍净空。
- 同车连续确认30.240秒，四次间歇扫视；六点之后返HOME，同车及短暂遮挡未导致重复服务。
- 六处连续停稳：10.045832、10.006790、10.054139、10.028863、10.004210、10.086701秒；第三处曾重置一次后重新连续计满。
- 41,530帧原始发送记录，CRC错误0、旧0x01运动帧0、喷头0x15帧0；RTAB数据库1094个观测节点，正常关闭且完整性检查通过。
- 2Hz资源采样峰值731.81MiB、292任务；cgroup上限1400MiB/384，OOM及超限事件0。10Hz采样的Base/Heading最大采集年龄53.19ms、Odom76.77ms；不是每帧最大值测量。

受影响Python测试133项，ARM/x86各通过；C++的7项P6、18项模式状态测试通过，含70000帧/完整回绕。整个旧底盘包全量CTest中另有`test_protocol42_readiness`、`test_protocol42_startup`、`test_protocol44_step44`三个目标失败，细节在`legacy-base-LastTest.log`，未把它们算作通过。

故障审核通过：入口外观测不纳入运动、切档过渡/旧帧排除、检测断流清零后重新累计30秒、某点持续阻塞有限重规划后点名暂停、停留中移动重计、P5拒配，以及板端SIGINT先停后回收。停留中移动为录制反馈中明确注入一帧0.04m/s的策略回放；检测断流用例后来第六点安全暂停，不算整轮成功。

真实检测API另外在X5 BPU对归档现场图片实推：车图0.603608，低于0.90；未作为实车30秒确认依据。完整模拟的0.98为测试输入。LEVEL/DOWN同平面解析回放误差约6.250/5.616mm，两档物理标定仍缺，等待时间不等于机械到位测量。模拟记录的视域限制仍有效，不据短暂遮挡解锁车辆。

## 证据与交付目录

RDK根目录：`/home/sunrise/ros2_ws/dual_bay_delivery_20261103`。

| 路径（相对此目录） | 内容 |
|---|---|
| `arm-sessions/主会话ID/` | 原始events、MCU字节/反馈、RTAB数据库、占据图、边界/覆盖/语义图、六点和会话日志 |
| `handoff/evidence/arm-final-sessions/主会话ID/` | 主会话原始记录副本，加acceptance.json、coverage-reasons.json、runtime-metrics.json及俯视图 |
| `handoff/acceptance.png`、`handoff/acceptance.svg` | 已渲染中文的模拟俯视验收图 |
| `handoff/evidence/final-proofs/` | 实际加载包/模块/overlay、源码与模型哈希、原入口测试、清理证明 |
| `handoff/evidence/fault-acceptance.json`、`arm-abort-acceptance.json` | 故障及先停后清理审核；原始绝对路径保留，按证据目录映射查看 |
| `handoff/SHA256SUMS` | 板端副本校验清单 |
| `handoff/HANDOFF.md`、`CHANGED_FILES.md` | 原交接摘要和50项实现文件清单 |

本电脑完整版：`/home/yuandong/work/washbot_dual_bay_20261103/handoff`；原始归档`washbot-dual-bay-p6-handoff.tar.gz`及.sha256保持为提交前验收快照，不能将其SHA当作新增Git提交记录的SHA。完整版另保留五条较早PC成功轨迹、字体和排障日志，不冒充当前版五次重复成功。新增文档与提交信息同步到交接目录，独立Git提交增量另存为`dual-bay-commits.bundle`及`git-patches/`；bundle导入需要已具有现场基线9c9c639的仓库。

## 构建与复测

实机约3GiB可用内存、无swap。构建使用固定单核、sequential、MAKEFLAGS=-j1和硬内存上限。已交付现场脚本：

```bash
bash /home/sunrise/ros2_ws/dual_bay_delivery_20261103/resource_limited_build.sh
```

它依次构建`washbot_msgs`、`washbot_base_driver`、`washbot_mapping`、`washbot_bringup`、`washbot_debug_control`到`build_v2/install_v2/log_v2`，最后构建并执行两个受影响C++目标。若仅从Git接手、没有交付目录，以下为同等资源边界的展开命令：

```bash
cd /home/sunrise/ros2_ws
systemd-run --user --scope --unit=washbot-dual-build \
  -p MemoryMax=1400M -p MemoryHigh=1400M -p TasksMax=64 \
  /usr/bin/taskset -c 0 bash <<'BUILD'
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/sunrise/ros2_ws/install_v2/local_setup.bash
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cd /home/sunrise/ros2_ws
/usr/bin/python3 /usr/bin/colcon --log-base log_v2 build --build-base build_v2 --install-base install_v2 --symlink-install --executor sequential --packages-select washbot_msgs --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
/usr/bin/python3 /usr/bin/colcon --log-base log_v2 build --build-base build_v2 --install-base install_v2 --symlink-install --executor sequential --packages-select washbot_base_driver --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O0 -g0 -DNDEBUG --param=ggc-min-expand=5 --param=ggc-min-heapsize=16384' -DPython3_EXECUTABLE=/usr/bin/python3
/usr/bin/python3 /usr/bin/colcon --log-base log_v2 build --build-base build_v2 --install-base install_v2 --symlink-install --executor sequential --packages-select washbot_mapping washbot_bringup washbot_debug_control
/usr/bin/python3 /usr/bin/colcon --log-base log_v2 build --build-base build_v2 --install-base install_v2 --executor sequential --packages-select washbot_base_driver --cmake-target test_protocol6 --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O0 -g0 -DNDEBUG --param=ggc-min-expand=5 --param=ggc-min-heapsize=16384' -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build build_v2/washbot_base_driver --target test_protocol5_mode_state --parallel 1
ctest --test-dir build_v2/washbot_base_driver -R '^(test_protocol6|test_protocol5_mode_state)$' --output-on-failure
BUILD
```

上述命令要求现有现场underlay/dependencies及原检测包可用；`install_v2`已有其他所需包。原检测包作为外部交付依赖管理，模型不从本提交产生。

受影响测试：

```bash
cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
source install_v2/local_setup.bash
/usr/bin/python3 -m pytest -q \
  src/washbot_debug_control/test/test_registry.py \
  src/washbot_debug_control/test/test_profile_loader.py \
  src/washbot_debug_control/test/test_minimal_workflows.py \
  src/washbot_debug_control/test/test_no_legacy_shell.py \
  src/washbot_debug_control/test/test_dual_bay*.py \
  src/washbot_base_driver/test/test_protocol6_vectors.py \
  src/washbot_bringup/test/test_motion_gate.py
```

完整隔离模拟（保持板端空闲，一次一轮）：

```bash
systemd-run --user --scope --unit=washbot-dual-acceptance \
  -p MemoryMax=1400M -p MemoryHigh=1400M -p TasksMax=384 \
  /usr/bin/taskset -c 0-5 env ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 \
  /home/sunrise/ros2_ws/src/washbot_debug_control/scripts/debug-v2 \
  --session-dir /home/sunrise/ros2_ws/dual_bay_delivery_20261103/arm-sessions \
  run dual_bay --action simulate
```

模拟端硬绑定loopback高位端口，拒绝真实20001端口和串口；DDS限定localhost。结束后用以下只读审核器核对记录并生成图（替换实际会话目录；中文字体可在本电脑完整版中取得）：

```bash
cd /home/sunrise/ros2_ws
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 \
  src/washbot_debug_control/tools/verify_dual_bay_session.py \
  /home/sunrise/ros2_ws/dual_bay_delivery_20261103/arm-sessions/实际会话目录
```

Nav2的本模式BT使用50ms tick、1000ms服务确认预算；MCU命令100ms有效期、反馈200ms新鲜度与停留10秒未放宽。P6模式确认序号基准滚动推进，避免长会话跨16位半序列空间后误禁行。HOME位姿核对与Nav2使用同一共同TF时刻；模拟里程计协方差1e-4仅为明确的理想量化夹具假设。

## 下位机与现场接入顺序

1. 固件同学按[Protocol 6规范](protocol6.md)及24条字节向量`src/washbot_base_driver/test/data/protocol6_vectors.json`实现并核验。设备身份必须为P6.0、具备完整能力位；AUTO_MAPPING须ACK+RUNNING。P5对端拒配，P6不发0x01、不降级。相机/IMU/超声/喷头等非运动帧沿用P5。
2. 接入原驱动的`send_protocol6_motion`/`protocol6.hpp::from_twist`，测试HOME零点幂等、连续本地航向、跨±π、重启/重连失效、STOP/快停/禁用撤销航向跟踪以及限速/急停。`v=0`加航向误差可能原地旋转，不能用于证明停稳。
3. 实测LEVEL、DOWN各自完整base→optical平移和四元数，在同墙/地面验证并记录误差与数据来源；填入`dual_bay.yaml`相应标定/验证项。机械到位仍需如实记录反馈能力。
4. 实测完整机器人footprint，提供`physical_footprint_validation.source/polygon`；包络半径覆盖完整外廓，连同与车、墙、入口的净空复核。接通并只读验证C1/OAK/里程计、时间戳和唯一map→odom来源。
5. 使用原入口、原授权和急停开展监督下的低速实机验收，再验30秒静止确认、六点连续10秒、临时阻塞/运动重计/同车去重。保存新的原始反馈和日志后才能将实机带运动状态改为通过。

独立模拟端：`src/washbot_base_driver/tools/protocol6_sim.py`；固件材料另见交付目录`handoff/firmware_handoff.zip`。原P5历史规范`docs/protocol5.md`未改。模型SHA256为`ad0d72dccc5bea80611afc4aa727f1767c4ba0b5f20a1ac47cdf820c136d1a55`。

## 现场维护与资料边界

初始完整备份`/tmp/dual_bay_prechange_src_20261103.tgz`，SHA256为`0e281151c6e6f2eae8e614d006d16149a68f814643a272d1cb16ec5dd8455c80`。逐次源码备份在`/home/sunrise/ros2_ws/dual_bay_backups/`。原未跟踪检测包和备份/证据目录继续保留，不清理现场未跟踪目录。

USB救援后RDK可正常SSH，ext4错误计数0；初次失联没有直接OOM证据，根因不作定论。本电脑救援时临时停止brltty-udev以解除CH340占用，未改开机启用配置；恢复原运行状态需在本电脑执行`sudo systemctl start brltty-udev.service`并输入本机管理员密码。此项不影响RDK运行，不涉及STM32。

## 实现提交中的文件

以下50项均来自已核对的本轮交付清单；本交接文档为额外1项docs变更。

- `docs/dual_bay_delivery.md`
- `docs/protocol6.md`
- `src/washbot_base_driver/CMakeLists.txt`
- `src/washbot_base_driver/config/base_driver_protocol6.yaml`
- `src/washbot_base_driver/include/washbot_base_driver/protocol5_mode_state.hpp`
- `src/washbot_base_driver/include/washbot_base_driver/protocol6.hpp`
- `src/washbot_base_driver/include/washbot_base_driver/protocol_profile.hpp`
- `src/washbot_base_driver/package.xml`
- `src/washbot_base_driver/src/base_driver_node.cpp`
- `src/washbot_base_driver/src/protocol5_mode_state.cpp`
- `src/washbot_base_driver/test/data/protocol6_vectors.json`
- `src/washbot_base_driver/test/test_protocol6.cpp`
- `src/washbot_base_driver/test/test_protocol6_vectors.py`
- `src/washbot_base_driver/tools/protocol6_host_check.py`
- `src/washbot_base_driver/tools/protocol6_sim.py`
- `src/washbot_bringup/launch/washbot_navigation.launch.py`
- `src/washbot_bringup/test/test_motion_gate.py`
- `src/washbot_bringup/washbot_bringup/motion_gate.py`
- `src/washbot_bringup/washbot_bringup/motion_gate_node.py`
- `src/washbot_debug_control/config/dual_bay.yaml`
- `src/washbot_debug_control/config/registry.yaml`
- `src/washbot_debug_control/package.xml`
- `src/washbot_debug_control/setup.py`
- `src/washbot_debug_control/test/test_dual_bay.py`
- `src/washbot_debug_control/test/test_dual_bay_camera_replay.py`
- `src/washbot_debug_control/test/test_dual_bay_feedback.py`
- `src/washbot_debug_control/test/test_dual_bay_navigation_failure.py`
- `src/washbot_debug_control/test/test_minimal_workflows.py`
- `src/washbot_debug_control/test/test_no_legacy_shell.py`
- `src/washbot_debug_control/test/test_profile_loader.py`
- `src/washbot_debug_control/test/test_registry.py`
- `src/washbot_debug_control/test/washbot_debug_tests/config/registry.yaml`
- `src/washbot_debug_control/tools/replay_dual_bay_turn.py`
- `src/washbot_debug_control/tools/verify_dual_bay_faults.py`
- `src/washbot_debug_control/tools/verify_dual_bay_session.py`
- `src/washbot_debug_control/washbot_debug_control/cli.py`
- `src/washbot_debug_control/washbot_debug_control/dual_bay.py`
- `src/washbot_debug_control/washbot_debug_control/dual_bay_core.py`
- `src/washbot_debug_control/washbot_debug_control/dual_bay_feedback.py`
- `src/washbot_debug_control/washbot_debug_control/dual_bay_observations.py`
- `src/washbot_debug_control/washbot_debug_control/dual_bay_ros.py`
- `src/washbot_debug_control/washbot_debug_control/dual_bay_scene.py`
- `src/washbot_debug_control/washbot_debug_control/profiles/loader.py`
- `src/washbot_debug_control/washbot_debug_control/rtab.py`
- `src/washbot_debug_control/washbot_debug_control/ui.py`
- `src/washbot_debug_control/washbot_debug_control/workflows.py`
- `src/washbot_mapping/launch/rtabmap_mapping.launch.py`
- `src/washbot_mapping/washbot_mapping/online_coverage.py`
- `src/washbot_msgs/CMakeLists.txt`
- `src/washbot_msgs/msg/HeadingState.msg`
