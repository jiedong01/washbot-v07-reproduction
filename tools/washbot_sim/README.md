# WashBot P6 RC1 可复用隔离模拟支持

本目录仅供开发和测试。`p6_rc1/` 是依据 RC1 合同实现的独立合成 MCU，`isolation/` 提供受限启动、ROS 名称映射和探针，`config/` 只包含明确标记的模拟配置。测试用例仍位于各 ROS 包的 `test/`，日志和临时目录由调用者放在 `codex_product/` 下。

模拟不能证明实车停止距离、CAN、电机、传感器时效、喷洒效果或相机可信到位。不要让生产进程连接模拟端点或使用这里的 YAML。当前相机只是合成替身，第二阶段真实协议与业务还需集成验证。模型和故障注入细节见 [P6 模拟说明](p6_rc1/README.md)。

## 环境与隔离

需要 Linux 用户、网络、挂载、IPC 和 PID namespace（`unshare`）、`mount`、`ip`、Python 3；ROS 整链还需 ROS 2 Humble、Fast DDS、项目已构建的唯一 `install_v2` 和测试所需 pytest/websockets。若系统不支持安全创建这些 namespace 或挂载，启动器失败退出，不提供非隔离回退。调用者需先核对唯一 ROS overlay。

`run_isolated.sh` 要求提供当前工作区 `codex_product/` 下**已存在**的任务目录作为 `--artifacts`。每次建立独立运行目录、网络和私有 `/dev`，只启用回环、禁见串口，检查非回环接口和真实 MCU 路由，再启动命令；Fast DDS 只使用回环，ROS 域和 P6 命名空间单独指定。仿真 host 和 MCU 必须由同一次启动器启动，分别调用启动器会得到互不相通的网络命名空间。仅设 ROS_DOMAIN_ID 不能替代此隔离。

## 快速验证

```bash
cd ~/ros2_ws
WASHBOT_SIM_TASK="$(mktemp -d "$PWD/codex_product/$(date +%F_%H-%M)_washbot_sim_XXXXXX")"
source /opt/ros/humble/setup.bash
source "$PWD/install_v2/setup.bash"
tools/washbot_sim/isolation/run_isolated.sh --artifacts "$WASHBOT_SIM_TASK" -- \
  python3 -m tools.washbot_sim.isolation.ros_probe
tools/washbot_sim/isolation/run_isolated.sh --artifacts "$WASHBOT_SIM_TASK" -- \
  python3 -m pytest -q -p no:cacheprovider \
  src/washbot_base_driver/test/test_protocol6_rc1_peer.py \
  src/washbot_base_driver/test/test_protocol6_rc1_review.py \
  src/washbot_base_driver/test/test_protocol6_rc1_timing_review.py \
  src/washbot_base_driver/test/test_protocol6_rc1_feedback_review.py \
  --basetemp "$WASHBOT_SIM_TASK/pytest_peer"
```

启动器每次先输出网络和设备隔离探针结果；ROS 探针还在同一隔离命名空间验证 DDS 收发。需确保 pytest 临时目录此前不存在，并检查退出码。使用该目录时不触碰真实 MCU 的持久编号目录；模拟 driver 需另在任务目录准备专用 state_dir。日志可能含设备状态，分享前应检查并遮蔽会话访问令牌。

## 菜单与实际 owner 的隔离联通

在上述环境和 `WASHBOT_SIM_TASK` 已建立的前提下，以下四种模式依次测试普通驾驶与退出、网页断连、模拟 MCU 故障以及由菜单自动启动预配 owner：

```bash
for WASHBOT_SIM_MODE in normal disconnect fault auto; do
  tools/washbot_sim/isolation/run_manual_e2e.sh "$WASHBOT_SIM_TASK" "$WASHBOT_SIM_MODE"
done
```

测试客户端通过 HTTP/WebSocket 与实际菜单会话交互，不启动真实浏览器。自动启动模式只在私有挂载命名空间中临时绑定模拟配置，使用任务内新建的编号状态，并在退出后核对正式源配置及安装配置的哈希；任何隔离失败都会停止测试。每种模式分别产生独立会话和证据目录，不读写主工作区 `debug_sessions`。

## 供人工网页复测的隔离预览

在已完成构建、确认唯一 `install_v2` 并创建 `WASHBOT_SIM_TASK` 后，在 Sunrise 的 SSH 终端运行：

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source "$PWD/install_v2/setup.bash"
python3 -m tools.washbot_sim.p6_rc1.manual_preview \
  --artifacts "$WASHBOT_SIM_TASK" --duration-seconds 1800
```

程序在 Sunrise **仅绑定 127.0.0.1**，打印当次 SSH 转发命令和带一次性令牌的 `SIM_URL`。在自己电脑的另一个终端按提示建立 SSH 转发，再打开输出的地址；如果使用的 SSH 别名不同，替换提示中的 `SUNRISE_SSH_HOST`。网页操作与真实菜单 2 一致，但实际 owner 和模拟 MCU 都在独立网络、设备和 ROS 隔离环境中。网页“停止”或原终端输入 `Q` 并回车会结束本次预览，旧网页不能续用。

主机到隔离网络仅通过任务目录内权限受限的 Unix 流套接字转发网页连接；它不提供到模拟 MCU 或 ROS 的直通。网页令牌只显示给当前终端，不写入测试记录；请勿将带令牌的地址复制进日志或公开截图。会话异常退出按实际原因报告，模拟 STOP 只反映模拟 MCU 状态。

## 当前待人工核实

2026-11-17 的一次持续输入合成客户端测试，在预览时长到达前以 `lease_timeout` 结束；本次模拟会话记录到 MCU 停止事件，但持续连接没有通过验证。该测试客户端的接收队列可能存在积压，尚不能据此断定唯一原因，也不能代表真实浏览器或实车的网络表现。测试客户端已调整为及时读取回复和状态；根据用户要求未再自动复测。请先由用户在隔离预览中检查静置和持续操作，并保存会话日志，再评估是否进入真实底盘测试。
