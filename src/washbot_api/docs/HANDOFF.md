# WashBot washbot_api 交接文档

## 1. 交接结论

本文件对应 2026-08-25 在 RDK X5 上位机真实工作区完成的交接快照。

已完成并在真实 RDK 上验证：FastAPI/Uvicorn/rclpy 网关、REST API v1、WebSocket /api/v1/events、真实 /robot/state、Task Manager/Waypoint Manager adapter、product bringup 自动启动、ARM64 build/test、RDK LAN mDNS、跨设备 HTTP/WebSocket 和非运动 graceful shutdown。

当前仍有两个真实上游缺口：

1. Task Manager 的 start 是无请求参数的 std_srvs/srv/Trigger，只表达固定 AUTO_FULL，没有程序级 MANUAL 接口。
2. /home/sunrise/washbot_data/waypoints 没有部署包含五个固定点的 map-bound waypoint 数据。

API 对这两个缺口均 fail closed，不会把 MANUAL 转成 AUTO_FULL，也不会绕过产品层调用 Nav2 或底层运动接口。

## 2. 事实源与工作区

真实事实源是 RDK 当前工作区，不是之前的 minimal 仓库：

~~~text
hostname: washbot
workspace: /home/sunrise/ros2_ws
branch: protocol5
HEAD at audit: 435b3f0
~~~

工作区在施工前已经存在大量 Protocol 5、base driver、decision、bringup 和消息包的 dirty/untracked 修改。本次没有清理、reset、checkout、覆盖或提交这些修改；本次没有 Git commit，也没有 push。

## 3. 代码位置

~~~text
src/washbot_api/
├── package.xml / setup.py / requirements.txt
├── config/api.yaml
├── launch/washbot_api.launch.py
├── scripts/washbot_api
├── README.md
├── docs/API_CONTRACT.md
├── docs/AUDIT_MATRIX.md
├── docs/DESIGN.md
├── docs/HANDOFF.md
├── washbot_api/
│   ├── api_server.py / command_bridge.py / config.py / errors.py
│   ├── main.py / mdns_service.py / ros_bridge.py / ros_mapper.py
│   ├── schemas.py / state_cache.py / websocket_manager.py
└── test/
    ├── test_api_and_websocket.py
    ├── test_schemas_and_cache.py
    └── test_websocket_manager.py
~~~

bringup 接入文件：

~~~text
src/washbot_bringup/launch/washbot_product_layer.launch.py
src/washbot_bringup/launch/washbot_protocol5.launch.py
~~~

两个 launch 都新增了 start_api 和 api_config_file，默认自动启动 API。

## 4. 真实 ROS 映射

### RobotState

~~~text
robot_state_aggregator
  → /robot/state [washbot_msgs/msg/RobotState]
  → washbot_api rclpy subscription
  → LatestStateCache
  → GET /api/v1/robot/state 和 WS /api/v1/events
~~~

聚合器真实路径：

~~~text
src/washbot_decision/washbot_decision/robot_state_aggregator.py
~~~

washbot_api 不重新聚合 BaseState、IMU、TaskState 或 Nav2 topic。字段映射如下：

| API 字段 | 真实来源 |
|---|---|
| robot_id / robot_name | API 配置，默认 washbot-001 / WashBot |
| online | RobotState.communication_ready |
| robot_mode | mapper 根据通信、task state、navigation state 推导 |
| task_state | RobotState.task.state 数字枚举映射 |
| task_type | RobotState.task.task_type |
| motion_allowed | RobotState.motion_allowed |
| current_waypoint | RobotState.task.target_waypoint |

没有有效缓存时，REST 返回 503 ROBOT_NOT_READY，WebSocket 等待第一条有效状态，不发送假的 online=true。

### Task Manager

真实节点：/task_manager

~~~text
/task/start             std_srvs/srv/Trigger
/task/pause             std_srvs/srv/Trigger
/task/resume            std_srvs/srv/Trigger
/task/cancel            std_srvs/srv/Trigger
/task/set_after_finish  washbot_msgs/srv/SetString
/task/goto_waypoint     washbot_msgs/srv/GotoWaypoint
~~~

AUTO_FULL 的 adapter 顺序是：设置 after_finish=HOME，再调用 /task/start，只等待产品层接受，不等待任务完成。

当前没有接收 mode/program 的高层服务，因此 MANUAL 程序请求返回 COMMAND_REJECTED，不调用低层接口。

### Waypoint Manager

真实节点：/waypoint_manager

~~~text
/waypoint/goto    washbot_msgs/srv/GotoWaypoint
/waypoint/manage  washbot_msgs/srv/ManageWaypoint
~~~

导航链保持：

~~~text
washbot_api → /task/goto_waypoint → task_manager
→ /waypoint/goto → waypoint_manager → Nav2
~~~

API 固定枚举为：

~~~text
FRONT_LEFT  REAR_LEFT  FRONT_RIGHT  REAR_RIGHT  HOME
~~~

这些是 API 产品枚举，不是当前 ROS message 常量。只有 active map-bound WaypointStore 中存在同名点且 map hash 匹配时才可导航。审计时 waypoint 目录为空，本轮没有调用真实 goto。

## 5. API v1 与 WebSocket

完整合同在 docs/API_CONTRACT.md，端点为：

~~~text
GET  /api/v1/health
GET  /api/v1/robot/state
POST /api/v1/tasks/start
POST /api/v1/tasks/pause
POST /api/v1/tasks/resume
POST /api/v1/tasks/cancel
POST /api/v1/navigation/goto
WS   /api/v1/events
~~~

WebSocket 只定义 robot_state 事件，约 1 Hz 发送完整 RobotState snapshot：

~~~json
{
  "type": "robot_state",
  "timestamp": "2026-08-25T12:30:29.436265Z",
  "data": {
    "robot_id": "washbot-001",
    "robot_name": "WashBot",
    "online": false,
    "robot_mode": "OFFLINE",
    "task_state": "IDLE",
    "task_type": null,
    "motion_allowed": false,
    "current_waypoint": null
  }
}
~~~

HTTP 只等待产品层接受，成功返回 202 {"accepted": true}。常见错误为 400 INVALID_REQUEST/INVALID_WAYPOINT、409 COMMAND_REJECTED/TASK_ALREADY_RUNNING/MOTION_NOT_ALLOWED 和 503 ROS_NOT_READY/ROBOT_NOT_READY。

手机端 cancel 是业务任务取消，不是物理急停。

## 6. 并发与生命周期

~~~text
FastAPI/Uvicorn asyncio loop
  ├── WebSocketManager broadcaster task, ~1 Hz
  ├── HTTP service operation via asyncio.to_thread
  └── mDNS sync operation via asyncio.to_thread

rclpy SingleThreadedExecutor 独立线程
  ├── /robot/state subscription
  └── product service futures
~~~

ROS callback 只更新锁保护的 LatestStateCache，不直接操作 WebSocket。多个 client 独立管理，发送失败只清理失败 client。service timeout 默认 3 秒，start 有 in-flight guard。shutdown 顺序为 WebSocket → mDNS unregister → ROS executor/node/rclpy。

scripts/washbot_api 会把 /home/sunrise/.venvs/washbot_api 的 site-packages 注入 ROS system Python，解决 ros2 run 找不到 FastAPI 等依赖的问题。

## 7. mDNS 与前端接入

服务：

~~~text
type: _washbot._tcp.local.
name: washbot-001._washbot._tcp.local.
port: 8000
TXT: service=washbot-api, api_version=v1,
     robot_id=washbot-001, robot_name=WashBot
~~~

RDK 实测：washbot.local → 10.10.32.38:8000。API 绑定 0.0.0.0，mDNS 只广播 operational、非 loopback IPv4，不写死网卡名。

小程序流程：

~~~text
mDNS discover _washbot._tcp.local.
  → GET http://<discovered-address>:<port>/api/v1/health
  → WS ws://<discovered-address>:<port>/api/v1/events
  → HTTP POST task/navigation commands
~~~

小程序不需要 ROS_DOMAIN_ID、DDS、ROS topic/service/action、Nav2 或 Protocol 5。

## 8. 安装、构建与安全启动

~~~bash
cd /home/sunrise/ros2_ws/src/washbot_api
python3 -m venv /home/sunrise/.venvs/washbot_api
/home/sunrise/.venvs/washbot_api/bin/pip install -r requirements.txt

cd /home/sunrise/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select \
  washbot_msgs washbot_decision washbot_api washbot_bringup \
  --executor sequential --symlink-install
source install/setup.bash
~~~

非运动接口验证：

~~~bash
ros2 launch washbot_bringup washbot_product_layer.launch.py \
  plan_only:=true start_api:=true
~~~

独立启动：

~~~bash
ros2 launch washbot_api washbot_api.launch.py
~~~

完整 washbot_protocol5.launch.py 会启动真实底盘/安全/Nav2 相关组件，必须取得明确现场授权后才可进行可能产生运动的验证。

## 9. 已完成验证

~~~text
RDK ARM64 colcon build: 4 packages finished
pytest: 10 passed
ros2 pkg executables washbot_api: washbot_api washbot_api
health: HTTP 200
robot/state: HTTP 200, real aggregator snapshot
local and cross-LAN WebSocket: received robot_state
avahi-browse: discovered WashBot, port 8000, TXT records
shutdown: product nodes cleanly finished, mDNS unregistered, port released
~~~

本次 smoke 使用 plan_only=true 且没有启动底盘通信，因此真实状态为 online=false、motion_allowed=false。没有调用 start 或 goto，没有实际运动。

## 10. 安全边界与后续工作

API 中不存在 /cmd_vel、/cmd_vel_final publisher、Nav2 direct ActionClient、MCU/P5 raw API、PWM API、安全状态修改、motion gate bypass 或第二条运动链。物理急停仍是唯一急停手段。

后续需要：

1. 在现有 washbot_decision 产品层增加携带 mode/program/after_finish 的高层 Task Manager 接口，然后只修改 API adapter；不要在 API 实现洗车状态机。
2. 在 active map 下部署并验证 FRONT_LEFT、REAR_LEFT、FRONT_RIGHT、REAR_RIGHT、HOME waypoint 数据和 map hash。
3. 微信小程序按 mDNS → health → WebSocket → HTTP 命令顺序接入；不要加入 ROS/DDS 依赖。

相关文档：

~~~text
docs/API_CONTRACT.md  前端 API v1 合同
docs/AUDIT_MATRIX.md  真实 RDK ROS 审计矩阵
docs/DESIGN.md        并发、缓存、生命周期和安全边界
README.md             安装和快速使用说明
~~~

## 11. UDP Broadcast 发现补充

设备发现主链现为 UDP Broadcast → health，mDNS 保留为辅助路径。UDP responder
与 washbot_api 共用 FastAPI lifespan，监听 0.0.0.0:37020；关闭 API 时释放
socket，respawn 后重新绑定。默认按 source IP 每 200 ms 最多回复一次。

协议只接受 WASHBOT_DISCOVER v1，并回复 WASHBOT_DISCOVERY v1、API identity 与
api_port。响应不携带 IP，App 必须使用数据包来源地址并通过 GET /api/v1/health
二次确认。完整协议见 docs/DISCOVERY_PROTOCOL.md。

本功能只修改 src/washbot_api，不接入 Task Manager、Nav2、base driver、motion
gate、MCU 或任何运动控制路径。
