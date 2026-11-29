# washbot_api

`washbot_api` is the local WashBot product API gateway:

```text
微信小程序 / future frontends
        ↓ HTTP / WebSocket
washbot_api
        ↓ rclpy
WashBot ROS2 product layer
```

It translates product semantics into an upstream Product Task Manager,
Waypoint Manager, and Robot State Aggregator. It does not implement task state
machines, Nav2, motion safety, admission, MCU control, raw PWM, or any
`cmd_vel` chain. Mobile `cancel` is business cancellation, not a physical
emergency stop.

## RDK X5 runtime mapping

The RDK X5 workspace provides the real product layer:

```text
/robot/state                     washbot_msgs/RobotState
/task/start|pause|resume|cancel  std_srvs/Trigger
/task/goto_waypoint              washbot_msgs/GotoWaypoint
/task/state                      washbot_msgs/TaskState
```

`washbot_api` consumes `/robot/state` directly and calls the Task Manager; it
does not rebuild the aggregator or call Nav2 directly. The current Task
Manager implements the fixed five-lap `AUTO_FULL` flow. MANUAL requests remain
explicitly rejected until the product layer exposes a program-aware start
interface; they are never silently converted into AUTO_FULL.

The fixed API waypoint names are validated at the gateway and delegated through
the Task Manager. They only become executable after the active map-bound
Waypoint Store contains matching points (including `HOME`).

See [`docs/AUDIT_MATRIX.md`](docs/AUDIT_MATRIX.md) for the real RDK mapping.

## Install and run

On RDK X5, install the non-ROS dependencies in a deployment Python
environment without modifying ROS system files:

```bash
cd ~/ros2_ws/src/washbot_api
python3 -m venv ~/.venvs/washbot_api
~/.venvs/washbot_api/bin/pip install -r requirements.txt
```

To build the package in the WashBot workspace:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon --log-base log_v2 build --base-paths src --build-base build_v2 --install-base install_v2 --packages-select washbot_msgs washbot_decision washbot_api \
  --executor sequential
source install_v2/setup.bash
ros2 launch washbot_api washbot_api.launch.py
```

The standalone executable is also available. The full product bringup can
include the API launch so the operator does not need a second process:

```bash
ros2 run washbot_api washbot_api --config <path-to-api.yaml>
```

Defaults are `0.0.0.0:8000`, `robot_id=washbot-001`, `robot_name=WashBot`,
state broadcast 1 Hz, UDP discovery on `0.0.0.0:37020`, and mDNS enabled. The YAML file is
`config/api.yaml`; environment variables documented by `config.py` can
override it.

## Mini-program connection flow

The `washbot_app` discovery and connection flow is:

1. send UDP broadcast discovery as the primary path;
2. run `_washbot._tcp.local.` mDNS discovery in parallel as an auxiliary path;
3. retain history and manual IP as fallbacks;
4. call `GET /api/v1/health` to verify every candidate;
5. establish `ws://<verified-host>:<port>/api/v1/events`;
6. use WebSocket `robot_state` events for live state;
7. use HTTP only for task and fixed-waypoint commands.

The UDP v1 wire contract and its strict read-only boundary are documented in
[`docs/DISCOVERY_PROTOCOL.md`](docs/DISCOVERY_PROTOCOL.md).

The WebSocket and `GET /api/v1/robot/state` share one latest-state cache and
one Pydantic schema. No HTTP polling loop is required. If no valid state has
arrived, the server never fabricates `online=true`.

The full contract is [`docs/API_CONTRACT.md`](docs/API_CONTRACT.md), the
concurrency/lifecycle design is [`docs/DESIGN.md`](docs/DESIGN.md), and the
RDK runtime handoff is [`docs/HANDOFF.md`](docs/HANDOFF.md).

## Safety boundary

This package contains no publisher for `/cmd_vel` or `/cmd_vel_final`, no
Nav2 direct action client, no safety-state mutation, no motion-gate bypass, and
no raw MCU/Protocol 5 command. Keep the physical emergency stop available;
mobile `cancel` cannot replace it.
