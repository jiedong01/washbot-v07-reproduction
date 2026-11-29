# WashBot API v1 contract

## Scope

`washbot_api` is the local product gateway:

```text
微信小程序 / future frontends
        ↕ HTTP + WebSocket
washbot_api
        ↕ rclpy
WashBot ROS2 product layer
```

The gateway translates product requests. It does not publish `/cmd_vel`,
`/cmd_vel_final`, raw MCU commands, pump/brush PWM, or P5 frames. `cancel` is a
business-task operation and is not a physical emergency stop.

## HTTP

All endpoints use the `/api/v1` prefix.

| Method | Path | Body | Success | Current ROS mapping |
|---|---|---|---|---|
| GET | `/api/v1/health` | — | 200 | gateway/ROS readiness |
| GET | `/api/v1/robot/state` | — | 200 | cached product `RobotState` |
| POST | `/api/v1/tasks/start` | `StartTaskRequest` | 202 | `/task/set_after_finish` + `/task/start` |
| POST | `/api/v1/tasks/pause` | — | 202 | `/task/pause` |
| POST | `/api/v1/tasks/resume` | — | 202 | `/task/resume` |
| POST | `/api/v1/tasks/cancel` | — | 202 | `/task/cancel` |
| POST | `/api/v1/navigation/goto` | `GotoWaypointRequest` | 202 | `/task/goto_waypoint` → Waypoint Manager |

Command requests wait only for product-layer acceptance, bounded by
`ros_command_timeout_s`; they do not wait for navigation or washing to finish.

### Health response

```json
{
  "service": "washbot-api",
  "api_version": "v1",
  "robot_id": "washbot-001",
  "robot_name": "WashBot",
  "ros_ready": true
}
```

### RobotState response

```json
{
  "robot_id": "washbot-001",
  "robot_name": "WashBot",
  "online": true,
  "robot_mode": "IDLE",
  "task_state": "IDLE",
  "task_type": null,
  "motion_allowed": true,
  "current_waypoint": null
}
```

The HTTP response and WebSocket `data` use the same Pydantic `RobotState`
schema. The API never serializes a ROS message with `__dict__`.

### StartTaskRequest

```json
{
  "mode": "AUTO",
  "program": "AUTO_FULL",
  "after_finish": "HOME"
}
```

Allowed combinations:

- `AUTO` + `AUTO_FULL`;
- `MANUAL` + `RINSE`, `PREWASH_FOAM`, or `WASH_FOAM`.

`after_finish` is fixed to `HOME` in v1. Other values are rejected with 400.
`MANUAL` means selecting a product program; it is not manual driving.

The current RDK Task Manager exposes a request-less `std_srvs/Trigger` start
service and implements the fixed five-lap `AUTO_FULL` flow. The gateway accepts
the stable MANUAL schema for forward compatibility but returns
`COMMAND_REJECTED` until the product layer exposes a program-aware start
contract. It never silently converts a MANUAL request into AUTO_FULL.

### GotoWaypointRequest

```json
{"waypoint": "FRONT_LEFT"}
```

Allowed values are `FRONT_LEFT`, `REAR_LEFT`, `FRONT_RIGHT`, `REAR_RIGHT`, and
`HOME`.

### Errors

```json
{"code": "ROBOT_NOT_READY", "message": "尚未收到有效 RobotState，机器人状态暂不可用"}
```

Stable codes include `ROBOT_NOT_READY`, `ROS_NOT_READY`,
`MOTION_NOT_ALLOWED`, `TASK_ALREADY_RUNNING`, `INVALID_TASK_MODE`,
`INVALID_PROGRAM`, `INVALID_WAYPOINT`, `COMMAND_TIMEOUT`,
`COMMAND_REJECTED`, and `INTERNAL_ERROR`.

## WebSocket: `/api/v1/events`

Connect with a normal WebSocket client to:

```text
ws://<discovered-address>:8000/api/v1/events
```

After connection, the server sends a complete `robot_state` snapshot at about
1 Hz. The broadcaster reads the same latest `RobotState` cache used by
`GET /api/v1/robot/state`; it does not poll HTTP and it does not subscribe to
another ROS topic.

The only v1 event type is `robot_state`:

```json
{
  "type": "robot_state",
  "timestamp": "2026-08-25T12:00:00.000000Z",
  "data": {
    "robot_id": "washbot-001",
    "robot_name": "WashBot",
    "online": true,
    "robot_mode": "IDLE",
    "task_state": "IDLE",
    "task_type": null,
    "motion_allowed": true,
    "current_waypoint": null
  }
}
```

`timestamp` is an UTC ISO-8601 event-generation timestamp. If no valid product
`RobotState` has reached the cache, the server sends no fake online snapshot;
the client remains connected until a state arrives or the connection closes.
Clients must reconnect after a disconnect. A failed client is removed without
affecting other clients. Server shutdown closes remaining clients with a normal
going-away code.

## mDNS discovery

When enabled, the gateway advertises `_washbot._tcp.local.` on the FastAPI
port. TXT properties include `service=washbot-api`, `api_version=v1`,
`robot_id`, and `robot_name`. The service uses zeroconf interface discovery;
it does not hard-code `wlan0` or advertise loopback.

## UDP discovery

UDP broadcast is the primary LAN discovery path and mDNS remains auxiliary.
The responder listens on `0.0.0.0:37020` and accepts only:

```json
{"magic":"WASHBOT_DISCOVER","version":1}
```

It replies to the datagram source with API identity and port metadata. The
response intentionally contains no IP; clients use the UDP packet source
address and must verify the candidate through `GET /api/v1/health` before
displaying or connecting. The complete read-only contract is
[`DISCOVERY_PROTOCOL.md`](DISCOVERY_PROTOCOL.md).

## Versioning

The `/api/v1` prefix and JSON field names are the app-facing contract. ROS
topics, services, actions, frame IDs, Nav2 error codes, P5 bytes, and raw
control fields are internal and must not be exposed to the mini program.
