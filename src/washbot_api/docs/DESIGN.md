# washbot_api design

## 1. Process and ownership

One process owns a FastAPI/Uvicorn application and one `rclpy` node. FastAPI
lifespan starts resources before accepting requests and shuts them down in the
reverse order:

```text
start: ROS bridge → mDNS → UDP discovery → WebSocket broadcaster
stop:  WebSocket clients/task → UDP discovery → mDNS unregister → ROS executor/node/rclpy
```

## 2. Concurrency model

Uvicorn owns the asyncio event loop. The ROS node is attached to a
`SingleThreadedExecutor` running in one dedicated thread. The same node is
never spun from two places. HTTP calls to the existing blocking product-service
adapter run through `asyncio.to_thread` and have a configured timeout, so they
cannot block the async loop. Service futures are completed by the ROS executor
callback and waited on with a bounded `threading.Event`; the node is never
spun twice.

ROS callbacks do not call WebSocket methods. A callback performs explicit
field mapping and one lock-protected `LatestStateCache.update()` operation.
The HTTP endpoint and WebSocket broadcaster read that same cache.

## 3. State cache and WebSocket

`LatestStateCache` stores one immutable Pydantic `RobotState` snapshot and a
receive timestamp under a `threading.Lock`. `WebSocketManager` owns exactly one
async broadcaster task, wakes at approximately `state_hz` (default 1 Hz), and
sends the complete snapshot to a copy of the current client set. Send failures
remove only the failed client. No HTTP polling, ROS-to-asyncio callback, or
busy loop is used.

The manager sends nothing until a valid state exists. This prevents a missing
upstream aggregator from becoming a fabricated `online=true` response.

## 4. Product command boundary

HTTP routes call a `ProductCommandAdapter` interface. On RDK X5 it maps to the
existing Task Manager services: `/task/set_after_finish`, `/task/start`,
`/task/pause`, `/task/resume`, `/task/cancel`, and `/task/goto_waypoint`.
The current request-less start service can safely represent AUTO_FULL only;
MANUAL program requests fail closed until the product layer adds their
program-aware contract. The gateway does not use mapping-manager Trigger
services or direct Nav2 `NavigateToPose` as a product bypass.

No publisher for `/cmd_vel`, `/cmd_vel_final`, or any raw actuator command
exists in this package. Safety, admission, task state machines, navigation,
and MCU control remain owners of their existing layers.

## 5. mDNS

zeroconf registers `_washbot._tcp.local.` on the configured FastAPI port with
TXT metadata. Registration and unregistration run in a worker thread because
zeroconf's synchronous API waits on its own asyncio loop. On Linux the gateway
filters addresses to operational, non-loopback interfaces and prefers the
lowest-metric default-route interface. Zeroconf binds only that selected
address, preventing a maintenance Ethernet address from leaking into Wi-Fi
DNS-SD without assuming a name such as `wlan0`; portable hosts use a
hostname-resolution fallback. Registration and unregistration are paired in
FastAPI lifespan.

## 6. Current upstream boundary

The RDK workspace already provides `washbot_msgs/RobotState`, the Robot State
Aggregator, Task Manager, and Waypoint Manager in the existing
`washbot_msgs`/`washbot_decision` packages. Their current uncommitted status is
preserved; this package only adapts their published product interfaces.

## 7. UDP discovery

One asyncio datagram endpoint binds `0.0.0.0:37020` inside the FastAPI
lifespan. It validates the fixed v1 discovery request, applies a per-source-IP
throttle, and unicasts identity metadata back to the datagram source. Shutdown
closes the transport before mDNS and ROS teardown, so respawn can bind the same
port. The responder imports no command, task, navigation, base-driver, motion,
or MCU layer.
