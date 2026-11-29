# washbot_api real RDK X5 audit matrix

Audit basis: the current `/home/sunrise/ros2_ws` working tree on RDK X5,
including its existing uncommitted Protocol 5/product-layer changes, plus the
ROS interfaces generated from that workspace. The local minimal repository is
only the source of the gateway implementation and is not an architecture
authority.

## Product/API mapping

| Product function | API | Real ROS interface | Owner | Status | Safety note |
|---|---|---|---|---|---|
| Health | GET `/api/v1/health` | bridge/runtime readiness | washbot_api | READY | Not equivalent to motion permission |
| Robot state | GET `/api/v1/robot/state` | `/robot/state` | `washbot_decision/robot_state_aggregator` | READY | Same cache as WebSocket |
| State events | WS `/api/v1/events` | same `/robot/state` source | washbot_api | READY | No second subscription/aggregation |
| Start AUTO_FULL | POST `/api/v1/tasks/start` | `/task/set_after_finish` (`washbot_msgs/SetString`) then `/task/start` (`std_srvs/Trigger`) | `task_manager` | READY | Task Manager remains owner |
| Start MANUAL programs | POST `/api/v1/tasks/start` | No request-level program interface in current Task Manager | `task_manager` | PARTIAL | API rejects instead of treating manual as AUTO_FULL |
| Pause | POST `/api/v1/tasks/pause` | `/task/pause` (`std_srvs/Trigger`) | `task_manager` | READY | Product pause only |
| Resume | POST `/api/v1/tasks/resume` | `/task/resume` (`std_srvs/Trigger`) | `task_manager` | READY | Product resume only |
| Cancel | POST `/api/v1/tasks/cancel` | `/task/cancel` (`std_srvs/Trigger`) | `task_manager` | READY | Not physical E-stop |
| Goto waypoint | POST `/api/v1/navigation/goto` | `/task/goto_waypoint` (`washbot_msgs/GotoWaypoint`) | `task_manager` → `waypoint_manager` | PARTIAL* | Adapter is ready; active map-bound point data is not provisioned |

`PARTIAL*` means the adapter and service contract are ready, but the requested
name must still exist in the active map-bound `WaypointStore`. During this
audit `/home/sunrise/washbot_data/waypoints` had no persisted waypoint file,
so no real goto command was issued.

## Real source evidence

- `src/washbot_msgs/msg/RobotState.msg` exists in the RDK working tree.
- `src/washbot_decision/washbot_decision/robot_state_aggregator.py` publishes
  `/robot/state` at 10 Hz and only forwards existing facts.
- `src/washbot_decision/washbot_decision/task_manager.py` owns the `/task/*`
  services and publishes `/task/state`.
- `src/washbot_decision/washbot_decision/waypoint_manager.py` owns
  `/waypoint/manage` and `/waypoint/goto`.
- `task_manager` delegates product navigation through `/waypoint/goto`; the
  API uses `/task/goto_waypoint` so it does not bypass that product owner.
- `src/washbot_decision/washbot_decision/protocol5_task_coordinator.py`
  remains the Protocol 5 hardware/admission coordinator. The product layer
  does not duplicate its internal checks.
- `src/washbot_bringup/launch/washbot_protocol5.launch.py` starts the existing
  Protocol 5 chain and product-layer nodes with motion output disabled by
  default (`enable_final_output=false`).

## RobotState field mapping

| API v1 field | Real source |
|---|---|
| `robot_id` / `robot_name` | configured API identity; not present in ROS message |
| `online` | `RobotState.communication_ready` |
| `robot_mode` | stable API derivation from communication, task state, and navigation state |
| `task_state` | nested `RobotState.task.state`, mapped to `TaskState` names |
| `task_type` | nested `RobotState.task.task_type` |
| `motion_allowed` | `RobotState.motion_allowed`, forwarded from motion gate by aggregator |
| `current_waypoint` | nested `RobotState.task.target_waypoint` |

The aggregator's battery, safety, and fault validity fields remain internal to
the current v1 API schema. No unavailable value is converted into `online=true`
or `motion_allowed=true`.

## Fixed waypoint audit

The real `Waypoint.msg` and `WaypointStore` support map-bound named points.
The current ROS message layer does not define enum constants for
`FRONT_LEFT`, `REAR_LEFT`, `FRONT_RIGHT`, `REAR_RIGHT`, or `HOME`; these are
the API v1 product names validated by `washbot_api`. Navigation succeeds only
when the corresponding named point is present in the active map's persisted
waypoint file and its `map_hash` matches.

## Safety boundary

The gateway creates no velocity publisher, no Nav2 `ActionClient`, no raw MCU
client, and no Protocol 5 frame path. Task and navigation commands remain
behind the existing Task Manager, Waypoint Manager, motion gate, and Protocol
5 admission chain.
