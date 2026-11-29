# Washbot Product Layer Delivery Notes

## Summary

Product-layer extensions for Task / Waypoint / RobotState / Map Metadata are
implemented inside existing `washbot_msgs` and `washbot_decision` packages.

`protocol5_task_coordinator` owns long-running task poses
(`mapping→LEVEL`, `auto_work→DOWN`) and motion admission.
`task_manager` currently reads `/motion_gate/allow_motion` and
`/motion_gate/reason` for admission.

**Camera servo programmatic API:** `washbot_decision.camera_servo_client`
(`CameraServoClient` / `ros2 run washbot_decision camera_servo_cli`).
Publishes `/base/camera_command` (LEVEL/DOWN only); waits on
`/base/system_state` echo. Does not change robot mode. Use for debug or
explicit reset after power-cycle/manual move; protocol has no angle readback.

## New / modified files

### washbot_msgs
- `msg/Waypoint.msg`
- `msg/TaskState.msg`
- `msg/RobotState.msg`
- `srv/ManageWaypoint.srv`
- `srv/GotoWaypoint.srv`
- `srv/SetString.srv`
- `CMakeLists.txt`

### washbot_decision
- `washbot_decision/map_metadata.py`
- `washbot_decision/nav2_goal_client.py`
- `washbot_decision/patrol_path.py`
- `washbot_decision/waypoint_store.py`
- `washbot_decision/waypoint_manager.py`
- `washbot_decision/wash_patrol_executor.py`
- `washbot_decision/task_state_machine.py`
- `washbot_decision/task_manager.py`
- `washbot_decision/robot_state_aggregator.py`
- `washbot_decision/camera_servo_client.py` (LEVEL/DOWN client + CLI)
- `workbay_mapping_manager.py` (map_id / map_hash / map_version + metadata topic)
- `CMakeLists.txt` (restored; installs product-layer scripts)
- `scripts/nodes/{waypoint_manager,wash_patrol_executor,task_manager,robot_state_aggregator,camera_servo_cli}`
- tests under `test/test_map_metadata.py`, `test_task_state_machine.py`,
  `test_waypoint_store.py`, `test_patrol_path.py`, `test_robot_state_fields.py`,
  `test_camera_servo_client.py`

### washbot_bringup
- `launch/washbot_product_layer.launch.py`

## TaskState enum

| Name | Value | Lap |
|------|------:|----:|
| IDLE | 0 | - |
| PREPARING | 1 | - |
| NAVIGATING_TO_START | 2 | - |
| MAPPING | 10 | 1 |
| PRE_WASH | 11 | 2 |
| RINSE_1 | 12 | 3 |
| MAIN_WASH | 13 | 4 |
| RINSE_2 | 14 | 5 |
| PAUSED | 20 | - |
| NAVIGATING_HOME | 30 | - |
| COMPLETED | 40 | - |
| FAILED | 50 | - |

## Topics / services

| Interface | Type | Notes |
|-----------|------|-------|
| `/task/state` | `washbot_msgs/TaskState` | latched |
| `/task/start` `/pause` `/resume` `/cancel` | `std_srvs/Trigger` | |
| `/task/set_after_finish` | `washbot_msgs/SetString` | |
| `/task/goto_waypoint` | `washbot_msgs/GotoWaypoint` | delegates |
| `/waypoint/manage` | `washbot_msgs/ManageWaypoint` | |
| `/waypoint/goto` | `washbot_msgs/GotoWaypoint` | Nav2 two-stage |
| `/wash_patrol/start` | `washbot_msgs/SetString` | phase label |
| `/wash_patrol/abort` | `std_srvs/Trigger` | |
| `/wash_patrol/state` `/progress` | String / Float32 | |
| `/robot/state` | `washbot_msgs/RobotState` | 10 Hz |
| `/workbay_mapping/map_metadata` | String JSON | latched |

## Waypoint persistence

Path: `{data_dir}/{map_id}.yaml` (default `~/washbot_data/waypoints/`)

```yaml
map_id: washbay_001
map_hash: <sha256>
map_version: 1
waypoints:
  HOME: {x: 1.0, y: 2.0, yaw: 0.0}
```

Mismatch policy: `map_id` or `map_hash` mismatch → `WAYPOINT_MAP_MISMATCH`.

## Map metadata

- `map_id`: sanitized `map_name`
- `map_hash`: SHA-256(SHA256(map.yaml) + newline + SHA256(map image))
- `map_version`: increments when same `map_id` is saved again
- Written into `*_workbay_geometry.yaml` on SAVE_MAP

## RobotState field sources

| Field | Source |
|-------|--------|
| task | `/task/state` |
| motion_allowed | `/motion_gate/allow_motion` (forward only) |
| communication_ready | `/base/link_state` session_ready && transport_connected |
| localized | **TEMPORARY** `/localization_health` |
| battery_voltage | `/base/state`.battery_mv / 1000 |
| safety_state / fault_flags | `/base/state` |
| navigation_state | mapping/patrol/task stage string |

Unavailable numeric fields use `VALIDITY_UNAVAILABLE` until a sample arrives.

## Boundaries

- No product-layer node publishes `cmd_vel`
- Navigation uses Nav2 `ComputePathToPose` + `NavigateToPose`
- Admission does **not** re-implement IMU/comm/gate logic
- Aggregator does **not** stop the base or cancel Nav2

## Launch

```bash
ros2 launch washbot_bringup washbot_product_layer.launch.py plan_only:=true
```

## Tests

```bash
cd ~/ros2_ws
source install/setup.bash
colcon test --packages-select washbot_decision \
  --pytest-args -k 'map_metadata or task_state or waypoint_store or patrol_path or robot_state'
colcon test-result --verbose
```
