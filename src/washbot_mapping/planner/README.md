# washbot_mapping planner (polygon + FollowPath)

Package: `washbot_mapping` (topics keep `/washbot_planner/*` prefix).

## Nodes

| Executable | Role |
|------------|------|
| `planner_node` | vehicle polygon → closed Path (+ YAML export) |
| `path_follower_adapter` | Path → Nav2 `FollowPath` (default execution off) |
| `test_vehicle_polygon_publisher` | artificial rectangle/trapezoid + fake odom |
| `envelope_polygon_publisher` | wheel-stop snapshot → 4-corner polygon |

## Launches

```bash
# Bench demo (odom, artificial polygon, execution_enabled:=false)
ros2 launch washbot_mapping washbot_planner_demo.launch.py

# Real-map follow (envelope snapshot, prescribed start, export under maps/mapping)
# Offline 48.3 wheel_stops YAML:
ros2 launch washbot_mapping washbot_planner_follow.launch.py \
  frame_id:=map use_prescribed_start:=true start_x:=0.0 start_y:=0.0 \
  snapshot_file:=~/ros2_ws/maps/semantic/MAP_wheel_stops.yaml \
  execution_enabled:=false
```

Export service: `/washbot_planner/export_path` (`std_srvs/Trigger`).
The former menu 49 used the posegraph and wheel stops for Nav2 FollowPath with the chassis locked. Current debug commands are listed by `src/washbot_debug_control/scripts/debug-v2 list`.
