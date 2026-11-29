# washbot_sight perception

Polygon TF integration (formerly `washbot_perception_integration`), now under
`washbot_sight/perception`.

## Build & test

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
env CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 \
  colcon --log-base log_v2 build --base-paths src --build-base build_v2 --install-base install_v2 --packages-select washbot_sight \
  --executor sequential --parallel-workers 1 --symlink-install
source install_v2/setup.bash
export ROS_DOMAIN_ID=118 ROS_LOCALHOST_ONLY=1
colcon --log-base log_v2 test --base-paths src --build-base build_v2 --install-base install_v2 --packages-select washbot_sight \
  --executor sequential --parallel-workers 1
colcon test-result --test-result-base build_v2/washbot_sight --verbose
```

The former perception smoke check used menu 33.1. Current debug workflows are listed by `src/washbot_debug_control/scripts/debug-v2 list`.

Topics remain `/washbot/perception/*`; only the ROS package name changed to
`washbot_sight`.
