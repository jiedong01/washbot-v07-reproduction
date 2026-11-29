# Mapping 参数归属

## CURRENT

不复制生产候选 YAML，直接引用以下唯一来源：

- `washbot_bringup/config/ekf_localization.yaml`
- `washbot_bringup/config/slam_toolbox_mapping.yaml`
- `washbot_bringup/config/slam_toolbox_localization.yaml`
- `washbot_bringup/config/nav2_params.yaml`
- `washbot_description/urdf/washbot_navigation.urdf.xacro`

本包的 `validation_contract.yaml` 只定义验证合同、安全默认值和期望接口，不重新定义 EKF/SLAM/Nav2 参数。

## LEGACY

- `washbot_bringup/launch/c1_lidar_tf.launch.py`：独立 C1 调试入口；与导航 RSP 同启会重复静态 TF。
- `washbot_description/launch/washbot_scan_test.launch.py`：Gazebo/旧 2D SLAM 测试，含仿真 TF 和历史硬编码路径。
- `washbot_description/launch/washbot_rtabmap_*.launch.py`、`carwash_sim`：历史 3D/RGB-D 仿真，不属于当前 C1 + EKF + SLAM Toolbox 生产候选链。
- 旧文档中的 `map_server + AMCL`：没有当前项目专用 AMCL 配置，不是本轮定位候选。

## EXPERIMENTAL

- 本包的离线 rosbag replay、raster map load、RViz 与诊断入口。
- 所有结果最多标记 `PASS_OFFLINE` 或 `PASS_STATIC`；在现场验收前不得转为生产配置。
