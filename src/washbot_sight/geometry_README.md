# washbot_sight geometry

Mask + aligned depth → metric camera-frame Polygon (formerly
`washbot_vision_geometry`). Lives under `washbot_sight.geometry`.

Upstream inference is **PIDNet-XL** (640×320; placeholder C=19, production
merged8 C=8). Geometry itself only consumes masks and is model-agnostic.

## Build & test

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
env CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 \
  colcon --log-base log_v2 build --base-paths src --build-base build_v2 --install-base install_v2 --packages-select washbot_sight \
  --executor sequential --parallel-workers 1 --symlink-install
source install_v2/setup.bash
export ROS_DOMAIN_ID=141 ROS_LOCALHOST_ONLY=1
colcon --log-base log_v2 test --base-paths src --build-base build_v2 --install-base install_v2 --packages-select washbot_sight \
  --executor sequential --parallel-workers 1
```

The former geometry smoke checks used menus 32–34. Current debug workflows are listed by `src/washbot_debug_control/scripts/debug-v2 list`.

Topics remain `/washbot/perception/vehicle_polygon_camera` etc.

## USB2 RGB-D source

Production OAK capture uses forced USB2 plus host-side calibrated reprojection:

```bash
ros2 launch washbot_sight oak_usb2_rgbd.launch.py
```

The node is the sole OAK owner. Do not run `run.py`, `oak_rgbd_preflight`, or
another DepthAI process at the same time. It publishes synchronized messages:

- `/washbot/camera/color/image_raw` (`bgr8`)
- `/washbot/camera/aligned_depth_to_color/image_raw` (`16UC1`, millimeters)
- `/washbot/camera/color/camera_info`
- `/washbot/camera/rgbd_diagnostics`

RGB and left depth remain at their native configured sizes until the left-depth
pixels are back-projected, transformed with OAK factory extrinsics, and splatted
into the RGB image with a nearest-surface z-buffer. RGB/depth packets outside the
configured timestamp tolerance are dropped rather than combined with a reused
latest frame. Invalid and unfilled depth remains zero.

DepthAI 3.8 can deadlock while stopping an active USB2 pipeline. The ROS entry
point therefore isolates camera ownership in its own process and exits that
process directly on shutdown; runtime stream stalls exit with a non-zero status
and require an OAK power cycle before restart.
