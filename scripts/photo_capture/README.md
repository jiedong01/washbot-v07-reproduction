# Protocol 5 capture workflow (historical menu 51)

The numbered commands below document the former Protocol 5 menu. For current camera capture, open the camera workflow from `src/washbot_debug_control/scripts/debug-v2`. See the [workspace README](../../README.md).

Camera only (default, no chassis velocity publisher):

```bash
cd /home/sunrise/ros2_ws
bash debug.sh 51
```

Manual movement requires an already running, authorized Protocol5 base stack:

```bash
bash debug.sh 51 --motion
```

The terminal requests exact `PHOTO MOVE` confirmation. Base link, odometry,
Protocol5 session, emergency state, ultrasonic state and `motion_allowed` must
be healthy. Another motion publisher, Mode48 or Nav2 controller rejects movement.
The existing Protocol5 keyboard gate remains the authority. Missing base startup
or authorization leaves camera capture available; this mode never writes MCU
configuration or starts an unguarded chassis driver.

Keys: W forward, A/D turn, S requests reverse but the existing Protocol5 gate
rejects reverse because no rear safety source is validated. SPACE/X stop;
R RGB PNG; P point cloud PLY plus PNG preview; C synchronized RGB + cloud;
V original depth (16-bit PNG, or NPY for float depth); Q exit.
Hold/repeat movement keys; no key for 0.6 seconds stops. Speed starts at
0.025 m/s and 0.12 rad/s. +/- adjust within 0.01–0.03 m/s and 0.05–0.15 rad/s.
Capturing stops the manual command before waiting for frames.

Every capture waits for post-key acquisition timestamps and post-key receipt,
rejects frames older than one second, and times out after five seconds. C requires
RGB/cloud stamp separation <=50 ms; otherwise it reports CAPTURE UNSYNC or missing
fresh frames. R and P do not require the other stream. Disk work runs in a worker
so the keyboard and safety heartbeat remain responsive.

Camera reuse: use existing RGB-D ROS topics; only open an unowned OAK when no RGB
publisher exists. A process check and an advisory camera lock prevent duplicate
starts by this mode. DepthAI device-open errors remain bounded and visible. The
existing OAK USB2 driver is instantiated without changing its pipeline, with the
existing YAML configuration. Its EEPROM calibration is saved when this mode owns
the camera. Existing external drivers may not expose extrinsics; metadata then
marks them unavailable. USB HIGH means USB2 and is shown honestly.

Point clouds: reuse a camera PointCloud2 stream when present. Otherwise launch the
installed `depth_image_proc/point_cloud_xyzrgb_node`, after checking the existing
aligned-depth topic's calibration, matching frames and dimensions. It uses the
original RGB resolution. XYZ are meters; nonfinite points are discarded, RGB is
retained. The existing PLY writer is reused. Preview failure never deletes the PLY.

Capture metadata records ROS stamps, host/key time, measured pairing delta, camera
intrinsics/extrinsics availability, frames, fresh odom pose when available, TF when
available, command and file paths. The existing OAK driver stamps aligned depth
with the paired RGB acquisition time; its hardware pair delta is also recorded.

Outputs: `/home/sunrise/ros2_ws/captures/photo_mode/<timestamp>/` with `rgb/`,
`pointcloud/`, `depth/`, `metadata/`, and `session_summary.yaml`. Exit prints counts,
every saved file and the absolute session path. Q clears velocity immediately;
when motion was enabled, repeated zeros and fresh measured base velocities are
checked for at least 0.5 seconds, with a two-second confirmation timeout. Failure
is reported as `ZERO_SENT_STOP_UNCONFIRMED`. Camera-only mode reports that no
motion writer existed. Only child processes started by this session are stopped.

No build is required. Existing modes and installed ROS packages are reused.

```bash
ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1 python3 scripts/test_photo_capture.py
python3 scripts/test_photo_capture_integration.py
WASHBOT_DRY_RUN=1 bash debug.sh 51
bash debug.sh 51 --test-keys rpcvq   # real camera, no movement; capture-only test
```

The integration test forces domain 219 and localhost-only, generates synthetic
RGB-D, runs the installed point-cloud converter, verifies PNG/PLY/metadata and
cleanup, and writes only `.git/photo-synthetic-tests/`. Synthetic files are not
real camera evidence. Hardware failures and movement validation are reported
separately in the delivery report. No commit or push is performed by this mode.
