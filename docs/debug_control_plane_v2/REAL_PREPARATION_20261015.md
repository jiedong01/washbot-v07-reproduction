# Washbot Debug Control Plane V2 Delivery Refactor Report

Status: **V2_RUNTIME_PARTIAL**. **HARDWARE_ACCEPTANCE_PENDING**.
The requested complete replacement is not finished; production entry replacement
and V2_DELIVERY_CANDIDATE gates are not met.

1. **Remote workspace / Git.** All changes, builds, tests and Git operations ran
   over SSH on washbot, /home/sunrise/ros2_ws. Delivery branch:
   refactor/debug-control-plane-v2-delivery. Base:
   4b88a768d4c1714c5b07d55e5388e8d8b9837f32. Implementation checkpoints:
   6461a1f2c559c1780553cd853966bf85d7cd0ac7 and
   cc348e7300f7df889a0675d4eb05ba64c76abdb3. Subsequent report-only commits
   do not change the tested implementation. No protocol5/main merge or force push.

2. **Architecture.** Existing Registry, typed contracts, SessionRunner, Supervisor,
   ROS adapters and artifact/session storage were reused. Native operations are
   rebound at execution. Real preparation, isolated fake workbay execution and
   isolated real-software loading are separate explicit backends, without fallback.

3. **Bash replacement.** debug.sh remains 11865 lines, including the 13 pre-existing
   photo lines beyond the 11852-line cloud baseline. No business function was deleted.
   Candidate bootstrap is 23 lines; the all-mode replacement gate is not met.

4. **Mode coverage.** 97 original entries plus field51 are retained. Historical
   91-entry runner grouping and the 597-file cloud freeze remain distinct from field
   extension evidence. No legacy mode was silently dropped or declared obsolete.

5. **Native scope.** Fourteen entries have bounded native adapters:
   1, 31.1, 32.2, 32.3, 35, 37, 38, 39, 42.3, 48.3, 50.1, 50.2, 50.3, 51.
   This is adapter availability, not fourteen complete hardware acceptances.
   32.2/32.3 retain their instruction-display behavior. 39 promotion and 51 motion
   remain refused. 73 entries remain static-only, 8 historical legacy entries
   remain unimplemented, and 3 dangerous entries remain locked.

6. **Code gaps.** Real workbay motion admission/task dispatch/monitor/abort binding;
   safe passive base-driver cold start; full mapping/navigation49/manual/calibration
   and remaining mode runners; NFC runtime branch; durable process handoff;
   complete camera/semantic preparation; 39 evidence promotion and 51 motion.
   These are implementation gaps, not all merely device-test gaps.

7. **Real data.** Session 20261015T103606_mode48_1_01339346a070 on cc348e7 observed:
   MCU 192.168.10.5:20001 over eth0; Protocol5.0, firmware0.0.1, capability27,
   boot1/session echo0. Eight seconds yielded base400, IMU399, system80, device8.
   Communication was READY for passive telemetry only. Fault1793, ERROR and motion
   DENIED remain. Host generation/link/rearm are NOT_OBSERVED.
   LiDAR /scan_raw and /scan each had 37 real samples (~10.7 Hz); frame rplidar_link,
   serial by-id to ttyUSB0, actual baud460800. Last receive ages were ~11 ms and
   ~2.4 ms against unchanged 300 ms scan freshness. Publisher PIDs were33956/33958;
   actual QoS, GIDs and declared parameters are saved. GID-to-message metadata is
   unavailable in this Humble build and explicitly recorded as such; process
   association is correlation, not cryptographic identity.
   Static TF from PID33941 was observed. Dynamic odom->base_footprint, ROS wheel
   odometry, ROS IMU and odom were absent; EKF start refused those missing inputs.
   Raw IMU telemetry is not labelled a working ROS/EKF path.

8. **Supervisor.** Own LiDAR/TF/process groups were stopped; finite capture exited.
   External task_manager1514 and robot_state_aggregator1516 remained running with
   unchanged birth identities. Final manifests retain those read-only records.
   A real passive observation session was canceled using V2 stop:
   20261015T104432_mode48_1_b3ac4c13b6a4 -> USER_ABORT/CLEANED,
   CLEANUP_CONFIRMED. No physical-stop claim follows from this result.

9. **Safety.** No real rearm, enable, START, movement goal, velocity, persistent MCU
   write or external-process stop occurred. Real driver start remains blocked:
   its constructor sends control frames and teardown emits QuickStop. Original
   motion/sensor safety thresholds were not relaxed. Task heartbeat observation
   is separate from safety authorization.

10. **CLI/menu.** Candidate supports list/describe/plan/run/status/stop/sessions/
    config/explain/diagnostics and the explicit preparation backends. Numeric and
    photo aliases, malformed menu input, foreground TTY, stop identity mismatch,
    motion-session refusal, repeated cleanup and external survival were tested.
    Native42.3 produced specific missing-topic/node failures on the current real
    graph. Its graph-contract result is not full sensor readiness.

11. **Deleted Bash logic.** None; deleting remaining required functions now would
    lose functionality. V2 executes no old debug.sh fallback. Historical parsing
    still exists for unconverted planning/audit paths and must be removed before
    complete entry replacement.

12. **Retained bootstrap.** Only the candidate wrapper is thin: controlled Humble
    and install_v2 setup, clean environment, motion lock, CLI exec. Production
    debug.sh and washbot.service remain unchanged.

13. **Tests / CI.** 6461a1f: full isolated ROS suite64 passed. cc348e7: ROS adapter11
    and three profile normal flows passed; three real software stacks loaded and
    cleaned; real preparation, real camera, real passive cancellation and installed
    native CLI checks ran. cc348e7 CI:340 passed/64 intentionally ROS-only skipped;
    strict cloud freeze, phase25 audit, Bash syntax and commit diff also passed.
    https://github.com/Aatrox114/washbot_ros2/actions/runs/38721188913
    Raw logs retain their original SHA. Local strict freeze detects the two known
    field camera differences; the separate exact-hash field check passes. That
    local cloud mismatch was not hidden or relabelled PASS.

14. **Filesystem.** Current root mount rw; actual root/V2 write-fsync-read-rename-
    delete probes passed. No EROFS/EIO occurred in these runs. Historical ext4 risk
    remains recorded. About4.9 GiB remained; builds were V2-only and sequential.

15. **Algorithm / field integrity.** Eleven protected files match original field
    hashes, including production debug.sh and both camera compatibility files.
    Existing photo Python components were included without changing their bytes.
    Other field changes, .gitignore and existing logs remain uncommitted.
    Original cloud freeze manifest was not altered.

16. **Available commands.** From /home/sunrise/ros2_ws:
    src/washbot_debug_control/scripts/debug-v2 list
    src/washbot_debug_control/scripts/debug-v2 diagnostics
    src/washbot_debug_control/scripts/debug-v2 prepare-real 48.1 --backend real_readonly
    src/washbot_debug_control/scripts/debug-v2 prepare-stack 48.1 --backend isolated_real_components
    src/washbot_debug_control/scripts/debug-v2 run 42.3
    src/washbot_debug_control/scripts/debug-v2 run 51 --input capture_keys=rvq --input start_camera=true
    Commands can fail on missing current dependencies and never fill them with fake
    data. run48.1/48.1-legacy/48.2 remain unavailable for real task execution.

17. **Physical acceptance pending.** MCU fault/inhibit diagnosis, safe supervised
    driver/authorization admission, real wheel/IMU/odom/EKF and dynamic TF,
    real task safety/cancel/stop integration, physical emergency stop, motion
    accuracy/calibration, and full camera/semantic readiness remain required.
    Static wheel speed, zero command, task completion and process exit do not
    prove physical stopping.

18. **Checkpoints / rollback.** Both implementation commits were normally pushed
    to the delivery branch. No deployment switch occurred; production still uses
    its existing entry/install. Source backups and field hashes remain under
    /home/sunrise/washbot_audit/20261013T1620_inplace and
    /home/sunrise/washbot_audit/20261015T173650_delivery. Git history and those backups
    support reviewed rollback; no parallel legacy giant script was introduced.

| Profile | Actual software preparation on cc348e7 | Remaining execution blocker |
|---|---|---|
|48.1|Original Nav2+BT+perception: seven nodes configured to INACTIVE; cleanup complete|No real task/admission adapter or wheel/IMU/odom path; no activation/goals|
|48.1-legacy|Original vehicle_geometry_follow and rectangle wheel-stop loaded; cleanup complete|Same real task/stop and data prerequisites; long-term retention unavailable|
|48.2|Original vehicle_lidar_follow, tagged keyframe and wheel-stop loaded; cleanup complete|Semantic image/data readiness unproved; photo51 does not prove this full chain|

Real camera session20261015T103917_mode51_28908b361357 saved one RGB and one depth
image with DepthAI2.32.0.0, then cleaned up. Point cloud/calibration were not tested.
Real preparation and real-stack runs used no fake data. The separate64-case
workbay regression used explicit fake ROS peers with real interface types; it is
not Protocol5 hardware acceptance.

Detailed source/install hashes, observation windows, samples, PIDs, configurations,
session results and evidence hashes: real_preparation_20261015.json and the remote
audit directory above.
