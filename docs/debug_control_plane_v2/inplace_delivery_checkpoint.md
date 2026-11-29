# In-place V2 preparation checkpoint

This checkpoint imports the reviewed runtime implementation from
aab37d0c3b5aaadb3639ad92194591d623de0caf into the formal source workspace
/home/sunrise/ros2_ws, on refactor/debug-control-plane-v2-delivery based on
4b88a768d4c1714c5b07d55e5388e8d8b9837f32. It does not deploy or switch production.

## Delivered execution

- Finite real Protocol5 receive-only observation of actual UDP telemetry, with
  protocol/firmware/capability, identity coherence, sample sequences, timestamp
  domains and freshness assessed separately from motion authorization.
- Real ROS observation, source PID/birth/config/install provenance, declared
  parameter discovery, topic QoS and TF evidence. Actual Humble metadata and
  FastDDS compatibility fixes are included.
- Reviewed finite LiDAR and robot_state_publisher starts with device occupancy
  checks; EKF start refuses absent verified wheel/IMU inputs.
- Real original 48.1, 48.1-legacy and 48.2 software components can load in a fresh
  network namespace with UDP-only loopback DDS. Nav2 is configured to INACTIVE,
  never activated; no task goal or real authorization bridge is launched.
- Native finite utilities 1, 31.1, 32.2, 32.3 and acceptance 37/38/39 use reviewed
  typed operations directly. Unsupported 39 evidence promotion remains rejected.
- Field mode 51 uses the existing reviewed Python photo component, without
  executing debug.sh. Camera-only RGB and depth capture was exercised on the OAK.
  Its motion branch is explicitly unavailable. Existing camera compatibility
  bytes remain protected field changes, not silently incorporated in the freeze.
- Verified finite-session stop and foreground TTY supervision use the existing
  Supervisor/SessionRunner. External processes cannot be stopped through reuse.
- Workbay receiver retains post-request task transitions across evidence fsync,
  preventing loss of a short FOLLOW state before monitor begins.

## Evidence and validation

Raw evidence is outside Git:
- /home/sunrise/washbot_audit/20261013T1620_inplace/
- /home/sunrise/washbot_audit/20261015T173650_delivery/

October 13 real evidence: real-observe-third.json, real-lidar-tf-parameters.json,
stack-nav2-first.json, stack-legacy-third.json, stack-semantic-first.json,
photo-real-first.json. These precede this commit; their old source identity must
not be rewritten to claim validation of a newer SHA.

October 15: workbay-transition-regression.log passed all 4 targeted ROS cases;
control-and-relation.log passed 21; cli-regression.log passed 17;
inventory-regression.log passed 13. The first full offline run had 324 passed,
64 skipped, 3 failures: the two reviewed field camera freeze differences,
a cloud/field inventory compatibility bug, and an invalid new test fixture.
The last two were fixed and their affected tests rerun. The strict cloud freeze
test is deliberately retained; verify_field_delta.py separately verifies exact
reviewed field hashes against the unchanged original 597-file manifest.
A local field baseline mismatch is not labelled cloud freeze PASS.
Post-commit installed/ROS/CI results belong in a subsequent evidence record.

## Reproducible candidate build and usage

All commands run in /home/sunrise/ros2_ws. Source /opt/ros/humble/setup.bash in
a controlled shell. Build only washbot_debug_control after its recorded minimal
dependencies, using:

    CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base log_v2 build --base-paths src --build-base build_v2 --install-base install_v2 --packages-select washbot_debug_control --executor sequential

Candidate entry: src/washbot_debug_control/scripts/debug-v2
Commands: list, describe, plan, run, status, stop, sessions, config, explain,
diagnostics, prepare-real, prepare-stack, run-isolated-follow.
prepare-real requires --backend real_readonly.
prepare-stack requires --backend isolated_real_components.
run-isolated-follow requires the separate explicit test opt-in, domain187,
localhost-only, motion lock, and --backend isolated_ros_fake.

Production debug.sh remains 11865 lines (11852 cloud lines plus reviewed field
photo additions). The candidate thin entry is not the production entry.

## Remaining delivery gates

Status: V2_RUNTIME_PARTIAL. HARDWARE_ACCEPTANCE_PENDING.

13 entries have bounded native adapters; 82 lack a complete native mode run
(including the 8 historically legacy-only entries), and 3 retain explicit locks.
Preparation of the three workbay profiles is not counted as completing their
real task runners. Registry availability is not hardware authorization.

CODE_NOT_IMPLEMENTED:
- Safe passive cold-start base driver; the actual constructor sends control
  frames and teardown sends QuickStop, so the real driver remains blocked.
- Real motion admission/task dispatch/monitor/stop bindings and durable handoff.
- Full mapping, navigation49, manual/calibration and remaining mode adapters.
- NFC runtime branch, 39 evidence promotion and 51 motion branch.
- Full old Bash responsibility removal and approved retirement decisions.

RUNTIME_NOT_VERIFIED:
- Real ROS wheel/IMU/odom/EKF path while the host driver is absent.
- Complete semantic/camera pipeline readiness for 48.2.
- Remaining adapter branches without actual source/parameter evidence.

HARDWARE_NOT_READY:
- Last observed MCU was inhibited, fault_code 1793; generation/rearm from a host
  driver were NOT_OBSERVED. Observation never clears these states.

SAFETY_ACCEPTANCE_PENDING:
- Supervised rearm, motion, emergency/physical stopping, accuracy and calibration.
  Zero wheel speed, zero command, process exit and cleanup are not physical-stop
  proof. No real rearm, START, action goal, velocity or persistent write was sent.

No main/protocol5 merge, force-push, production install overwrite, service change,
external process termination or production entry replacement occurs here.
Rollback uses Git history/backups; there is no executable Legacy fallback added.
