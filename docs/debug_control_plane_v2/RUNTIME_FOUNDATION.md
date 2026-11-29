# Phase 2 runtime foundation

Implemented code is separate from frozen algorithm/node/launch/config files. Original source integrity is now checked against Git blob bytes with `ls-tree` and `cat-file --batch`, avoiding LFS smudge downloads and avoiding baselining modified working-tree files.

| Area | Implemented | Remaining boundary |
|---|---|---|
| Environment | Pure EnvironmentPlan, sourced EffectiveEnvironment, positional bootstrap argv, device values read from frozen defaults, env CLI | ROS-compatible interpreter/source setup still required for live in-process ROS adapters |
| Supervisor | start, poll, wait, timeout, stop, bounded group signaling, reverse rollback, unexpected exit | Escaped setsid descendants and residual groups after leader exit are unresolved; cleanup fails explicitly |
| Ownership | retained handle/birth identity, same-command/environment reuse, external identity snapshots, explicit in-process handle transfer | No PID-file adoption, restart recovery or long-lived session owner daemon |
| Lifecycle | shared ProgramRunner, immediate state persistence with reasons, adapter preflight, START, typed errors, cleanup before COMPLETED | Seven representative programs remain blocked before effects |
| Readiness | lazy rclpy context/executor, graph/endpoints, receive-age/rate, TF, parameters, lifecycle, services/actions | Full original Protocol5/sensor/admission/lease checks are not yet connected |
| Safety | typed existing Trigger stop, state observation, no new rearm/authorization publisher, independent persistent-write guard | No live motion adapter enabled; generation/recovery remains with existing bridge |
| Artifacts | native 48.3 orchestration, exact producer YAML copy, hashes, source paths, unknown-frame/session handling | Acquisition provenance still UNKNOWN; navigation cannot assume export-session equivalence |

Mode 35 reuses the original signed-release checker, adds its supported JSON output argument and records that report as an artifact. A checker FAIL remains a failed session; native execution does not assert the existing evidence is accepted.

Mode 48.3 has actual exporter code behind ProgramRunner. It is tested through synthetic ROS/process adapters, not on ROS or hardware. Modes 46, 46.1, 47, 48.1, 48.1-legacy, 48.2 and 49 have compiled RuntimePrograms with real argv/source links but explicit blockers. Their registry implementation remains legacy_passthrough. No automatic fallback executes the old script.

The original 91 pending modes are grouped in RUNNER_ARCHETYPES.md / runner_archetypes.json. Representative command arrays come from frozen source definitions, while application math/thresholds remain in existing modules/configuration. YAML currently identifies runtime factories/source contracts; full dynamic profile extraction is not complete.

API signature review used upstream Humble sources: [SerializePoseGraph](https://github.com/SteveMacenski/slam_toolbox/blob/humble/srv/SerializePoseGraph.srv), [ActionClient](https://github.com/ros2/rclpy/blob/humble/rclpy/rclpy/action/client.py), [TransformListener](https://github.com/ros2/geometry2/blob/humble/tf2_ros_py/tf2_ros/transform_listener.py). This review is not ROS runtime validation.

Final status remains V2_PARTIAL_MIGRATION. Missing ROS is not the only reason: representative motion orchestration still has implementation blockers. See UBUNTU_HUMBLE_VALIDATION.md for the unexecuted follow-up validation matrix.
