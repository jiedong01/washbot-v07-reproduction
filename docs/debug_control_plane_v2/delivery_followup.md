# Delivery follow-up: native diagnostics and execution boundaries

The preceding imported/preparation checkpoint is
6461a1f2c559c1780553cd853966bf85d7cd0ac7. Its push workflow
https://github.com/Aatrox114/washbot_ros2/actions/runs/38717757877
completed successfully for that exact head. Test, original freeze, Bash syntax,
phase25 audit and commit-diff job steps all ran successfully.

Its installed V2 files/configs (57 entries) matched source hashes. The real
preparation session 20261015T100627_mode48_1_54d3c383a57a received 400 base,
400 IMU, 80 system and 9 device telemetry samples in an 8-second packet window,
plus 36 samples on each scan topic and a real static TF message. Communication
was READY for passive telemetry; MCU fault 1793 and motion DENIED remained.
No ROS base/wheel/IMU/odom source existed, so EKF start was blocked. Own LiDAR/TF
processes were cleaned. External task processes remained alive.

The full isolated ROS regression for that checkpoint's unchanged workbay
implementation finished with 64 passed in 1126.19 seconds. Later edits in this
follow-up affect preparation/native/session recording; they do not relabel that
run as validation of this newer implementation. Source and installed file hashes
and raw results are under /home/sunrise/washbot_audit/20261015T173650_delivery.

## New execution behavior

- 42.3 is a native read-only ROS graph diagnostic using the original service,
  topic, node and isolated-motion-publisher checks. Missing prerequisites are
  structured evidence, and PASS_GRAPH_CONTRACT never means sensor or motion
  readiness. The old checker Shell is source evidence only, never executed.
- Task observation derives its expected heartbeat interval from the frozen
  task_manager source. Latest-sample freshness and measured inter-frame gaps are
  separate. Missing/stale task data cannot be reported IDLE. Existing MCU,
  sensor, motion/authorization freshness limits are unchanged.
- Native utility forwarded inputs that lack an adapter are explicitly rejected.
  All native typed execution contracts are rebound before creating a session.
- Camera and isolated software-stack backends reject altered argv or motion
  parameters at execution time, before starting components.
- Final finite-session manifests retain external read-only process identity and
  running state after cleanup. Cleanup does not imply those processes exited.

Affected pre-commit regressions: 46 adapter tests and 16 session/control tests
passed. Post-commit real/installed and CI evidence is recorded separately in the
same audit directory; it must retain its actual tested SHA.

## Delivery state

V2_RUNTIME_PARTIAL; HARDWARE_ACCEPTANCE_PENDING.
14 entries now have bounded native adapters, 81 do not have a complete native
mode run (including the 8 historical legacy-only entries), and 3 remain locked.
The three real controller preparation profiles are additional finite preparation
scopes, not complete native motion modes. Some native branches remain blocked
(e.g. 39 evidence promotion and 51 motion).

Production debug.sh: 11865 lines before and after this work. The 23-line candidate
bootstrap is src/washbot_debug_control/scripts/debug-v2, not a production switch.
No legacy execution fallback, real rearm, START, motion action, velocity command,
MCU persistent write, systemd change, external-process termination, algorithm
change, or safety-threshold relaxation was performed.

The prior checkpoint report lists the remaining runtime adapters and physical
acceptance gates. Full mapping/navigation/manual/calibration and the remaining
legacy modes still require implementation; this is not merely a hardware-test
gap. Entry replacement is not approved by these partial results.
