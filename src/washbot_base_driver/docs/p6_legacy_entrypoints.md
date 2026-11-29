# Legacy installation entrypoint audit for the P6 RC1 candidate

This is a static source/installation audit, not evidence of hardware behavior.
The executable names below refer to `lib/washbot_base_driver/`. The old
`base_driver_node.cpp` remains available only as the explicitly built,
non-installed isolated-test target; the production same-name node is RC1.

| Installed name | Candidate policy and reason |
| --- | --- |
| protocol41_bench_motion | Explicit refusal stub; publishes legacy Twist. |
| protocol41_keyboard_teleop | Explicit refusal stub; publishes legacy Twist/rearm. |
| simple_chassis_teleop | Explicit refusal stub; publishes Twist/mode/rearm. |
| simple_chassis_straight_traj | Explicit refusal stub; publishes Twist/mode/rearm. |
| protocol43b_fake_probe | Explicit refusal stub; publishes Twist and imports keyboard motion. |
| test_protocol5_loopback | Explicit refusal stub; starts old driver and fake/observe modes. |
| protocol5_loopback | Only offline `accept`; `fake` and `observe` are rejected. Observe publishes legacy mode/camera commands. |
| fake_mcu_protocol4 | CLI explicitly refused; pure in-memory controller API remains importable for protocol44_fake_probe. |
| protocol44_network_fault_proxy | Only offline `--self-test`; packet forwarding is rejected. |
| protocol5_imu_covariance_calibration | static, merge and self-test retained; slow motion mode refused. Invalid IMU components are excluded from collection. |
| protocol5_spray_check | ROS read-only observation retained; direct UDP bind/fallback refused. No spray command is sent. |
| protocol42_odom_check | Retained read-only ROS observation. |
| protocol42_startup_check | Retained read-only ROS parameter queries and observations. |
| protocol43_ultrasonic_check | Retained legacy read-only observation; P6 owner neither publishes nor gates on ultrasound. |
| protocol43_obstacle_recorder | Retained legacy read-only recorder. |
| protocol43b_acceptance_check | Retained offline evidence validation. |
| protocol44_prerequisite_check | Retained offline evidence validation. |
| protocol44_fake_probe | Retained offline in-memory fake-controller probe; does not start the fake CLI. |
| protocol44_maintenance_check | Retained offline evidence validation. |
| protocol44_acceptance_check | Retained offline evidence validation. |
| protocol44_bench_recorder | Retained read-only recorder. |
| protocol44_step41_check | Retained offline evidence validation. |
| protocol44_brake_recorder | Retained read-only recorder. |
| protocol44_ultrasonic_recorder | Retained legacy read-only recorder; not an RC1 ultrasonic gate. |
| protocol44_step42_check | Retained offline evidence validation. |
| protocol44_maintenance_recorder | Retained read-only recorder; used by an existing legacy maintenance launch. |
| protocol44_step43_check | Retained offline evidence validation. |
| protocol44_base_acceptance_recorder | Retained read-only recorder. |
| protocol44_step44_check | Retained offline evidence validation. |
| protocol5_imu_axis_calibration | Retained read-only sampling/analysis; invalid IMU components are excluded. Manual movement prompts are not movement commands or authorization. |
| protocol5_imu_static_acceptance | Retained read-only P5-specific check; its legacy diagnostics are not an RC1 acceptance. |
| tf_edge_probe | Retained read-only TF graph probe. |

The existing P4/P5/old-6.0 YAML files remain as historical data; normal launch
defaults to the new RC1 YAML and the RC1 owner explicitly rejects those old
protocol parameters. The old code and historical configurations do not prove
compatibility with RC1.

The first-phase menu-3 photo and measurement code uses
`washbot_debug_control/photo.py`, `camera.py`, the photo capture component,
`washbot_sight`, and read-only geometry; static audit found no call from those
paths to the blocked legacy base-driver tools. Their source and existing
installations were not modified, and no real camera was run. Manual
menu 2 now enters the RC1 web workflow and the installed RC1 owner. Historical
absolute-heading P6 (wire `0x01`, `HEADING_MOTION 0x62`) is deprecated for field use.
Its `protocol6.hpp` is used by the non-installed `base_driver_sim_isolated` and
`test_protocol6`. The `washbot_protocol4` library also serves P4/P4.4/P5 tests
and the isolated driver, so it stays available to those consumers.

Physical dual-bay start is gated. The historical dual-bay simulation still
passes old `6.0` parameters to the RC1 program and needs a separate isolation
review before reuse. See [legacy P6](../../../docs/protocol6.md) for the
historical wire format, [RC1 developer notes](protocol6_rc1_developer.md) and
[RC1 owner](p6_owner_rc1.md) for current behavior.
