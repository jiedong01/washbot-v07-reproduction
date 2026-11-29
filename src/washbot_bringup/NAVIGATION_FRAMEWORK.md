# WashBot 2D navigation framework

This framework is the real-robot architecture for C1 LaserScan, wheel-odometry
fusion, SLAM Toolbox, and Nav2. It is a configuration and launch framework; it
has not yet been calibrated or validated through real autonomous motion.

## Interfaces and TF ownership

| Interface or transform | Owner |
|---|---|
| `/scan` (`rplidar_link`) | C1 lidar or an external scan source |
| `/wheel/odom` | `washbot_base_driver` |
| `/odom` | `robot_localization` EKF |
| `map -> odom` | SLAM Toolbox only |
| `odom -> base_footprint` | EKF only |
| `base_footprint -> base_link` | navigation robot state publisher |
| `base_link -> rplidar_link` | navigation robot state publisher |
| `/cmd_vel_nav` | Nav2 controller and behavior servers |

Do not start `c1_lidar_tf.launch.py` with either navigation launch file. It
would duplicate `base_link -> rplidar_link`.

Protocol 4.2 legacy mapping keeps its existing separate base-driver contract.
The new Protocol 4.3 real mapping/localization entries instead use:

- command input fixed to `/cmd_vel_real_test` for supervised manual motion;
- odometry output on `/wheel/odom`;
- `protocol_version=4.3`;
- `publish_tf=false`;
- `max_vx=0.05`, `max_wz=0.10`, and `autonomous_mode=false`;
- an independently reviewed real Protocol 4.3-B acceptance file.

Use root menu 14.4 for Protocol 4.3 supervised mapping, 27 to save a raster
map and SLAM Toolbox pose graph as one hashed artifact set, and 28 for saved
map localization. Modes 27 and 28 never infer map quality from file creation;
mode 28 requires a separately reviewed closed-loop quality acceptance.

The EKF currently fuses only `linear.x` and `angular.z` from `/wheel/odom`.
Its input message uses child frame `base_link`, so the fixed
`base_footprint <-> base_link` transform must exist whenever the EKF runs.
The base-driver 4.2 validity state machine suppresses invalid samples before
they reach the EKF. The EKF alone owns `odom -> base_footprint`.

SLAM Toolbox mapping and localization are mutually exclusive. Localization
requires a base path for a matching pair:

```text
<posegraph_path>.posegraph
<posegraph_path>.data
```

The localization commissioning pose is currently `[0, 0, 0]`. The actual
initial pose must be established before real navigation is activated.

## Control-chain boundary

Nav2 is deliberately isolated from the base driver:

```text
/cmd_vel_nav
  -> cmd_vel_arbiter
  -> velocity_smoother
  -> collision_monitor
  -> motion_gate
  -> /cmd_vel_final
  -> base_driver
```

The navigation launch starts none of the downstream control-chain nodes.
Both `controller_server` and `behavior_server` remap `cmd_vel` to
`/cmd_vel_nav`.

`velocity_smoother` cannot provide upstream-loss safety by itself: after its
input becomes silent it continues limited deceleration output for about
0.85 seconds. The `motion_gate` therefore independently monitors the freshness
of `/cmd_vel_selected` and stops downstream publication when stale.

Stage D completes the separate software chain in
`washbot_motion_chain.launch.py` and `motion_chain.yaml`.  By default it starts
`cmd_vel_arbiter`, Nav2's `velocity_smoother`, Nav2's `collision_monitor`, and
the deployment-locked `motion_gate`.  A dedicated lifecycle manager activates
only the smoother and collision monitor; it does not activate Nav2 navigation
servers.  The launch contains no base-driver node and rejects
`connect_base_driver=true` before creating any process action.  It is not
included by the navigation launches or any `debug.sh` mode.

The `motion_gate` subscribes to `/cmd_vel_selected`,
`/cmd_vel_collision_safe`, and the authoritative Protocol 4 `/base/state`, and
publishes gate status plus the future `/cmd_vel_final` endpoint.  Stage D wires
`/cmd_vel_selected -> /cmd_vel_smoothed -> /cmd_vel_collision_safe`, but
`output_enabled` remains false both in the YAML and the launch override.
Consequently the installed chain reports `deployment_locked` and emits no
final velocity.  This software milestone does not change
`FINAL_MOTION_CHAIN_READY=0` and is not real base acceptance.

Protocol 4.4 adds the versioned `motion_chain_protocol44.yaml` selector without
changing that deployment lock. Use
`washbot_motion_chain.launch.py configuration:=protocol44` for the software-only
chain, or use `washbot_protocol44_bench.launch.py` for the two-node localhost
bench. The bench loads `base_driver_protocol44.yaml`, forces 50 Hz/100 ms
watchdogs, uses `/protocol44/bench/base_cmd` as the only base subscription, and
keeps `/cmd_vel_final` without a base subscriber. It rejects non-loopback UDP,
legacy/upstream command topics, upper velocity sources, and gate output before
starting nodes. This is a zero-motion graph check; it does not start Nav2 or
authorize a real lower controller.

Step 4.1 adds a separate `washbot_protocol44_joint_bench.launch.py` for an
explicitly authorized, mechanically isolated real lower controller. It cannot
be enabled by the localhost bench arguments: it requires two independent
authorization flags, a physical isolation method, non-loopback IPv4 endpoints,
an absolute recorder path, and the fixed unpublished
`/protocol44/joint_bench/base_cmd` input. The launch contains only base driver,
the locked motion gate, and a read-only recorder. `debug.sh` mode 36 captures a
parallel pcap and never promotes the reviewed result to final motion readiness.

The collision monitor currently uses `/scan` and a temporary stop polygon
derived from the unverified 0.40 m chassis-only footprint.  The polygon,
sensor coverage, stopping distance, and timing parameters must be replaced or
accepted from complete robot geometry and supervised real data before motion.

Stage E adds `debug.sh` mode 29 as the managed isolated-check entry.  It
refuses an existing base driver, Nav2 navigation server, motion-chain process,
or velocity publisher before launch.  After startup it requires the smoother
and collision monitor to be active, verifies the expected publisher/subscriber
counts across the four command topics, confirms that `/cmd_vel_final` has no
subscriber, and reads `output_enabled=false` plus `deployment_locked` from the
motion gate.  Any failed check stops the recorded launch process group.  Mode
8 performs normal recorded-process cleanup after a successful check.

Stage F adds `debug.sh` mode 30 for a real upper-controller, zero-motion
review.  Unlike Stage E, it connects the Protocol 4.3 base driver to the real
MCU and feeds the returned `/base/state` into `motion_gate`, but it deliberately
does not start the arbiter, smoother, collision monitor, Nav2, or any velocity
publisher.  The base driver subscribes only to the dedicated
`/cmd_vel_protocol43_gate_review_locked`, which has zero publishers, and
continues its independent zero/STOP polling.  The motion gate remains
`output_enabled=false`; `/cmd_vel_final` has no base subscriber and must
produce no messages during the review.

The external `/motion_gate/reason` remains `deployment_locked`.  A separate
read-only `/motion_gate/policy_reason` reports the decision inside that lock,
allowing real BASE_STATE compatibility to be checked without authorizing
motion.  With healthy real telemetry and no command sources, mode 30 requires
`waiting_for_fresh_command`.  It also reuses the Protocol 4.3 zero-motion
collector, verifies the formal blocking mask `7421902`, and appends the topic
contract, Git SHA, and gate results to the JSON evidence.  Any failure stops
both recorded processes.  Passing Stage F does not validate collision
monitoring, final base command wiring, stopping distance, or autonomous motion.

Stage B rejects `output_enabled=true` while the output remains the formal
`/cmd_vel_final`; isolated tests must select a distinct non-production topic.
Configuration may shorten watchdog timeouts, lower velocity limits, or add
blocking status bits, but cannot relax the Stage B safety contract.

## Temporary geometry and commissioning limits

The costmap footprint is a temporary 0.40 m square derived only from the
current chassis mesh:

```text
TEMPORARY_CHASSIS_ONLY
NOT_SAFE_FOR_REAL_AUTONOMOUS_MOTION
MUST_CONFIRM_FULL_ROBOT_FOOTPRINT
```

Before real autonomous motion, confirm the complete deployed envelope,
including brush arms, bumpers, hoses, moving implements, installation error,
and the required safety margin. Also confirm C1 usable range, obstacle and
raytrace ranges, `base_link` height, effective wheel separation, wheel radius,
odometry covariance, and all Nav2 tuning values.

Mode 15 remains the disconnected generic Nav2 framework. Mode 28 deliberately
passes `start_nav2=false` and `autostart=false`; it validates localization
without starting any Nav2 server. Until the arbiter, smoother, collision gate,
motion gate, and unique `/cmd_vel_final` base entry all exist and pass real
acceptance, `FINAL_MOTION_CHAIN_READY=0` and no Nav2 output may reach the base.
