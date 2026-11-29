# Ubuntu / Humble validation plan

Status: NOT EXECUTED. Windows unit/mock success is not ROS or process-group replay evidence. Keep debug.sh unchanged during this phase.

## Offline build and tests

Use a separate development machine/container without robot hardware or the production ROS network.

```bash
cd /path/to/washbot_ros2-protocol5
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select washbot_debug_control
source install/setup.bash
colcon test --packages-select washbot_debug_control
colcon test-result --verbose
washbot-debug validate
washbot-debug env 48.1
washbot-debug env 48.1 --resolve
washbot-debug plan 48.1
washbot-debug run 48.1 --dry-run
```

`run 48.1` is intentionally not a validation command: the live runner remains blocked. The tests launch only ordinary Python children; no motion publishers or hardware interfaces are needed. Check Python 3.10 runtime, package installation/resource discovery and source workspace selection here.

## Linux supervisor experiments

Use synthetic Python processes only. For each case, record PID, birth, boot ID, PGID/SID, return code and before/after /proc evidence:

1. A finite executable exits 0/1; wait reports the exact exit and owns no surviving process.
2. A process and its ordinary children share the new session/group; stop propagates SIGINT, then bounded SIGTERM/SIGKILL if necessary.
3. The leader exits while another group member survives. Current behavior must report CLEANUP_FAILED, never falsely report success or signal an unproven group.
4. A child forks and calls setsid. Current descendant ownership is incomplete: this must remain a release blocker, not be relabelled OWNED from a PID file.
5. Existing external processes survive successful and failed V2 rollback. Changed birth/boot/argv identity rejects reuse.
6. Transfer a retained child between two in-process Supervisors. Only the receiver can clean it. Restart/durable transfer is not implemented.
7. Send SIGINT/SIGTERM during preflight, START waiting, monitoring and cleanup. Confirm manifest reasons, original handler restoration, and existing stop before owned cleanup. Preflight rejection must not stop an external session.

Successful ordinary process-group tests do not resolve escaped setsid descendants or original long-lived stack retention.

## Isolated ROS API replay

Set an unused ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1. Use synthetic services/topics/actions, recorded sensor bags and no bridge/base driver capable of motion. Test each API against measured positive and negative cases:

- node and topic existence; publisher/subscriber counts; duplicate publisher ownership;
- local receive-time freshness/rate, including zero samples and paused streams;
- TF missing/present edges, parameter values, lifecycle inactive/active and delayed replies;
- service/action absence, timeout, rejected responses, cancellation and clean shutdown;
- missing imports must return NOT_AVAILABLE rather than PASS;
- full existing mode48 readiness still requires its original lifecycle, FollowSide and single-output-owner proof; graph presence is insufficient;
- SafetyAdapter query only observes state unless the existing admission checker is connected. Rearm/authorization stay with the existing bridge/coordinator.

Example observation request (file supplied to `readiness 48.1 --ros --request request.json`):

```json
{
  "topics": {"/scan": "sensor_msgs/msg/LaserScan"},
  "duration": 2.0,
  "lifecycle": ["/controller_server"],
  "parameters": {"/controller_server": ["use_sim_time"]},
  "actions": {"/follow_path": "nav2_msgs/action/FollowPath"},
  "tf": [["odom", "base_link"]]
}
```

Observation PASS means collection succeeded; it does not certify these values or authorize motion.

## Export replay

With an isolated synthetic map/serialization/localization server, verify 48.3 branches: incomplete task saves only map/posegraph; completed task requires accepted localization, observed poses and a producer-identified YAML; no SLAM plus no completed/envelope state follows the original demo branch. Reject missing image/data/posegraph, serialize failure, localize rejection, absent demo envelope and snapshot paths outside the declared producer directory. Compare original wheel YAML bytes. Keep UNKNOWN frame/acquisition session unknown. Never feed a demo or unverified artifact to real navigation.

The new exporter cleans a newly owned demo helper and writes session-scoped outputs; these are documented resource/path differences. An already running helper remains external.

## Before any later physical validation

Complete the blocked Protocol5 checks, existing monitor/rearm recovery, manual-tool scoped cleanup/PTY, dynamic inputs and durable retention handoff first. Run full representative parity again. Hardware validation requires a separately supervised session with an available emergency stop; none is authorized or performed by this validation plan.
