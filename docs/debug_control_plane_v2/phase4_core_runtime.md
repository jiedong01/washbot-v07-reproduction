# Phase 4 core runtime: finite preparation, not a motion release

Source workspace: `/home/sunrise/ros2_ws`; branch:
`refactor/debug-control-plane-v2-delivery`. Initial checkpoint:
`6e034e7d2e5d3bb464cb42210253d7044e1f8210`.

The existing SessionRunner, Supervisor, RosAdapter and ArtifactManager now
compose original TF/EKF/SLAM/Nav2/controller processes. There is no second
registry, safety controller or supervisor, and no runtime read/exec of debug.sh.
The 98 registered entries and original motion locks remain unchanged.

## Configuration and Protocol5

Six unresolved bindings in modes 22/40/43 now resolve from the actual Python
argument owner, reviewed file path or session output. Invalid ports, missing
sources and unreviewed overrides reject. Original defaults are unchanged.

Protocol observation separates presence, communication, protocol, health,
motion permission and task state. Boot/session/generation, freshness, fault and
inhibit evidence remain separate. Historical fault 1793 is not a current result.
A missing telemetry window is NOT_OBSERVED, not proof that the MCU is off.

The real base driver constructor installs periodic control transmission and its
teardown sends QuickStop. Its cold-start plan is explicit but blocked on real
hardware under this phase's read-only authorization. No passive driver switch
exists. External process reuse remains read-only and identity checked.

## Executable candidate preparation

Source `/opt/ros/humble/setup.bash`, then `install_v2/setup.bash` in a controlled
shell. These commands require the reviewed candidate packages and create a fresh
network namespace with loopback only and UDP DDS (no shared-memory fallback):

```
washbot-debug --workspace /home/sunrise/ros2_ws prepare-stack 48.1-legacy --backend isolated_real_components --with-mapping --fixture-inputs
washbot-debug --workspace /home/sunrise/ros2_ws prepare-stack 48.1 --backend isolated_real_components --with-mapping --fixture-inputs --exercise-lifecycle
washbot-debug --workspace /home/sunrise/ros2_ws prepare-stack 48.2 --backend isolated_real_components --with-mapping --fixture-inputs
washbot-debug --workspace /home/sunrise/ros2_ws prepare-stack 47 --backend isolated_real_components --fixture-inputs
washbot-debug --workspace /home/sunrise/ros2_ws prepare-stack 49 --backend isolated_real_components --fixture-inputs --exercise-lifecycle --posegraph <session-prefix> --artifact-manifest <session-artifacts.json>
```

`--fixture-inputs` explicitly creates synthetic stationary scan/wheel/IMU data.
It does not publish TF, filtered odometry, maps, goals, permissions or velocities.
Those data paths are provided by the original robot description, EKF and SLAM.
No test result is real-device readiness or hardware acceptance. The finite result
is `STACK_PREPARATION_PARTIAL`, never full mode completion. No MCU, coordinator,
authorization bridge, camera driver or task goal is launched by these commands.

48.1 retains original Nav2/BT/perception; 48.1-legacy retains geometry control;
48.2 retains lidar follow plus semantic software. Actual launch substitutions,
parameters, remapping and ownership are observed; no fake contract parameter
interface is required. Mode 49 requires hash/frame/acquisition-bound posegraph
files, observes localization map/TF, then may exercise lifecycle in isolation.
Mode 47 retains RTAB-Map and reports missing RGBD/freshness proof explicitly.

## Lifecycle and artifacts

Startup budget (45 seconds), service/lifecycle diagnostic budget (10 seconds)
and user observation window belong only to isolated software preparation. They
are not production task, authorization lease or physical stop deadlines.
Existing sensor freshness thresholds are unchanged.

Nav2 configure/activate/deactivate requests validate actual GetState and service
responses. Action discovery never sends a goal. Output ownership checks the
resolved remapping, unique graph node and a live process in an owned group;
multiple Behavior plugin publishers are not mistaken for separate processes.
The optional mode48 gate is checked separately from upstream Nav2 producers.

SLAM SaveMap/SerializePoseGraph responses must be successful and all four output
files present/nonempty. Manifest records session, producer, frame, hashes,
acquisition evidence and `ISOLATED_SYNTHETIC_INPUT` versus real observation.
Unknown frames or acquisition never become valid map/posegraph bindings.

Supervisor retains original identity/group protections. It observes a bounded
post-leader shutdown grace without signalling unverifiable remaining processes.
Live-handle transfer is supported only inside one orchestrator process, with
receiver identity/history persisted. Detached/durable transfer is not supported;
failed handoff and incomplete cleanup remain explicit failures.

## Field compatibility fixes and limitations

The installed ARM ROS urdfdom library failed with SIGILL and did not match its
Debian package checksum. A system copy with the same SONAME matched its own
package checksum. V2 may preload that exact reviewed library only into its own
robot_state_publisher child, verifies both hashes and checks the loaded mapping.
No system library, algorithm, URDF, production environment or package was changed.
Unknown library differences reject outside isolation. A fresh isolated namespace
may explicitly select the same exact verified substitute even when the original
changed; loaded-library mappings must contain only that substitute. This is not
a claim of repaired storage.

This Humble executor drops MessageInfo and the underlying take interface does not
expose publisher GID. Shared observation uses the existing direct take method;
missing GID remains missing. Real observations cannot infer a message writer.
Only a fresh isolated namespace may additionally prove an exclusive source using
stable before/after endpoint identity, actual samples and an owned source PID.
The result explicitly records `EXCLUSIVE_ISOLATED_GRAPH`, not `MESSAGE_GID`.

## Remaining implementation and acceptance boundaries

- Real cold start without driver initialization/teardown writes is unavailable.
- RTAB RGBD freshness/frame acceptance and validated database export are incomplete.
- Real Workbay task request-to-producer identity binding, monitor and abort/stop
  integration are incomplete. Existing fake end-to-end execution is retained.
  Mode48.2 String completion cannot prove the current task: UNVERIFIED_COMPLETION.
- Durable handoff/recovery after orchestrator exit remains NOT_IMPLEMENTED.
- Production task/start/lease/stop deadlines require the original runtime contract;
  isolated short deadlines cannot authorize a production task.
- Real sensor/TF/Nav2 readiness and physical motion/stop still require distinct
  evidence. Missing camera data never becomes semantic READY.

These gaps prevent V2_CORE_RUNTIME_IMPLEMENTED or a production entry switch.
Status remains V2_RUNTIME_PARTIAL even when the isolated software chain passes.
Production debug.sh, systemd and install remain unchanged.

## Verification sources

Opt-in actual component test: `test/test_core_ros_components.py` with
`WASHBOT_V2_CORE_ROS_TEST=1`. Existing ROS regression retains
`WASHBOT_V2_ROS_TEST=1`. Offline tests use `--field-integrity` only for the exact
field scope; cloud freeze assertions and baseline files are unchanged.

Development evidence is outside Git at
`/home/sunrise/washbot_audit/20261020T184049_phase4_core`.
Per-session JSON records source HEAD, dirty state, actual argv, candidate paths,
source/install hashes, process birth identities, observations and cleanup.
Final verification records separately identify tested implementation SHA and
installation manifest; development failures are retained rather than relabelled.

## Resume corrections

Session artifact output is copied into the existing SessionStore before further
state persistence. Otherwise the independent ArtifactManager file was overwritten
by an empty session list, preventing validated posegraph reuse. The component
regression checks both persisted manifests and the reused files.

Process-group grace observes `/proc` membership, retaining the original single
final existence probe and the existing strict cleanup test. Unknown remaining
members still fail and never receive another termination signal.

After a host reboot, whole-repository Git status exceeded the metadata deadline
while visiting historical files. Runtime session provenance now records an
explicit scope: V2 source/tools/docs/CI/entry plus the execution's declared source
paths. This is not a whole-workspace clean claim. Field/algorithm integrity stays
an independent exact-hash validation, with no freeze-list changes.
