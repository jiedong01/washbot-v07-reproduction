# Washbot V2 Real-Machine Audit, Sync & Runtime Report

Date: 2026-10-08. This is a bounded non-motion runtime checkpoint, not a production deployment or motion acceptance. Raw host evidence, hardware identifiers, live configuration and backups are kept outside Git in the permission-restricted audit directory. No login credentials are included.

## 1. Machine identity

The observed host is `washbot`, Ubuntu 22.04.5, kernel 6.1.83, aarch64, ROS Humble, Python 3.10.12, Git 2.34.1 and colcon-core 0.20.1. Initial available RAM was approximately 2 GiB; free root storage was 7.6 GiB. The actual production repository is `/home/sunrise/ros2_ws`. Its task telemetry was idle before validation; subsequent observation remained idle. No base driver, motion bridge or sensor stack was started for this work.

## 2. Field baseline

Production branch `protocol5`, HEAD `4b88a768d4c1714c5b07d55e5388e8d8b9837f32`, with existing dirty and untracked content. Existing changes include `.gitignore`, a photo-capture dispatch in `debug.sh`, an OAK camera compatibility implementation/configuration, and generated run logs. Seven untracked photo-capture source/test/documentation files were preserved. Stashes and other worktree registrations were inventoried, not modified.

Production `debug.sh` SHA256:

```text
85be7ba58a42d03adc2b83efa45d015936e3d53562d403da560491b9c5197716
```

The field camera explicitly references a separately installed DepthAI 2.32 runtime, reliable output QoS and a 640x480 depth profile. These changes were explained and preserved, not ported into the frozen V2 checkout. They remain a compatibility requirement before any future camera takeover. The field menu's photo-capture entry is not part of the 97-mode frozen V2 inventory.

Production runs `washbot.service` and the host monitor. The product-layer launcher and children were traced to production `install`, including task manager, patrol executor, waypoint manager, state aggregator and API. Package prefixes, Python module paths, symlinks, entrypoint bytes and available build records were recorded. Exact source-commit-to-installed-build correspondence is **UNKNOWN**; paths/timestamps do not prove it. Production process identities were preserved across the audit.

## 3. Cloud comparison

Verified remote heads:

| Branch | Commit |
|---|---|
| protocol5 | `4b88a768d4c1714c5b07d55e5388e8d8b9837f32` |
| refactor/debug-control-plane-v2 | `18c9f3a4f37db00a0f8322d4c009c0bebea7dbe1` |

Raw file-content categories against V2: REMOTE_ONLY 121; MACHINE_ONLY 7; SAME_PATH_DIFFERENT_CONTENT 6; GENERATED_OR_LOCAL_CONFIG 4262. The evidence JSON contains every path. These are file inventory counts, not migration counts.

Two of the six same-path differences are LFS representation differences. Field model bytes match the original LFS oid and size exactly: ONNX `ec2adaa8783b90c932b84f8cde563ae1c08ed5976e49af47c6cf77955a607249`, 109705581 bytes; BPU `7ae7bf16dc81a3d93e5a891b442db5f0b2c2014baa00eca880e8f2c411aa62b7`, 55642425 bytes. They are not model changes. Remaining same-path differences are the ignore file, production shell and two camera files.

Source evidence still selects Nav2/BT for 48.1, geometry-follow for the independent 48.1-legacy branch, and the original lidar-follow/keyframe/semantic chain for 48.2. No branch was substituted. No production integration or overwrite was attempted.

## 4. Backups

Robot evidence directory: `/home/sunrise/washbot_audit/20261008T161704+0800/`, created with umask 077. It contains Git identity/status, staged and unstaged binary patches, the complete nonignored untracked list, process/environment snapshots, source/asset hash manifests, comparison data and test evidence.

`field-source.tar.gz` preserves 3996 selected source/config/model/field files; each regular archived file was verified against its pre-backup SHA256, with symlinks preserved. `field-assets.tar.gz` additionally preserves 77 actual map/config/waypoint/SDK/launch-parameter files, including assets excluded by source inventory rules. Its archive stream was independently verified. Build/install were not blindly copied. Large generated logs, bags and capture images are not represented as a full-machine backup; they remain in the untouched production workspace.

Archive hashes:

```text
8b379164a8527bb369ddb839afd5181eac3f0b05f3b35772da79b7ae4d8e5405  field-source.tar.gz
39e895cc72f5216935404c801d4b20bc7b54072073b33907e03f7b573d98fcdd  field-assets.tar.gz
```

The cloud freeze and field backup are separate baselines. The unchanged field manifest was rechecked after work; none of its 3996 files changed. Both archives were also transferred to the development machine for a second recovery copy; final transfer hashes are recorded in the restricted delivery evidence.

## 5. Sync and isolation

Production remains at `/home/sunrise/ros2_ws`. Validation is `/home/sunrise/ros2_ws_debug_v2`, branch `refactor/debug-control-plane-v2-runtime`, based on verified `18c9f3a`. A shallow bundle was rejected because parent history was missing. History was then obtained, and an incremental bundle requiring the verified production base was successfully verified/imported into a clone with independent Git objects. No production pull/merge/reset occurred.

Build shells use `env -i`, `/opt/ros/humble` and only the validation overlay. No production underlay is used for builds or fake tests. Only `washbot_debug_control` is built, sequentially. A separate fresh shell sources the overlay for testing. A second independent copy install verifies packaging from `/tmp` with an explicit workspace.

Symlink-install module resolves to validation source through validation build; configuration follows that source symlink. Copy-install module and registry YAML both resolve under `install_copy/washbot_debug_control`. The new `identity` command reports these facts rather than inferring them from HEAD.

Fake integration uses domain 187, localhost-only and `/washbot_debug_test`, with no real driver or hardware endpoint. Production Shadow separately uses domain 0 and the audited production environment plus only the V2 observer package. Its service allowlist contains parameter-read endpoints only.

## 6. Actual changes

| Problem evidence | File / function | Change and regression |
|---|---|---|
| Baseline ARM colcon reported success after running zero tests | `setup.py` | Declare pytest in `tests_require`; collect actual package tests. ROS integration uses per-test opt-in skips, avoiding Humble launch-testing's module-skip collection abort. |
| Inherited `ROS2_WS` could silently select production install despite a different repository | `environment.py:EnvironmentPlan.build`, `cli.py:identity` | Reject mismatched inherited workspace; expose repository, install, module, config, interpreter and executable paths. Source and copy-install checks are separate. |
| Real `setsid` descendant kept stdout open while old rollback returned `[]` | `supervisor/process.py:_verify_output_closed` | A live drain thread after bounded join returns CLEANUP_FAILED. State is not marked exited before verification. Finite children, exit codes, orphan group, external reuse, restart, timeout, real SIGINT/SIGTERM and repeat cleanup are exercised. |
| Real rclpy cancellation makes a Future done immediately | `readiness/ros.py:call` | Always remove pending request, validate response, preserve bounded timeout; fake service tests cover success/reject/absence/timeout. |
| Live Humble PoseArray conversion contains nested OrderedDict; completed export failed YAML serialization | `readiness/ros.py:plain_message` | Recursively convert mappings/lists. Positive completed export now preserves producer YAML exactly. |
| Receive freshness and header time were not separately recorded | `readiness/ros.py:observe` | Record monotonic receive age, header stamp, receive ROS/wall times and use_sim_time separately. Header clock provenance stays UNKNOWN and header age stays unavailable. No threshold changed. |
| Action timeout/cancel outcomes lacked a measured path | `readiness/ros.py:isolated_action` | Add explicitly isolated, reserved-namespace fake action transport; reject missing isolation; verify terminal cancellation or return CLEANUP_FAILED. It is not exposed as a production CLI action. |
| A direct shared-runner caller could supply a legacy RuntimeProgram with a new static contract | `runtime.py:ProgramRunner.execute` | Reject any static contract before starting processes or calling adapters; test 48.1, 48.1-legacy, 48.2 and 49. No static execution guard is removed. |
| Export map saver used an absolute production-style map name in isolation | `artifacts/export.py` | Permit explicit test map-topic remap; run the real map saver against a fake map. Existing default and algorithms remain unchanged. |
| Frozen audit compared LFS pointer digest to correctly smudged models | `baseline.py:frozen_changes`, `phase25_audit.py`, inventory test | Verify unchanged baseline pointer digest plus exact entity oid and size. Tampered bytes, forged pointer and wrong size fail. The 597-file manifest is unchanged. This is V2 audit infrastructure, not an algorithm change. |

The parser also caches at most two complete byte inputs and returns independent records; mutation and invalidation are tested. No speedup is used as acceptance evidence.

## 7. Validation results

Final measured result details are recorded in `colcon-verified.log`, `ros-verified.log`, installed CLI JSON, `phase25-arm-verified.json` and the accompanying restricted final report. The pre-change 253-test baseline was rerun successfully on the development host; it is not reused as an ARM result.

The final development-host suite is 271 passed, 11 skipped. Final ARM colcon pytest is also **271 passed, 11 skipped** (878.29 seconds); `colcon test-result` reports 282 tests, 0 errors, 0 failures, 11 skipped, and `colcon_test.rc` is 0. All eleven skips are the opt-in isolated ROS cases; ROS absence is not treated as readiness success. Those eleven cases separately pass on ARM/Humble with no skips (50.45 seconds), including action cancellation rejection, shared-runner rollback and both exporter branches. Baseline failures (zero tests, collection abort, LFS representation mismatch and nested OrderedDict export) are retained in evidence rather than hidden.

Final ARM and development-host `phase25_audit.py` both pass all 597 frozen files with zero changes, as do Bash syntax and Git whitespace checks. The audit tool intentionally retains its own `ros_runtime: NOT_TESTED` field because it is a static checker; the separate ROS evidence is not relabelled by that tool. Both symlink and copy installations pass CLI/resource checks. The real Native 50.3 text-only session returns COMPLETED/CLEANED with zero child processes.

Real process tests include exact 0/7 exits, wait timeout, unverified identity refusal, reuse/transfer rules, restart non-adoption, repeat cleanup, parent exit with a surviving group, an escaped descendant retaining stdout, and OS-delivered SIGINT/SIGTERM. Finite test children exit or are reclaimed by their original creator; the supervisor never kills an external reused identity.

The live observer collected seven task and 32 robot-state samples in its three-second window. Base/link/gate publishers were absent; map-to-odom and odom-to-base TF were unavailable. The actual patrol parameter was `plan_only=true`, with `use_sim_time=false`. Observation collection PASS is distinct from business readiness **NOT_READY**. USB enumeration showed a CP210x bridge and a Movidius device; neither proves an active sensor pipeline or MCU firmware. MCU firmware, capabilities, boot/session/generation and live lease: **NOT_OBSERVED**. Generic generation-string changes in the fake test are not Protocol5 lease validation.

## 8. Safety and integrity

```text
PRODUCTION_SOURCE_CHANGED: NO
PRODUCTION_DEBUG_SH_CHANGED: NO
ALGORITHM_FILES_CHANGED: NO
SAFETY_POLICY_RELAXED: NO
REAL_REARM_SENT: NO
REAL_START_SENT: NO
REAL_MOTION_COMMAND_SENT: NO
MCU_PERSISTENT_CONFIG_CHANGED: NO
EXTERNAL_PROCESS_TERMINATED: 0
```

The last field concerns external/production processes; test creators clean up their own dummy processes used to simulate EXTERNAL_REUSED. Frozen manifest and original production entry are unchanged. No system upgrade, network/default-shell/autostart edit, hardware write, release or production deployment occurred.

## 9. Process/environment cleanup

Finite test helpers, fake servers, map-saver subprocesses and observer contexts were allowed to finish or cleaned through owned handles. Six original production process PID/birth/command identities remained unchanged. Audit environments are child shells, not persistent shell edits.

One caveat is explicitly registered: a domain-0 ROS CLI daemon, PID 15830, appeared during early service/action queries. A retained creation handle was not captured, so it was not adopted for cleanup or terminated. Its command/start identity is recorded in final evidence. No claim is made that the audit had zero process side effects. Subsequent Shadow uses bounded direct rclpy observation. This daemon is not a motion process.

## 10. Git checkpoint

Only the V2 package, V2 tests/audit infrastructure and this report belong in the runtime checkpoint. Raw evidence, live configuration, archives, build/install/log directories, editor files and credentials are excluded. Configured author identity is used. The final delivery records the actual commit, push result and post-push remote comparison; this document does not self-assert a commit hash or successful push.

## 11. Remaining blockers

- Software: arbitrary double-fork/setsid descendants that close inherited descriptors are not contained or fully discoverable. Group/pipe checks are not a cgroup/subreaper proof. Detached/manual tools and durable supervisor restart ownership remain blocked. No 46/46.1 safe Native claim is made.
- Runtime contracts: 48.1/48.1-legacy/48.2/49 typed static plans cannot execute through old steps/programs. Full reviewed live adapters, conditions, monitors and lifecycle/lease coordination remain unimplemented; preflight rejects them.
- Protocol/ROS: no live MCU, sensor, motion gate or lease evidence; fake generic action/generation tests do not prove Protocol5 readiness. Export negative/demo branches retain mock coverage, not full ROS replay coverage.
- Field integration: camera compatibility code and photo-mode additions are preserved and explained but not integration-tested with V2. Source-to-installed production build provenance remains UNKNOWN.
- Physical validation: real rearm/START, motion, physical E-stop, stop distance and washing feedback require separate authorization. None was tested.

## 12. Verified entrypoints

The preserved production entry is `/home/sunrise/ros2_ws/debug.sh`; it was read and hashed, never executed or sourced. No production motion command is supplied here.

In a clean validation shell, source `/opt/ros/humble/setup.bash`, then `/home/sunrise/ros2_ws_debug_v2/install/setup.bash`. The verified executable is:

```text
/home/sunrise/ros2_ws_debug_v2/install/washbot_debug_control/lib/washbot_debug_control/washbot-debug
```

Verified commands: `--help`, `identity`, `validate`, `list`, `describe 48.1`, `plan 48.1`, `explain 48.1`, `run 48.1 --dry-run`, and `run 50.3` (text display only). Use global `--workspace /home/sunrise/ros2_ws_debug_v2` and a session directory outside production. Installed-copy validation also worked from `/tmp` with explicit workspace. This does not authorize running 48.3 against production services.

## 13. Conclusion

The work advanced beyond audit: independent ARM build/install, measured runtime fixes, ordinary Linux process tests, real isolated ROS service/action/export flows and read-only production Shadow were performed. It did not replace the production entry or enable motion-capable modes.

```text
IMPLEMENTATION_COMPLETE: NO (bounded fixes complete; runtime/containment blockers remain)
MOCK_TESTED: YES
LINUX_PROCESS_TESTED: YES (listed finite cases, not universal containment)
ROS_ISOLATED_TESTED: YES
LIVE_SHADOW_TESTED: YES (collection only; readiness NOT_READY)
HARDWARE_MOTION_TESTED: NO
```

Rollback consists of exiting the validation shell and stopping only proven-owned validation processes. Keep both workspaces and evidence for review. Never reset or delete the production repository to roll back this checkpoint.
