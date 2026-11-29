# Debug Control Plane V2 architecture

This is a partial migration, not a replacement runtime. The original `debug.sh` remains byte-identical to commit `4b88a768d4c1714c5b07d55e5388e8d8b9837f32`.

```
Existing algorithm libraries / ROS nodes / launch / config (frozen)
       ^
       | runtime ownership migration pending
washbot_debug_control
  CLI -> Registry -> pure Planner
                 -> SessionRunner
                    -> Supervisor / structured checks / SafetyClient / ArtifactManager
debug.sh: original compatibility runtime retained for 89 unconverted entries
```

The registry covers all 97 selectable final dispatch entries. Exit `0` and the default error branch are not modes. An explicit alias resolves `42.5` to `46` while retaining the requested mode in the plan/session. Three autonomous entries remain locked. Read-only `50.1/50.2/50.3` share a native utility family. 50.3 prints the original literal instructions; 50.1/50.2 invoke the unchanged passive observer in one owned finite process and capture its Report booleans, not PASS text. They are Linux-only and were tested with synthetic observer callbacks; real UDP/ROS was not exercised. CLI users source ROS before invocation instead of relying on the old Shell bootstrap (KNOWN_DIFFERENCE).

`plan` only reads source/config and emits JSON. `run --dry-run` records a session with result `PLAN_ONLY`, not `COMPLETED`. Ordinary `run` for an unconverted entry records `LEGACY_FAILURE`/`NOT_YET_MIGRATED` and identifies the original entry; it never silently executes legacy code.

Why not an automatic passthrough? The old script detaches children with `setsid` into its shared PID registry, sometimes launches external terminals, and deliberately retains stacks after an operation. Wrapping the outer shell does not confer ownership of those descendants. Reusing or cleaning them with a new session owner would change stop semantics. Registry passthrough declarations are compatibility records; actual execution remains in the frozen script.

The common runner has injectable readiness and safety transports and executes argv without a shell. Its process/failure handling is tested using ordinary Python children. No production motion runner is enabled in V2. Algorithm mathematics, ROS interfaces and low-level safety are not reimplemented.

Phase 2 adds `runtime.ProgramRunner` with reasoned/persisted transitions, signal unwind, adapter preflight, finite command results and explicit retained-process blockers. `programs.py` compiles nine representative source-linked programs into six archetypes. Mode 35 now executes the original prerequisite checker and records its JSON result. Mode 48.3 now orchestrates actual exporter/service APIs with mock-tested branching. Its outputs are session-scoped, missing/rejected exports fail, and an owned demo helper is cleaned afterwards (known resource-lifetime difference). Seven representative motion programs are not live-enabled.

`environment.py` produces EnvironmentPlan/EffectiveEnvironment and positional-argument Bash bootstrap. `env MODE` is pure; `env MODE --resolve` requires Linux setup files and shows allowlisted sourced values. CLI ROS operations still require a ROS-compatible Python interpreter with its ROS environment sourced. Native 48.3 applies mode-specific domain/device exports around the operation and restores the caller afterwards.

`readiness.ros.RosAdapter` uses a private ROS context/executor and lazy imports to observe nodes, topics, endpoints, local receive age/rate, TF, parameters, lifecycle, services and actions. Observation success is not readiness/authority success. Existing full Protocol5/sensor/admission lease contracts are still pending.

## Development commands

From the workspace on Ubuntu/ROS Humble:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select washbot_debug_control
source install/setup.bash
washbot-debug validate
washbot-debug plan 48.1
washbot-debug config 48.1
washbot-debug run 48.1 --dry-run
colcon test --packages-select washbot_debug_control
colcon test-result --verbose
```

Without ROS (Python >=3.10, PyYAML and pytest):

```bash
export PYTHONPATH="$PWD/src/washbot_debug_control"
python3 -m washbot_debug_control.cli validate
python3 -m washbot_debug_control.cli plan 48.2
python3 -m pytest src/washbot_debug_control/test
bash -n debug.sh
```

Pure tests are available now. ROS builds/replays and physical validation have NOT been performed. Future hardware validation requires supervision and an available emergency stop; it is outside this implementation task.
