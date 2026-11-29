# Phase 2.5 offline validation

No new live mode is enabled. `run` rejects static profiles before any subprocess;
`plan`, `explain`, `run --dry-run` and explicit injected mock adapters are available.
The existing five native implementations retain their previous scope.

Typed inputs use `--input NAME=VALUE`, with convenience aliases `--posegraph` and
`--wheel-stops`. `--interactive` uses the same resolver. Forwarded program arguments
are a JSON string list, never a shell command. Planning permits missing inputs and
labels them; mock execution rejects unresolved required inputs. START cannot be a
boolean or default confirmation. Dry-run is not a physical authorization.

```bash
PYTHONPATH=src/washbot_debug_control python3 -m pytest src/washbot_debug_control/test -q -p no:cacheprovider
python3 tools/debug_control_plane_baseline/phase25_audit.py
bash -n debug.sh
git diff --check
PYTHONPATH=src/washbot_debug_control python3 -m washbot_debug_control.cli plan 49 --posegraph /maps/car --wheel-stops /maps/wheel.yaml
PYTHONPATH=src/washbot_debug_control python3 -m washbot_debug_control.cli explain 48.1
```

CI is offline Ubuntu/Python only; it does not install ROS, start robot processes or
access devices. The manifest covers the original597 source files and the frozen
debug.sh hash **during the Control Plane V2 refactor**. A future explicitly approved
algorithm change must review/update that baseline in its own change; this is not a
permanent repository ban. Personal `.vscode/settings.json` is never required in CI;
when present locally its recorded hash is still checked.

Rebuild generated profiles with `python3 tools/debug_control_plane_baseline/converge.py`.
Review its tables against the frozen source before changing them. Generate audit
documents with `python3 tools/debug_control_plane_baseline/phase25_audit.py --write`.
Generation is not proof: tests independently check refusal paths, branch ordering,
input constraints, concrete source argv, artifact identity and mock failures.

ProfileRunner evaluates typed `when` branches and propagates injected results.
Named readiness requirements, free-text `condition` predicates, delegated modes,
service responses and retained-process cleanup require adapter observations; a
mock callback returning PASS does not prove those requirements. Complex contracts
are available for review but are not fully executable static simulations. This
checkpoint claims STATIC_CONVERGENCE_READY, not STATIC_PARITY_READY.

For modes 48.1, 48.1-legacy, 48.2 and 49, `static_contract` is the Phase 2.5 typed
plan. The older `steps` and `runtime_program` describe Phase 2 compatibility views;
they are retained for regression coverage and must not be used to execute the new
inputs. New live execution is rejected before either view can launch processes.

`--artifact-manifest FILE` accepts a JSON list of artifact records; `latest` and
`session:ID` selections require matching hashes and acquisition evidence. Explicit
paths without that evidence remain LEGACY_UNVERIFIED. Posegraph pair existence is
recorded separately and does not establish shared acquisition or runtime validity.

Future Ubuntu/Humble package build (not executed here):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select washbot_debug_control
source install/setup.bash
colcon test --packages-select washbot_debug_control
colcon test-result --verbose
```

Hardware validation remains a separate supervised task with emergency stop
available. See UBUNTU_HUMBLE_VALIDATION.md for the unexecuted runtime matrix.
