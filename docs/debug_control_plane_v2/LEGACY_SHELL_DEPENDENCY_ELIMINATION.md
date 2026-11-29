# Legacy Shell dependency elimination

Development source: `/home/sunrise/ros2_ws` on `washbot` (`sunrise@10.10.32.38`).
Starting delivery commit: `798111bb285a8a32830db1064df81118e6f98d60`.
This change removes the old script from runtime configuration and planning. It
adds no executable modes and does not authorize motion or switch production.

## Sources and call paths

| Entry / old path | Former requirement | Current owner |
|---|---|---|
| automatic workspace discovery | `debug.sh` existence | V2 package.xml in selected workspace |
| config / explain / dry-run → Planner.configuration → explain_sources | scan all shell declarations, duplication heuristics | actual YAML/JSON/launch AST, runtime_bindings, Native relations |
| plan / dry-run → compile_profile → command_array / resolve_source_tokens | function bodies and global/local Shell assignments | 31 typed command relations, 50 referenced scalar bindings |
| mode 35 → program_for → acceptance_argv | five Shell default paths | five typed workspace/environment references in runtime_bindings |
| 46 / 46.1 / 42.5 and compatibility views → manual_argv | scalar defaults in Shell bodies | actual Python argparse defaults + declared environment overrides |
| compatibility mapping/navigation/workbay program views | Shell arrays | typed command relations; existing execution blockers remain |
| 8 historical entries → plan/delegation | suggested bash debug.sh command | explicit NOT_IMPLEMENTED, no argv or fallback |
| explicit migration audits → Planner.baseline/body | working debug.sh bytes | fixed Git commit and immutable source SHA; not called by runtime |

`source_values.py`, `baseline.frozen_audit`, migration generator and parity tests
are MIGRATION_AUDIT_SOURCE. They are not RUNTIME_CONFIG_SOURCE. No script bodies
are embedded in runtime_bindings. Existing ROS defaults remain in their actual
files; only active orchestration overrides/command relations moved. Manual tool
defaults are read via Python AST without importing executable algorithm code.

The versioned per-value record is `shell_dependency_migration.json`: original
expression/argv, fixed source commit, destination, override order, consuming
modes, default result, difference and validation. The generator is an explicit
review tool; runtime neither invokes it nor retrieves Git history.

## Deliberate differences

- Mode 14.2: old V2 resolution left output_directory/map_name unresolved because
  lookup rejected environment-only keys before considering their defaults. The
  new typed resolver implements the existing Bash defaults (`<workspace>/maps`,
  `workbay_map`) and WORKBAY_MAP_OUTPUT_DIRECTORY / WORKBAY_MAP_NAME overrides.
  The actual Bash default values and speed/safety arguments are unchanged.
- Historical 2/3/4/5/6/9/10/11 plans no longer present an executable legacy argv.
  They remain NOT_IMPLEMENTED; this is not a Native migration.
- Dynamic values remain DYNAMIC_RESOLUTION_REQUIRED. Missing/unknown typed
  operations, cyclic references and nonliteral environment expressions reject.
- Configuration output reports current source owners. Whole-script declaration
  dumps and text-overlap heuristics were audit information, not effective ROS
  parameters; they are no longer mislabeled as runtime configuration.

## Integrity scopes

Cloud CI still runs the original strict 597-file and debug.sh freeze assertions,
Bash syntax, source checks and commit whitespace checks. CI obtains Git history
for fixed-object migration audits. No frozen manifest/assertion was relaxed.

Field tests explicitly use `--field-integrity`: the cloud-only assertion is
reported separately as skipped in that scope. Its replacement field acceptance
checks every frozen file, every exact reviewed field SHA, the exact field script,
and missing/reverted field additions. Unknown differences fail. A field PASS is
not a cloud-baseline PASS. Run cloud freeze in its unchanged cloud checkout/CI.

## Commands and evidence

Source tests:

```sh
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 -m pytest src/washbot_debug_control/test --field-integrity -q -p no:cacheprovider
```

Candidate build (from formal source; production install untouched):

```sh
source /opt/ros/humble/setup.bash
colcon --log-base log_v2 build --build-base build_v2 --install-base install_v2 --packages-select washbot_debug_control --executor sequential
```

No-Shell verification is `tools/debug_control_plane_baseline/verify_no_legacy_runtime.py`.
It requires a controlled copy without debug.sh, verifies the candidate module
path, exercises all 98 describe/config/explain/plan/dry-run routes, executes finite
Native 50.3, and checks rejection of an unimplemented entry. Reading any debug.sh
through Path/IO during this verification fails. Production debug.sh is never
removed to run this check.

Evidence directory for this execution:
`/home/sunrise/washbot_audit/20261020T172906_shell_dependency`.
Final source SHA: `29b0508ed2f6b13c45792fa9bfd3d14cd0d8c2cd`.
Full coverage is `legacy_shell_coverage_20261020.json`; the table below covers all 98 entries.

## Remaining runtime delivery gaps

Counts remain 98 total / 25 bounded Native / 62 static-only / 8 historical-only /
3 locked. Native means at least one reviewed finite branch, not all branches.
Real motion, long-lived ownership handoff, unported mapping/Nav2/manual/task
adapters and unimplemented branches retain their existing blockers. Eliminating
Shell configuration does not implement these operations. Production entry
replacement and hardware acceptance remain pending.

## Execution results

- Runtime config readers of original debug.sh: **79 → 0**. No runtime script
  existence requirement and no legacy execution fallback.
- All 98 installed entries passed describe/config/explain/plan/run --dry-run in
  the controlled `without_legacy` copy, which has neither debug.sh nor .git.
  The test rejects attempted legacy file reads and records actual installed paths.
- The candidate's no-argument menu, numeric 1/90/50.3, rejection of 2 and 51 dry-run
  passed. Actual PTY menu 90→CLEANED→q also passed. Native 1 is informational
  environment inspection; Native 90 is a read-only reference; Native 50.3 displays
  instructions. None constitutes device readiness or physical authorization.
- The copied installation matches all 60 source/install SHA256 pairs. Its sessions
  honestly retain Git metadata UNKNOWN; build provenance is separately bound to
  source `29b0508` by hashes. No production or old validation installation fallback.
- ARM field source regression: **523 passed, 75 skipped**, source `29b0508`. The
  opt-in ROS cases run separately; original cloud-only freeze runs in CI.
- Cloud CI `29b0508`: **522 passed, 76 skipped**, strict 597-file freeze, original
  debug.sh freeze, Bash syntax and commit diff checks all passed. Run 39404285199:
  https://github.com/Aatrox114/washbot_ros2/actions/runs/39404285199
- Isolated ROS regression on ARM/Humble: **74 passed** at source `29b0508`: 53
  workbay end-to-end cases plus 21 existing geometry/Native/ROS adapter cases.
  These use explicit isolated test backends and real ROS interface types; they
  are not evidence of MCU hardware or physical-stop acceptance.
- Real MCU/physical motion/physical stop acceptance: **NOT_TESTED**.

Earlier `58f517c` CI failed because configuration explanations omitted the current
Protocol5 ultrasonic source. The assertion was retained. Configuration now reads
that source through the same BASE_CONFIG_SOURCE as compile_preparation; its
parameters were not changed. The 110 affected audit/preparation tests passed.
Stale-SHA or incomplete-copy test runs were interrupted and are not reported as
final passes. Their diagnostic logs remain in the evidence directory.

## Reproducible evidence ledger

All evidence filenames below are relative to the evidence directory above. The
runtime implementation, candidate installation and ARM tests correspond to
`29b0508ed2f6b13c45792fa9bfd3d14cd0d8c2cd`. The following report checkpoint changes
only documentation; it does not relabel older tests as tests of a newer source SHA.

| Verification | Result and evidence |
|---|---|
| Source field suite | 523 passed, 75 skipped; `offline-29b0508.log` |
| Minimal candidate build | PASS; `build-29b0508.log`; formal `build_v2/install_v2/log_v2` |
| Installation provenance | 60 matching source/install hashes; `installed-29b0508.json`, `isolated-install-29b0508.json` |
| All 98 installed CLI entries without Shell | PASS, 490 per-mode commands plus global commands; `installed-no-shell-29b0508.json` |
| Candidate wrapper and real PTY menu | PASS; `candidate-bootstrap-29b0508.json`, `candidate-pty-menu-29b0508.json`, `auto-discovery-29b0508.json` |
| All three workbay profiles and faults | 53 passed; `workbay-29b0508.log`, `ros-workbay-29b0508/` |
| Existing geometry, Native and ROS adapter tests | 21 passed; `ros-other-29b0508.log`, `ros-other-29b0508/` |
| Complete V2→ROS→cleanup samples | `complete-chain-samples-29b0508.json` |
| All-mode before/after comparisons | `before-98.json`, `after-98-29b0508.json`, `parity-diff-29b0508.json` |
| Exact field hashes and original field diff | PASS; `field-integrity-29b0508.json` |
| Filesystem and production process identities | PASS; `final-integrity-29b0508.json` |
| Implementation CI, including strict cloud freeze | PASS, exact head `29b0508`; `ci-29b0508.json` |

One complete execution is session
`ros-workbay-29b0508/test_workbay_real_chain_comple0/sessions/20261020T100326_mode48_1_7babd6e32a8e`:
V2 inputs/config → owned process start → peer config/Protocol5 → Nav2/readiness
→ user gate → task request → monitor → stop → cleanup. Result: COMPLETED;
owned base/mapping fixtures stopped with exit 0 and the actual isolated
`follow_debug_motion_bridge` exited with 0. Transport uses real DDS/message/service
types with explicit test remappings and fake peers. Hardware acceptance remains
NOT_TESTED. The analogous 48.1-legacy and 48.2 sessions are in the same sample JSON.

All 98 plans were compared: 86 are identical, eight remove historical executable
fallback metadata, mode 14.2 resolves its original declared defaults, and three
make existing unresolved bindings explicit. The full plans for 48.1,
48.1-legacy, 48.2, 48.3, 49 and 51 are identical. This is static contract parity;
no new real-device execution equivalence is claimed.

## Explicit unresolved sources and runtime boundaries

| Mode | Unresolved source bindings | Status |
|---|---|---|
|22|fake_script, PROTOCOL41_BENCH_FAKE_HOST_PORT, PROTOCOL41_BENCH_FAKE_MCU_PORT|DYNAMIC_RESOLUTION_REQUIRED; executable/port binding adapter still required|
|40|checker, output|DYNAMIC_RESOLUTION_REQUIRED; checker discovery and session output binding still required|
|43|checker|DYNAMIC_RESOLUTION_REQUIRED; guided calibration checker binding still required|

These six bindings are software gaps, not hardware-only verification gaps. They
were already unresolved by the old compiler; the new code does not guess values
or execute a historical shell to obtain them. Five historical positional-argument
fallback expressions remain marked dynamic in the migration audit, but their
actual 42.1/42.2/workbay stages supply explicit typed bindings. All unsupported
runtime branches remain blocked. The 62 static-only and 8 historical-only generic
run entries are not promoted to Native. Separate `run-isolated-follow`,
`prepare-real` and `prepare-stack` entrypoints retain their prior bounded scopes.
The JSON records default-plan support, missing inputs, Native operation blockers,
planned operations and unchanged runtime scope for every mode.

## Field and production integrity

Original production debug.sh remains 11865 lines and SHA256
`85be7ba58a42d03adc2b83efa45d015936e3d53562d403da560491b9c5197716`.
All 11 protected field files match the prior protection record. The initial seven
tracked field differences remain byte-for-byte identical; none was staged into
this refactor. The 597-file cloud manifest is unchanged. Two exact camera file
hashes are the known authorized field delta; no new algorithm change is accepted.
Production install, startup/service configuration, algorithms, safety limits and
camera repairs were not modified. No real rearm, START, task action, velocity or
MCU persistent write was performed. No external production process was stopped.
Filesystem probes succeeded on the currently-rw filesystem; historical ext4 risk
remains recorded, with no new EROFS/EIO observed during this work.

## Full entry coverage

All rows passed all five installed no-Shell CLI operations. Native counts mean
at least one bounded branch, not complete production behavior. STATIC_ONLY is the
existing generic-run delivery classification and does not erase the separate
isolated workbay execution or finite preparation implementations.

|Mode|Runtime classification|Bash config before→after|Plan comparison|
|---|---|---|---|
|1|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|2|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|3|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|4|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|5|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|6|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|7|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|8|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|9|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|10|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|11|LEGACY_ONLY|1→0|EXPLICIT_NOT_IMPLEMENTED_REPLACES_LEGACY_ARGV|
|12|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|13|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|14|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|14.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|14.2|STATIC_ONLY|1→0|DECLARED_DEFAULT_RESOLUTION_FIX|
|14.3|LOCKED|1→0|STATIC_EQUIVALENT|
|14.4|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|15|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|16|LOCKED|1→0|STATIC_EQUIVALENT|
|17|LOCKED|1→0|STATIC_EQUIVALENT|
|18|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|19|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|20|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|21|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|22|STATIC_ONLY|1→0|DYNAMIC_STATUS_MADE_EXPLICIT|
|23|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|24|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|25|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|26|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|27|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|28|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|29|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|30|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|31|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|31.1|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|31.2|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|31.3|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|31.4|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|31.5|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|31.6|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|32|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|32.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|32.2|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|32.3|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|32.4|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|32.5|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|32.6|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|32.7|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|32.8|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|33|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|33.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|33.2|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|33.3|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|33.4|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|33.5|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|33.6|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|33.7|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|33.8|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|34|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|34.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|34.2|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|35|NATIVE_BOUNDED|1→0|STATIC_EQUIVALENT|
|36|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|37|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|38|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|39|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|40|STATIC_ONLY|1→0|DYNAMIC_STATUS_MADE_EXPLICIT|
|43|STATIC_ONLY|1→0|DYNAMIC_STATUS_MADE_EXPLICIT|
|44|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|45|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|46|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|46.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|47|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|41|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|41.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|41.2|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|41.3|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|41.4|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|41.5|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|42|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|42.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|42.2|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|42.3|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|42.4|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|42.5|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|48|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|48.1|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|48.1-legacy|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|48.2|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|48.3|NATIVE_BOUNDED|1→0|STATIC_EQUIVALENT|
|50|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|50.1|NATIVE_BOUNDED|1→0|STATIC_EQUIVALENT|
|50.2|NATIVE_BOUNDED|1→0|STATIC_EQUIVALENT|
|50.3|NATIVE_BOUNDED|1→0|STATIC_EQUIVALENT|
|49|STATIC_ONLY|1→0|STATIC_EQUIVALENT|
|90|NATIVE_BOUNDED|0→0|STATIC_EQUIVALENT|
|51|NATIVE_BOUNDED|1→0|STATIC_EQUIVALENT|

## Safe current use and rollback

From the formal source workspace, use `src/washbot_debug_control/scripts/debug-v2`
for the candidate menu, list/describe/config/explain/plan and numbered dry-runs.
For example, `src/washbot_debug_control/scripts/debug-v2 config 48.1`;
`src/washbot_debug_control/scripts/debug-v2 51 --dry-run` is planning only.
Generic live unimplemented modes reject. Production debug.sh remains the current
entry; candidate validation did not switch a deployment. Physical acceptance and
complete mode runtime migration remain pending: **V2_RUNTIME_PARTIAL**.

All changes are normal commits on the delivery branch, based on `798111b`. A rollback
can revert this branch's refactor commits while preserving field differences;
no reset, production history rewrite, service switch or parallel giant legacy
script is required. No rollback or production deployment was performed here.
