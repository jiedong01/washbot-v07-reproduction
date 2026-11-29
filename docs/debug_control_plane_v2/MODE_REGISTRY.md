# Mode registry

Source: `src/washbot_debug_control/config/registry.yaml`. Each entry declares ID, label, classification, runner family, implementation owner, capability, safety contract, source references, readiness, artifacts and original dispatch invocation.

Schema validation rejects duplicate IDs, alias cycles/missing targets, unknown runners/checks/artifact types/components, missing files, path traversal, motion modes without safety contracts, and implicit legacy fallbacks. The loader requires no ROS import. Installed config discovery uses a lazy ament import only when the source layout is unavailable.

Classifications describe the historical entry, not migration completion. `ACTIVE` can still have implementation `legacy_passthrough`. `LOCKED` is not deprecated or omitted. Capability is conservative for modes with optional moving subbranches; it is metadata, not motion authorization. `42.4` is an instruction utility despite its `_locked` function name; `31.6`/`33.8` have conditional protocol/camera blockers inside validation handlers, not universally executable motion entries.

No lateral distances, gains, speeds or angle thresholds are stored in the registry. `config` reads actual policy JSON/YAML and reports legacy shell overlay sources and unresolved inputs. `static_source_value` is not `runtime_effective_value`. The latter remains `NOT_OBSERVED` until a real ROS parameter snapshot is connected.

The initial capture tool deliberately refuses a different debug SHA and unsupported final dispatch count. Changes to the baseline require review, not regeneration to make a failing parity check disappear.
