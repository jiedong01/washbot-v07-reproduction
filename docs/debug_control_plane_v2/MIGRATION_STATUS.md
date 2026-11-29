# Migration status

Final status: **V2_STATIC_CONVERGENCE_READY**.

Phase 2.5: 5 native implementations, 81 declarative static profiles, 8 explicitly retained historical entries, 3 locked entries. No new live mode is enabled. All 81 static profiles still require runtime validation; some have explicit process/lease/device blockers. Static and runtime status are separate axes.

The 12 original archetypes share one added ProfileRunner; existing native runners are retained. ProfileRunner is an injected mock driver, not an execution adapter. Legacy Bash remains the runtime fallback operated explicitly by the user. No automatic fallback or wrapper replacement exists.

Static parity is source-reviewed contract coverage plus input/branch/mock checks. It is not exhaustive proof of Bash semantics, real ROS readiness or Linux process handoff. Complex runtime adapters and unobserved launch expressions remain unresolved. Therefore this checkpoint does not claim V2_STATIC_PARITY_READY. See PHASE25_MODE_MATRIX.md, PHASE25_VALIDATION.md and phase25_summary.json.
