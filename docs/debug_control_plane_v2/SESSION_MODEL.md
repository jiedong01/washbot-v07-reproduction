# Session model

`SessionStore` creates private session directories under `debug_sessions/<UTC_mode_nonce>/`. Each contains session JSON, resolved profile YAML, effective configuration/plan, processes, readiness, artifacts and control-plane logs. Independent IDs include random entropy even for two requests in the same second.

The manifest records requested/resolved modes, timestamps, result and typed failure/abort reason, Git commit/branch/worktree, launch arguments and state history. A planned session has result `PLAN_ONLY`; its state remains `PLANNED` and does not assert device readiness. State transitions are explicit and illegal jumps raise errors.

Execution uses `PREFLIGHT -> STARTING -> READY -> [WAITING_USER] -> RUNNING -> COMPLETING -> COMPLETED`. Failure/abort preserves the primary result through cleanup. `CLEANED` means owned resources were cleaned; it does not mean the task succeeded or motion authorization passed.

Phase 2 ProgramRunner completes only after `COMPLETING -> CLEANING -> COMPLETED`. Every transition has a timestamp/reason and is persisted immediately with current process records. Failed cleanup has terminal `CLEANUP_FAILED`; primary errors remain attached. Older utility SessionRunner retains its compatible `COMPLETED -> CLEANING -> CLEANED` state sequence. SIGINT/SIGTERM become typed USER_ABORT, repeated shutdown signals are shielded during cleanup, and previous handlers are restored. Missing adapters are rejected before starting; this preflight rejection does not stop external robot sessions.

Only allowlisted environment keys are captured. Sensitive structured keys/arguments/URL credentials are redacted. Arbitrary child stdout is consumed but omitted from persisted logs because opaque credentials cannot reliably be recognized. Native logs record process events; legacy log collection is not migrated.

The supervisor uses retained handles, creation identity and session ownership. Windows cleanup is limited to retained child handles. POSIX group handling is implemented but not exercised on ROS Linux. It refuses uncertain groups after leader exit. Persisted process reattachment/reuse is NOT implemented; a JSON PID record alone never grants permission to kill.

OWNED reuse requires the same live handle, birth identity, argv and environment. EXTERNAL_REUSED / ADOPTED_READ_ONLY use PID + birth + boot ID + UID + executable + argv hash + PGID/SID observations, never receive kill authority, and are excluded from rollback. Explicit in-process transfer moves the retained handle to a second Supervisor and records creator/transfer history. This does not implement cross-process recovery or a persistent session daemon. Detached setsid descendants and original stack-retention policy therefore remain blockers for motion runners.
