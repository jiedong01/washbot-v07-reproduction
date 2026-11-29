# Safety boundary

Existing Shell admission, follow_debug_motion_bridge, protocol coordinator, mode48_safety_gate, base_driver and MCU remain unchanged. No motion-capable V2 production runner is enabled. `plan`, config, registry inspection and dry-run do not publish, rearm, mutate MCU parameters or launch ROS nodes.

`SafetyClient` is an injected transport for query/rearm/authorize/stop. It defines no new sensor thresholds or allow/deny law. No rearm or authorization is automatically requested. Missing transport returns `SKIP / NOT_AVAILABLE`, never PASS.

The generic runner stops through the existing transport before owned-process rollback on abort, exception, timeout, unexpected child exit and readiness failure. Tests exercise this order with synthetic child processes and a fake authority. Production ROS transports and lease monitoring integration are still pending. A mock PASS is not ROS/MCU validation.

Native spray observation wraps the unchanged checker's Report.check/info presentation methods. Only the original passed boolean becomes a typed PASS/FAIL. Native finite processes may exit normally; nonzero observer exit remains READINESS_FAILED. The report explicitly records motion_permission=NOT_GRANTED. No sensor thresholds were moved or edited. Mock receiver callbacks were used in tests; no socket was opened against real equipment.

Required readiness that is not PASS blocks execution. Graph-only topic presence is explicitly distinguished from header freshness and sensor safety. Sensor checks delegate to an existing typed checker or return SKIP. The Nav2 checker consumes observed publisher outputs/lifecycle/action servers; it never searches Python source text.

`apply_protocol5_hard_stop_distance` is represented as `MAINTENANCE_OPERATION / PERSISTENT_HARDWARE_MUTATION / HIGH-RISK LEGACY SIDE EFFECT` in relevant follow plans. Existing compatibility execution still has the old write/failure semantics. V2 has no implicit write path in start/status/readiness. Moving that side effect requires a separate reviewed runtime change.
