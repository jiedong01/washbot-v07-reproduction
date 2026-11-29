# Known contract issues

| Contract | Evidence | V2 treatment | Runtime state |
|---|---|---|---|
| odom/map envelope | perception samples odom; envelope omits frame; downstream defaults map | UNKNOWN frame / invalid unproven geometry association | DETECTED_ONLY; no transform |
| map/wheel session | independently selected posegraph and latest wheel YAML | manifest and binding validator reject unproven association | DETECTED_ONLY; exporter lineage pending |
| Nav2 source grep | old verify_nav2_output_contract requires literal remappings | new checker consumes profile and observed outputs/lifecycle/actions | FIXED_BY_CONTROL_PLANE for checker; old runtime UNCHANGED |
| persistent MCU config | apply_protocol5_hard_stop_distance uses persist=true and returns success on failed confirmation | explicit HIGH-RISK LEGACY SIDE EFFECT in plan | UNCHANGED in legacy runtime |
| authority ownership | bridge and coordinator participate in mode/rearm/allow sequence | adapters expose existing state only | UNCHANGED |
| detached process ownership | legacy setsid children/shared RUN_DIR/reuse | refuses automatic V2 takeover | UNCHANGED; prevents false ownership |
| completion / export | shell success need not mean wheel stops available | typed 48.3 responses, verified files and explicit partial outcomes | FIXED_BY_CONTROL_PLANE in mock-tested exporter; ROS replay pending |
| semantic prior completion | wheel slots can be inferred rather than observed | preserve source/observed distinction; no algorithm change | UNCHANGED |

Windows tests validate typed checker behavior with synthetic snapshots. No runtime PASS is inferred from import success or source spelling. Missing ROS, TF, lifecycle or safety observations produce SKIP/WARN, not a fabricated safety result.

Phase 2 source audit found `simple_chassis_teleop.py` and `simple_chassis_straight_traj.py` use broad `pkill -f` and `fuser -k 20001/udp` inside DriverStack.cleanup when they started the driver. These files are frozen. Consequently 46/46.1/47 programs are compiled but not live-enabled; wrapping the old executable is not ownership parity. Workbay Protocol5 cold-start/reuse verification, persistent-write skip conditions, monitor recovery, and durable retention handoff remain explicit blockers.
