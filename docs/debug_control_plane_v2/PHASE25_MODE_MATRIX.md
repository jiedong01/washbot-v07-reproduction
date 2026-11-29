# Phase 2.5 mode matrix

Migration status and runtime status are separate axes. Static migration means a reviewed offline contract; no newly migrated mode can execute live. Full inputs, requirements and evidence are in phase25_mode_matrix.json and config/static_profiles.yaml.

| Mode | Archetype | Migration | Runtime |
|---|---|---|---|
| 1 | utility | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 2 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 3 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 4 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 5 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 6 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 7 | utility | STATICALLY_MIGRATED | RUNTIME_BLOCKED: actual ROS graph, TF GIDs, stream rates and lifecycle state observation |
| 8 | utility | STATICALLY_MIGRATED | RUNTIME_BLOCKED: Linux process identity and long-lived legacy ownership required |
| 9 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 10 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 11 | legacy_terminal | LEGACY_ONLY | RUNTIME_BLOCKED: GUI/TTY or historical acquisition semantics; retained legacy entry |
| 12 | base_session | STATICALLY_MIGRATED | RUNTIME_BLOCKED: hardware UDP/serial telemetry, TF graph and retained base ownership |
| 13 | base_session | STATICALLY_MIGRATED | RUNTIME_BLOCKED: hardware UDP/serial telemetry, TF graph and retained base ownership |
| 14 | mapping | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 14.1 | mapping | STATICALLY_MIGRATED | RUNTIME_BLOCKED: ROS graph/sensor/TF checks, safety lease, supervised TTY and retained process handoff |
| 14.2 | mapping | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 14.3 | locked | LOCKED | LOCKED |
| 14.4 | mapping | STATICALLY_MIGRATED | RUNTIME_BLOCKED: ROS graph/sensor/TF checks, safety lease, supervised TTY and retained process handoff |
| 15 | navigation | STATICALLY_MIGRATED | RUNTIME_BLOCKED: ROS lifecycle/action graph, real sensor stream and retained Nav2 ownership |
| 16 | locked | LOCKED | LOCKED |
| 17 | locked | LOCKED | LOCKED |
| 18 | utility | STATICALLY_MIGRATED | RUNTIME_BLOCKED: Linux PTY/process semantics and built ROS driver |
| 19 | utility | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 20 | utility | STATICALLY_MIGRATED | RUNTIME_BLOCKED: Linux owner/mode validation for existing run directory |
| 21 | base_session | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 22 | manual_control | STATICALLY_MIGRATED | RUNTIME_BLOCKED: interactive terminal, real/fake base telemetry and owned process-group cleanup |
| 23 | utility | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 24 | manual_control | STATICALLY_MIGRATED | RUNTIME_BLOCKED: supervised keyboard TTY, mapping readiness lease and retained stack identity |
| 25 | utility | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 26 | manual_control | STATICALLY_MIGRATED | RUNTIME_BLOCKED: real safety lease/system feedback, supervised TTY and owned recorder/base cleanup |
| 27 | utility | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 28 | navigation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 29 | utility | STATICALLY_MIGRATED | RUNTIME_BLOCKED: ROS graph endpoint counts, lifecycle state and process ownership |
| 30 | utility | STATICALLY_MIGRATED | RUNTIME_BLOCKED: actual zero-speed telemetry, graph endpoint contracts, gate parameters and owned base/gate retention |
| 31 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 31.1 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 31.2 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 31.3 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 31.4 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 31.5 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 31.6 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.1 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.2 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.3 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.4 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.5 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.6 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.7 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 32.8 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.1 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.2 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.3 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.4 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.5 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.6 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.7 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 33.8 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 34 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 34.1 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 34.2 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 35 | acceptance | NATIVE_V2 | NATIVE_IMPLEMENTATION_NOT_HARDWARE_VALIDATED |
| 36 | acceptance | STATICALLY_MIGRATED | RUNTIME_BLOCKED: real branch needs mechanical isolation proof, real UDP packet capture and owned process groups |
| 37 | acceptance | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 38 | acceptance | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 39 | acceptance | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 40 | acceptance | STATICALLY_MIGRATED | RUNTIME_BLOCKED: IMU sensor sampling/graph publisher identity and owned base-driver lifecycle |
| 43 | calibration | STATICALLY_MIGRATED | RUNTIME_BLOCKED: real sensor sampling, supervised guided TTY/slow phase and owned driver identity |
| 44 | calibration | STATICALLY_MIGRATED | RUNTIME_BLOCKED: real sensor sampling, supervised guided TTY/slow phase and owned driver identity |
| 45 | manual_control | STATICALLY_MIGRATED | RUNTIME_BLOCKED: original tool requires supervised TTY, hardware telemetry and motion authority |
| 46 | manual_control | STATICALLY_MIGRATED | RUNTIME_BLOCKED_BY_PROCESS_OWNERSHIP: frozen DriverStack.cleanup uses pkill/fuser; TTY and owned process-group adapter required |
| 46.1 | manual_control | STATICALLY_MIGRATED | RUNTIME_BLOCKED_BY_PROCESS_OWNERSHIP: frozen DriverStack.cleanup uses pkill/fuser; TTY and owned process-group adapter required |
| 47 | multistage_mapping | STATICALLY_MIGRATED | RUNTIME_BLOCKED: Linux process identity/TTY, coherent ultrasonic safety recovery, sensor graph and retained process handoff |
| 41 | mapping | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 41.1 | mapping | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 41.2 | mapping | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 41.3 | mapping | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 41.4 | mapping | STATICALLY_MIGRATED | RUNTIME_BLOCKED: service response, manual-control process ownership/TTY and follow graph |
| 41.5 | artifact_export | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 42 | workbay_follow | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 42.1 | workbay_follow | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 42.2 | workbay_follow | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 42.3 | validation | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 42.4 | utility | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 42.5 | manual_control | STATICALLY_MIGRATED | RUNTIME_BLOCKED_BY_PROCESS_OWNERSHIP: frozen DriverStack.cleanup uses pkill/fuser; TTY and owned process-group adapter required |
| 48 | workbay_follow | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 48.1 | workbay_follow | STATICALLY_MIGRATED | RUNTIME_BLOCKED: Protocol5 readiness lease, monitor/abort response, TTY and long-lived process handoff |
| 48.1-legacy | workbay_follow | STATICALLY_MIGRATED | RUNTIME_BLOCKED: Protocol5 readiness lease, monitor/abort response, TTY and long-lived process handoff |
| 48.2 | workbay_follow | STATICALLY_MIGRATED | RUNTIME_BLOCKED: Protocol5 readiness lease, monitor/abort response, TTY and long-lived process handoff |
| 48.3 | artifact_export | NATIVE_V2 | NATIVE_IMPLEMENTATION_NOT_HARDWARE_VALIDATED |
| 50 | acceptance | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
| 50.1 | utility | NATIVE_V2 | NATIVE_IMPLEMENTATION_NOT_HARDWARE_VALIDATED |
| 50.2 | utility | NATIVE_V2 | NATIVE_IMPLEMENTATION_NOT_HARDWARE_VALIDATED |
| 50.3 | utility | NATIVE_V2 | NATIVE_IMPLEMENTATION_NOT_HARDWARE_VALIDATED |
| 49 | navigation | STATICALLY_MIGRATED | RUNTIME_BLOCKED: ROS lifecycle/action graph, real sensor stream and retained Nav2 ownership |
| 90 | utility | STATICALLY_MIGRATED | WAITING_FOR_RUNTIME_VALIDATION |
