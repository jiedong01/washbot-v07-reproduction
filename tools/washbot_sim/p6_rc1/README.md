# Isolated Protocol 6 RC1 simulated MCU

This fixture is for isolated P6 RC1 development and integration tests only. It is independent of the
host driver codec and represents synthetic inputs, not actual MCU firmware,
hardware acceptance or a certified physics/STOP model. It is based on the RC1
MCU's `protocol6_wire.c`, `protocol6_router.c`, `control_engine.c`,
`request_ledger.c`, `session_authority.c`, `event_store.c`,
`stop_transaction.c`, `relative_motion.c` and `p6_runtime.c` plus the
handoff's Protocol 6 wire document.

## Safety and execution

Run every socket test only inside the independently verified
`tools/washbot_sim/isolation/run_isolated.sh` user/mount/network/IPC/PID namespace wrapper. It hides
physical serial devices, blocks access to the actual MCU network and provides a
private DDS/ROS graph. The UDP server also refuses non-loopback endpoints,
non-loopback UP interfaces, a routable real MCU endpoint or visible common
physical serial devices. Neither the emulator nor test-only configuration may
be enabled in a normal production process.

Example under the isolated namespace (choose unused ports; run the host in the
same namespace):

```sh
python3 -m tools.washbot_sim.p6_rc1.protocol6_rc1_peer \
  --mcu-address 127.0.0.2 --mcu-port 20001 \
  --host-address 127.0.0.1 --host-port 20001 --duration-seconds 60
```

Standalone tests:

```sh
T=$(mktemp -d "$HOME/ros2_ws/codex_product/$(date +%F_%H-%M)_p6_sim_XXXXXX")
cd "$HOME/ros2_ws"
source /opt/ros/humble/setup.bash
source install_v2/setup.bash
tools/washbot_sim/isolation/run_isolated.sh --artifacts "$T" -- \
  python3 -m pytest -q -p no:cacheprovider \
  src/washbot_base_driver/test/test_protocol6_rc1_peer.py \
  src/washbot_base_driver/test/test_protocol6_rc1_review.py \
  src/washbot_base_driver/test/test_protocol6_rc1_timing_review.py \
  src/washbot_base_driver/test/test_protocol6_rc1_feedback_review.py \
  --basetemp "$T/pytest_peer_unique_unused"
```

Use a fresh test basetemp path each time. The wrapper sets an independent
ROS domain, loopback-only Fast DDS profile, ROS_LOG_DIR and limited BLAS
threads. It must contain both the emulator and any driver under test.

## API and behavior

`P6Peer(boot_id=..., mcu_addr=(loopback, port), host_addr=(loopback, port),
initial_ms=0)` accepts `receive(datagram, exact_host_endpoint, now_ms)` and
returns immediate reply datagrams. `advance(now_ms)` advances a monotonic
synthetic clock and returns telemetry, deferred datagrams and events. MCU wire
timestamps use a wrapping 32-bit boot-local clock; `reboot(new_boot_id)`
changes boot and resets this clock without deleting already delayed network
packets. `SimulatedMCUServer(peer)` serves that API using only isolated
loopback; its `run(stop=threading.Event(), duration_s=...)` is time bounded.

The fixture implements:
- strict datagram header/version/type/direction/length/CRC and host payload
  validation, including silent rejection of invalid 0x15 combination masks;
- LINK, OPEN with cached rejection/replay and accepted highwater, independent
  per-purpose bounded CONTROL request ledger, STOP ordering barrier, heartbeat,
  action lease and last-eight emitted LINK time reference;
- signed relative DRIVE/TURN goals, same-action revisions and a 500-unit
  initial/remaining lead, simulated motion, fresh progress/epoch gating,
  120 s action and 3 s no-progress limits;
- reserved action and STOP events, STOP interlock and synthetic zero-output
  delivery followed by multiple fresh observations over at least 100 ms,
  STOP_UNCONFIRMED at 1500 ms, event ACK and retry budget/retention; STOP
  replay also uses the pending transaction or unacknowledged STOP event if
  the 24-entry control ledger has evicted the request;
- synthetic ODOM/IMU and action snapshots, independent session/request spaces
  for 0x15/0x16; camera status never claims MCU READY or a known actual detent.

For deterministic injections change fields on `peer.faults` before advancing:
`resources_ready`, `reference_ready`, `safety_ready`, `motor_enabled`,
`odom_valid`, `mcu_fault`, `freeze_feedback`, `stall_motion`,
`height_available` / `pitch_available`, `height_ready` / `pitch_ready`,
`height_valid` / `pitch_valid`, `height_fault` / `pitch_fault`,
`block_stop_evidence`, `block_zero_delivery`, `zero_delivery_delay_ms`,
`action_slots`, `stop_slots`, `drop_next[type]`,
`duplicate_next[type]`, `delay_next_ms[type]` or
`corrupt_next[type] = 'crc' | 'length'`. A delayed old-boot packet can
still arrive after simulated reboot. Incoming reordering can also be exercised
by explicitly scheduling distinct datagrams with their actual arrival times.
Fault budgets and pending outputs have explicit bounds.

## Explicit limitations

The plant advances in at-most-20-ms synthetic steps with idealized bounded
acceleration and nominal 100 mm/s or 200 mrad/s motion; it does not execute
the MCU PID, CAN arbitration, wheel or IMU hardware, slip, power faults,
actuator latency or real environmental loads. STOP's synthetic delivery bit
and fresh samples model the required order, not actual left/right CAN TX
receipts or physical braking distance. In particular no simulation result
establishes actual human or collision safety.

Spray values model internal synthetic outputs only: they are not flow,
electrical or mechanical evidence, and axis arrival is not asserted. The
camera stub gives synthetic LEVEL/DOWN readouts after a nominal move and keeps
actual detent UNKNOWN; it does not implement the servo UART or prove that late
old sensor replies are eliminated. Full 0x16 business implementation belongs
to Phase 2.

The model is source-derived but not an instruction-level MCU execution and
does not model every possible transport scheduling or resource failure.
Heartbeat/lease/STOP timing, UDP delay/jitter and resource utilization in the
real system remain unverified. Separate independently compiled MCU source
checks are useful cross-evidence but are not board tests. The 18 documented
wire vectors are synthetic format vectors, not evidence of accepted physical
actions. Each integration result applies only to its recorded host version and environment.

### Reviewed timing and modeled behavior

A STOP captures the odometry and IMU epoch when its transaction starts. A
changed epoch or invalid observation clears the accumulated stop window; a
temporarily invalid observation under the original epochs must begin a fresh
window. A permanently changed epoch cannot complete the original STOP and it
times out. The model shares one synthetic sample timestamp for odometry and
gyro, unlike the MCU's independently timestamped inputs; it therefore cannot
exercise asynchronous observation skew or actual dual-wheel zero CAN receipts.

The synthetic plant stops driving with motor_enabled false and models residual
coasting. RC1's relative-motion completion predicate does not itself check
motor_enabled: if continued valid feedback shows the target reached and stable
after coasting or external motion, it can publish REACHED despite disabled
output. The simulator models that case; it is not evidence of commanded motion.
The motor_enabled flag is not directly exposed by LINK_STATE, which instead
reports safety_ready, enabled protocol outputs and STOP interlock. An already
established reference can remain valid and OPEN may succeed while motor output
is disabled, though a new GOAL is gated by motor_enabled in p6_runtime.c.

If motor_enabled becomes true again while the original session, action, lease,
references and epochs remain valid, native MCU output conditions can become
true again. The simulator reflects this and cannot prove that a host suppresses
automatic resumption; that must be tested against observable host inputs in the
real control chain. Changes to sensor or control epochs are a separate fault
and terminate the modeled action.

The yaw used for relative motion is continuous, while the reported IMU yaw
wraps into [-pi, pi) and is rounded to milliradians. This idealized model does
not simulate IMU unwrap ambiguity, saturation, calibration drift or delayed
components. For valid samples, ACTION_STATE progress and timestamp are
captured from the same synthetic sample and remain paired after STOP. One RC1
failure-path exception is modeled faithfully: relative_motion.c writes new
progress before rejecting an excessive speed jump or overshoot, and returns
before updating sample_ms. The resulting terminal snapshot can contain failed
sample progress with the previous timestamp. A host must not use a failed or
terminal snapshot to generate a new running target.

Axis command targets and feedback positions are independent. Accepted height
or pitch goals do not alter synthetic measured feedback or assert REACHED.
Fault controls select axis availability, validity, readiness and fault states;
default enabled, ready values are synthetic and do not assert bench hardware
capabilities. The valve model represents commanded logical outputs only and
does not prove flow or electrical delivery. The RC1 wire permits only one
0x15 mask bit and malformed combinations are silently dropped before a response.

The MCU outbound payload validator checks the selected RC1 payload schema and
reserved fields; it is a test fixture, not the production host parser. It is
applied before simulated telemetry output, while intentional wire corruption
is injected afterward. The 18 documented frame examples are checked field by
field using test-side struct layouts and fixed expectations, independent from
the simulator's encoder. The 120-degree camera READY example is a synthetic
codec vector and is not evidence of real camera readiness.

### Runtime ordering and feedback tests

MCU runtime observes and invalidates fatal device faults before routing each
packet, including requests processed at the same simulated millisecond.
Heartbeat and lease expiration are evaluated before relative-motion
completion in each synthetic tick; heartbeat wins over lease when both expire
together. The 120 s action deadline is checked before reaching the target.
An error within the configured 10-unit goal tolerance may remain unsettled
longer than the 3 s no-progress threshold; only time outside tolerance can
cause that failure. Initial action progress carries the last observed feedback
timestamp, not the later request timestamp.

The action timeout regression advances the complete 120 s in simulated 20 ms
steps with live heartbeats and leases. Its external feedback has bounded
per-sample displacement; it remains non-stopped within tolerance until the
final 200 ms, which makes arrival and the 120 s limit coincide. The disabled
motor/coasting regression also uses consecutive bounded samples instead of an
instant position jump. These are software traces, not evidence that a real
motor can be pushed safely or that a robot will follow these trajectories.

### Feedback limits and resource caps

For each running action the simulator tracks the last accepted odometry travel
and continuous yaw sample with their sample timestamp. It rejects a sample
whose inferred speed exceeds 3 m/s for DRIVE or 12 rad/s for TURN, a gap
over 200 ms, or an unsigned-wrap/out-of-order interval beyond that bound.
Duplicate samples do not advance progress or settling. Signed overshoot greater
than 10 mm or 10 mrad fails rather than reversing to chase the target.
Equality at the configured speed and overshoot limits remains admissible.
The simplified plant uses a single synthetic time for both odom and yaw, so it
does not model independently delayed odom/yaw sampling or MCU numeric
rounding in every case.

The finite event store allows at most 8 action and 2 STOP reservations.
Test fault controls may set lower capacities, including zero; an invalid type,
negative value or value larger than the firmware cap raises ValueError when
that resource is reserved.

The simulator socket tests are intentionally not registered as ordinary
colcon tests. Until a full integration acceptance script is reviewed, launch
the documented pytest command only through the isolation wrapper with a fresh
task-owned basetemp. An ordinary unisolated test collection is not a
substitute for a reviewed isolation boundary.
