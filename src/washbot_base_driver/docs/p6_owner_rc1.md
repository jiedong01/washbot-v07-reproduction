# P6 RC1 owner handoff: private candidate pending review

This document describes the private candidate and task-private test installation;
it is not a production deployment or a physically validated driver. The only exercised camera is an independent simulator stand-in;
phase-two code and its workflow name have not been verified. No real chassis,
camera, spray mechanism, lower controller or browser was operated.

## ROS v1 workflow boundary

The candidate explicitly maps `washbot.phase1.manual.v1` to the manual
workflow and `washbot.phase2.camera.v1` to the camera-capable workflow.
Only the latter permits the four-byte RC1 camera body. This name is a proposed
integration identifier, not evidence that phase two already uses it. No spray
submit operation is exposed. One active handle belongs to one workflow.

The ROS v1 workflow string and handle are correlation values, not credentials.
The trusted gateway must authenticate and authorize pages and must be the sole
publisher of motion intents for that workflow. This owner cannot identify a
browser or authenticate an arbitrary local ROS publisher from these messages.
DDS and host access controls need a separate deployment configuration.

## Input clock and consecutive sequence contract

`issued_monotonic_ns` is recorded on Sunrise when a fresh direction input or
renewal is confirmed; do not replace it at ROS publication. It uses Linux
`CLOCK_MONOTONIC` for this same boot. Owner checks zero, future, expiration and
overflow, then rounds the *remaining* duration down before passing it to Motion.
This proves age only from that Sunrise confirmation; it does not measure or prove
browser-to-MCU or physical response latency. STOP is accepted for processing
even with zero, stale or future timestamp and with `valid_ms=0`.

The owner implements and has been tested against the following single-trusted-
gateway sequence contract in isolation; independent review and implementation
of the gateway remain outstanding:

- Start at sequence 1 for each newly acquired handle. Assign exactly the next
  integer for every actual motion-intent publication, including every direction,
  renewal and STOP. Never skip, reuse or wrap a number; send no publications
  from a second producer for the same workflow/handle.
- An observed direction sequence gap, duplicate, backward value or zero requires
  a STOP and a lock against renewals. Do not revive skipped input. First wait
  for that fault's matching STOPPED and same-session healthy LINK. Only then
  confirm a new physical release and publish a consecutively numbered STOP with
  `issued_monotonic_ns` set at that confirmation and `valid_ms` in 1..300.
  The timestamp must be later than the owner's recovery-ready barrier and still
  valid when processed. After the lock clears, a separate new press is needed.
  A release confirmed before STOPPED cannot be cached or replayed afterward.
- The receiver must still process a received STOP with zero or old sequence as a
  safety request. Such a STOP does not prove a fresh release or clear a fault
  latch. A missing old/zero-sequence STOP is intrinsically unobservable: this
  contract's gap detection relies on the trusted gateway assigning a fresh
  sequence to every actual STOP and never merging a release away before publish.
- Exhaustion of `uint64` is not wraparound. Stop and release the old session,
  then obtain a new handle before starting again. Missing first input (including
  a first received sequence greater than 1) is a gap, not implicit permission.
- A gap can arise from QoS loss, burst overflow, publisher restart or reordering;
  conservative STOP and a fresh release/press may therefore reduce availability.
  For an unauthenticated, nonconforming or multiple producer, or an input
  discarded before the gateway assigns a sequence, this contract cannot prove
  that a STOP occurred. Sender-side reliable handling and user-facing release
  behavior remain mandatory.

Any existing client that does not start at 1 and increment once per actual
publication must be updated before it can use this owner; on a gap it will be
stopped and locked until the stated recovery. The overall design/plan and the
subsequent web gateway task must retain this contract. Owner tests do not
establish that the later gateway follows it.

## LINK opening and recovery

After OPEN ACCEPTED the owner waits for an ordered, same-boot current-session
LINK with the required stopped/reference flags and no fault or blockage. The
fixed deadline is based on the last trusted LINK before OPEN; suspicious idle
or same-time LINK does not refresh it. During the wait no GOAL/LEASE is sent,
status is OPENING and health flags are withheld. A direction received while
waiting requires STOP, matching STOPPED and healthy LINK, followed by a fresh
sequenced release STOP confirmed after that evidence, then a new press; renewals
cannot bypass that latch. Fault, blockage, boot/session
conflict or deadline causes a fail-closed owner state, a best-effort STOP with
unconfirmed outcome, and no further heartbeat. Restart/reconciliation is needed.

## Recovery status for the gateway

For the same handle/boot/session, `session_state.reason` is
`awaiting_stop_confirmation_or_health` while STOPPED or healthy LINK is not
established, then `awaiting_release` after the owner observes both. During this
latch `motion_state.phase` is UNKNOWN with reason `awaiting_release`; use its
`stop_request_id` and `stop_state` to distinguish PENDING, CONFIRMED and
UNCONFIRMED. Once `awaiting_release` is observed, the gateway confirms a fresh
release, publishes the next sequence with its fresh timestamp and positive
validity, and waits for `reason=active` plus same-identity motion IDLE. Old,
zero, expired, future or overflow release timestamps, zero validity, and STOPs
confirmed before the barrier never clear the gate; they remain stop requests.
A deduplicated STOP in already stopped idle state need not produce a new ID.
Normal direction switch is unchanged: a still-fresh held direction may execute
after its matching STOPPED; release/expiration while waiting cancels it.

`session_state=ACTIVE` is a lifecycle state, not alone proof of driving
readiness. The gateway must inspect the fresh reason, health and same-identity
motion state. A GOAL is shown accepted only when its current action, revision
and request all match the accepted transaction; an unaccepted queued action or
revision has request_id zero and phase UNKNOWN.

## Persistent identities and provision

Use a single protected local state directory for this MCU and one trusted
owner; the allocator lock is advisory and does not prevent another program
from choosing a different directory. UDP binding is exclusive but is not
authentication. The allocator must hold its lock through process lifetime and
reserve handle/session ranges before OPEN or handle exposure. Normal startup
never provisions or resets state.

After installation and review, the separate explicit first-provision command
will be `ros2 run washbot_base_driver base_driver_node --p6-provision
/absolute/existing/empty_0700_dir` (shown on one shell command line).
Create a new empty directory with mode 0700 first; never recreate, overwrite or
reset an existing state directory as an automatic recovery action. A missing,
damaged or interrupted state requires investigation. Local dual records cannot
detect full directory deletion or restoration of both old slots; independent
operational protection is required. All current tests use task-private directories.

## Telemetry and status limits

`/wheel/odom` is wheel-integrated feedback, not external ground truth.
`/imu/data` marks unavailable components with the ROS IMU covariance sentinel
`covariance[0] = -1` for that component; a valid numerical gyro or acceleration
value of -1 is not an unavailable marker. The retained static collector also
rejects malformed/nonfinite samples and negative/nonfinite leading covariance.
Component freshness is based on its own MCU receive time and valid flags.
A calibration value of 0 is UNKNOWN; publishing a valid component does not
assert that it is calibrated. Calibration state is retained in diagnostics. The
`/base/p6/v1/diagnostics` metadata records boot, MCU stamps, valid bits,
continuity/reference epoch and the host monotonic receive time. The standard
ROS header stamp is the host processing clock, not a synchronized sensor sample
time; consumers needing sensor-time synchronization must not treat it as one.
Odom covariance diagonals are conservative uncalibrated placeholders, not
measurements. Odom continuity or IMU reference changes latch the corresponding
reference output invalid until restart/reconciliation. No ultrasonic channel,
ultrasonic gating, spray control or extra obstacle detection is added.

Locally queued, sent, MCU RESPONSE, matching EVENT and STOPPED are distinct.
The motion request ID refers only to a goal accepted by the MCU or proven by a
matching terminal event. STOP ACK is not STOPPED. Diagnostics/events are
observable but not durable across a process crash. MCU, storage, network,
mounting, clock synchronization, braking distance and physical stop remain
unverified.
