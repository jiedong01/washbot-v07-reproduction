# Protocol 6 RC1 developer interface (API v1)

This is a shared interface and a stateless byte codec, not an enabled driver or
evidence that the MCU/robot has operated. API version is 1; the incompatible
wire version is 0x06. Both clients must use constants generated from the
.msg/.srv files, not infer values from the MCU wire enumerations.

| ROS name | Type | Meaning |
| --- | --- | --- |
| /base/p6/v1/session | washbot_msgs/srv/P6Session | acquire/release host control |
| /base/p6/v1/session_state | washbot_msgs/msg/P6SessionState | host session lifecycle |
| /base/p6/v1/motion_intent | washbot_msgs/msg/P6MotionIntent | host client input to owner |
| /base/p6/v1/motion_state | washbot_msgs/msg/P6MotionState | correlated action/stop snapshot |
| /base/p6/v1/device_submit | washbot_msgs/srv/P6DeviceSubmit | submit device business body |
| /base/p6/v1/device_result | washbot_msgs/msg/P6DeviceResult | response/timeout/invalidation |
| /base/p6/v1/device_state | washbot_msgs/msg/P6DeviceState | device snapshot |

These names are the contract; the subsequent owner must advertise and implement
them. Merely generating types does not advertise a service/topic.

P6Session.Request.API_VERSION is 1; ACQUIRE=1, RELEASE=2. Response
UNKNOWN=0, OPENING=1, ACTIVE=2, BUSY=3, REJECTED=4, CLOSING=5. A handle and
OPENING are only a host reservation; only an appropriately correlated ACTIVE
means MCU OPEN succeeded. Release requires the owner to process STOP, confirm
standstill, and CLOSE in order; missing confirmation remains unknown.

Session-state values are UNKNOWN=0, INACTIVE=1, OPENING=2, ACTIVE=3,
CLOSING=4, INVALIDATED=5. These are host lifecycle values, not MCU LINK_STATE
numbers. health_flags copies LINK_STATE's stop-evidence, IMU-reference,
odometry, safety-block and MCU-fault bits; freshness and context are separate.
MCU timestamps are wrapping monotonic milliseconds, and host receive times are
host monotonic nanoseconds; neither is ROS/wall clock or proof of freshness.

Motion directions in intent and state are STOP=0, FORWARD=1, REVERSE=2,
LEFT=3, RIGHT=4. An intent with valid_ms=0 cannot authorize motion but must
still permit STOP. The owner's freshness, action, transaction, progress and
interlock logic is not implemented here. Motion units are UNIT_UNKNOWN=0,
UNIT_MM=1, UNIT_MRAD=2; targets/progress are signed relative values,
not P5 absolute heading. progress_valid must be true before using progress.
Motion phase constants are PHASE_UNKNOWN=0, PHASE_IDLE=1, PHASE_RUNNING=2,
PHASE_STOPPING=3, PHASE_TERMINAL_PENDING=4, PHASE_FAULT=5; these are host API
values and must not be cast directly from wire phase bits. Stop state is
STOP_UNKNOWN=0, STOP_NONE=1, STOP_PENDING=2, STOP_CONFIRMED=3,
STOP_UNCONFIRMED=4. CONFIRMED requires the corresponding STOPPED event; a
response, snapshot or old zero velocity is not a completion. Goal result is
RESULT_UNKNOWN=0, RESULT_REACHED=1, RESULT_BLOCKED=2, RESULT_FAILED=3,
RESULT_CANCELLED=4; it is separate from stop state.

Device submit body contains only business bytes: exactly 8 for spray 0x15
or 4 for camera 0x16. The owner supplies boot/session/request framing and
allows only authorized types; a complete network frame is never a body.
queued=true only means local queue admission. P6DeviceResult stage is
STAGE_UNKNOWN=0, MCU_RESPONSE=1, LOCAL_TIMEOUT=2, INVALIDATED=3; only
MCU_RESPONSE makes its raw result meaningful. Zero result means MCU accepted,
not physical completion; unknown result values remain unchanged and must not be
treated as success. P6DeviceState.payload is the raw MCU payload of exactly
32 bytes for either device type, validated by the owner/business decoder. A
state is not an operation completion. Phase 1 owns the common interface,
owner, and 0x15 business codec; phase 2 owns the 0x16 camera business codec.
Those owner and business components are not provided by this change.

protocol6_rc1.hpp is independent of the historical 0x01/0x62 codec.
decode_envelope/encode_envelope check only version, type, direction, size and
CRC; do not act on a decoded Frame until a typed unpack or an authorized
device business decoder validates it. validate_payload returns
OpaqueDevicePayload for 0x15/0x16 by design; no combined-mask response or
device completion is fabricated. The current MCU silently drops combined 0x15
masks; the later spray business codec must require exactly one selected item.
For base types, typed pack/unpack check
the implemented MCU field rules and preserve unknown MCU response codes.
Errors are explicit and outputs stay unchanged on failure. This is not endpoint,
lifecycle, authorization, physical capability, ordering or freshness validation.
A datagram is at most 74 bytes (64-byte payload); decode_batch accepts at most
32 individually framed datagrams and either returns the whole batch or none.

The 18 examples in protocol6.md establish fields/CRC only. In particular,
the +1000 mm starting goal and camera READY example are not proof of valid
physical runtime behavior. No MCU, chassis or browser was connected by these
codec tests.
