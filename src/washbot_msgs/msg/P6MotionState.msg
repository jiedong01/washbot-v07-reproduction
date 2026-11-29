# Host-published correlated snapshot; it is not a STOPPED event.
uint16 API_VERSION=1
uint8 STOP=0
uint8 FORWARD=1
uint8 REVERSE=2
uint8 LEFT=3
uint8 RIGHT=4
uint8 UNIT_UNKNOWN=0
uint8 UNIT_MM=1
uint8 UNIT_MRAD=2
uint8 PHASE_UNKNOWN=0
uint8 PHASE_IDLE=1
uint8 PHASE_RUNNING=2
uint8 PHASE_STOPPING=3
uint8 PHASE_TERMINAL_PENDING=4
uint8 PHASE_FAULT=5
uint8 STOP_UNKNOWN=0
uint8 STOP_NONE=1
uint8 STOP_PENDING=2
uint8 STOP_CONFIRMED=3
uint8 STOP_UNCONFIRMED=4
uint8 RESULT_UNKNOWN=0
uint8 RESULT_REACHED=1
uint8 RESULT_BLOCKED=2
uint8 RESULT_FAILED=3
uint8 RESULT_CANCELLED=4
uint16 api_version
uint64 handle
uint64 boot_id
uint32 session_id
uint32 action_id
uint32 revision
# Accepted GOAL request ID, not a LEASE ID.
uint32 request_id
uint8 direction
# Signed relative total target and progress; not P5 absolute heading.
int32 target
int32 progress
uint8 unit
bool progress_valid
uint8 phase
uint32 stop_request_id
# CONFIRMED requires the corresponding STOPPED event, never just a snapshot.
uint8 stop_state
# Goal terminal result, independent from stop_state.
uint8 result
string reason
uint32 mcu_progress_ms
uint64 host_rx_monotonic_ns
