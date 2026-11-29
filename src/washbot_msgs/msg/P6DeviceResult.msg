# Result of one locally submitted device request; result is raw MCU code.
uint16 API_VERSION=1
uint8 TYPE_SPRAY=21
uint8 TYPE_CAMERA=22
uint8 STAGE_UNKNOWN=0
uint8 MCU_RESPONSE=1
uint8 LOCAL_TIMEOUT=2
uint8 INVALIDATED=3
uint8 RESULT_ACCEPTED=0
uint8 RESULT_INVALID_ARGUMENT=1
uint8 RESULT_NOT_READY=2
uint8 RESULT_BUSY=3
uint8 RESULT_BAD_CONTEXT=4
uint8 RESULT_STALE=5
uint8 RESULT_BLOCKED=6
uint8 RESULT_MCU_FAULT=7
uint8 RESULT_UNSUPPORTED=8
uint8 RESULT_ID_CONFLICT=9
uint8 RESULT_BUFFER_FULL=10
uint8 RESULT_INTERNAL_ERROR=11
uint16 api_version
uint64 handle
uint64 boot_id
uint32 session_id
uint8 type
uint32 request_id
uint16 ref_seq
uint8 stage
# Only interpret as an MCU result for MCU_RESPONSE; unknown codes remain raw.
# ACCEPTED is not a physical completion or position/flow proof.
uint8 result
