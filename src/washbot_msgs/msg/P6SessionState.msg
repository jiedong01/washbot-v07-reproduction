# Host session lifecycle. Constants here are API values, not MCU LINK_STATE values.
uint16 API_VERSION=1
uint8 UNKNOWN=0
uint8 INACTIVE=1
uint8 OPENING=2
uint8 ACTIVE=3
uint8 CLOSING=4
uint8 INVALIDATED=5
uint8 HEALTH_STOPPED_EVIDENCE=1
uint8 HEALTH_IMU_REFERENCE_VALID=2
uint8 HEALTH_ODOM_VALID=4
uint8 HEALTH_SAFETY_BLOCKED=8
uint8 HEALTH_MCU_FAULT=16
uint16 api_version
uint64 handle
uint64 boot_id
uint32 session_id
uint8 state
# MCU monotonic clock: may wrap and is not ROS/wall-clock time.
uint32 mcu_stamp_ms
# Last valid MCU LINK_STATE flags. Freshness must be evaluated separately.
uint8 health_flags
string reason
# Host local steady/monotonic receive timestamp, not a synchronized MCU time.
uint64 host_rx_monotonic_ns
