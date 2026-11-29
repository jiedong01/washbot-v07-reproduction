# Snapshot of a device report, not a device command result.
uint16 API_VERSION=1
uint8 TYPE_SPRAY=21
uint8 TYPE_CAMERA=22
uint16 api_version
uint64 boot_id
uint8 type
uint16 frame_seq
uint32 mcu_stamp_ms
uint64 host_rx_monotonic_ns
# Raw MCU payload: owner enforces exact direction/type length and validity.
# Spray and camera MCU payloads are each 32 bytes in RC1.
uint8[] payload
