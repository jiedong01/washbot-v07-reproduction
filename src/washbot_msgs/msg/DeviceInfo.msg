# Protocol 5 DEVICE_INFO (type 0x05) with its protocol frame sequence.

uint8 FRAME_TYPE=5
uint16 PAYLOAD_LENGTH=15

uint32 CAPABILITY_ULTRASONIC=1
uint32 CAPABILITY_CAMERA_SERVO=2
uint32 CAPABILITY_CAMERA_FEEDBACK=4
uint32 CAPABILITY_IMU_ON_MCU=8

uint16 frame_seq
uint8 protocol_profile_major
uint8 protocol_profile_minor
uint8 firmware_major
uint8 firmware_minor
uint8 firmware_patch
uint16 hardware_revision
uint32 capability_bits
uint32 build_id
