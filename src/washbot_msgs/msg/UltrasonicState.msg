# protocol5 ULTRASONIC_STATE (type 0x03) with its protocol frame sequence.

uint8 FRAME_TYPE=3
uint16 PAYLOAD_LENGTH=25

uint8 SENSOR_US0=1
uint8 SENSOR_US1=2
uint8 SENSOR_US2=4
uint8 SENSOR_US3=8
uint8 SENSOR_MASK_ALL=15
uint16 INVALID_DISTANCE=65535

uint8 SAFETY_NORMAL=0
uint8 SAFETY_SPEED_LIMITED=1
uint8 SAFETY_OBSTACLE_STOP=2
uint8 SAFETY_CMD_TIMEOUT_STOP=3
uint8 SAFETY_FAULT_STOP=4
uint8 SAFETY_ESTOP=5
uint8 SAFETY_DISABLED=6

std_msgs/Header header
uint16 frame_seq
uint32 stamp_ms
uint16[4] distance_mm
uint8 valid_mask
uint8 active_mask
uint8 warning_mask
uint8 stop_mask
uint8 hard_stop_mask
uint8 fault_mask
uint8 safety_state
uint16 forward_limit_mm_s
uint16 reverse_limit_mm_s
uint16 rotation_limit_mrad_s
