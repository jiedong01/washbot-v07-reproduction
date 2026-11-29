# Protocol 5 chassis control command. This is not a Twist and angular rate
# must never be placed in target_heading_rad.
std_msgs/Header header

uint8 MODE_STOP=0
uint8 MODE_HEADING=1
uint8 REFERENCE_IMU_POWER_ON=1

uint8 mode
uint8 reference
# Metres/second, positive toward the chassis front.
float64 linear_velocity_mps
# Absolute IMU power-on reference, radians, CCW positive, normalized to [-pi, pi].
float64 target_heading_rad
# Current base identity and runtime command generation from BaseLinkState.
uint16 boot_id
uint16 session_id
uint64 command_generation
# Monotonic per-producer command number; not the 16-bit MCU frame sequence.
uint64 sequence
# Requested lifetime in milliseconds, within the Protocol 5 supported range.
uint16 valid_ms
