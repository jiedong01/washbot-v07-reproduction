# P6 0x63: validated reception, stamped in ROS time from the MCU clock.
# The raw MCU validity and the host's boot/session/epoch admission are distinct.
std_msgs/Header header
uint16 frame_seq
uint16 boot_id
uint16 session_id_echo
uint32 epoch_echo
uint32 stamp_ms
int32 target_heading_mrad
int32 actual_heading_mrad
uint16 cmd_seq_echo
uint16 cmd_age_ms
bool tracking_active
bool mcu_zero_valid
bool host_zero_valid
bool identity_admitted
uint16 stopped_frames
