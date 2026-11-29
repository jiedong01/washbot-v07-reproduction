# Receipt for a STOP successfully sent by the P5 driver. This is not an ACK
# and does not prove the controller has accepted it or the robot has stopped.
std_msgs/Header header
uint16 boot_id
uint16 session_id
uint64 command_generation
uint64 command_sequence
uint16 wire_sequence
# ROS publisher GID of the request; correlate with the local command producer.
uint8[24] publisher_gid
