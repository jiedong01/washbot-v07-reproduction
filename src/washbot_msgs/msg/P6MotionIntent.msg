# Input intent, not an MCU frame or proof of motion.
uint16 API_VERSION=1
uint8 STOP=0
uint8 FORWARD=1
uint8 REVERSE=2
uint8 LEFT=3
uint8 RIGHT=4
uint16 api_version
uint64 handle
uint64 input_seq
# Sunrise CLOCK_MONOTONIC when a fresh input/renewal was confirmed.
# Not the ROS publish time or browser-to-device latency.
uint64 issued_monotonic_ns
uint8 direction
# Zero means expired for motion, but must never prevent STOP.
uint16 valid_ms
