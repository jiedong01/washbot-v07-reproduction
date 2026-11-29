# Aggregated robot state for App / UI. Does not re-evaluate safety.

uint8 VALIDITY_UNAVAILABLE=0
uint8 VALIDITY_INVALID=1
uint8 VALIDITY_VALID=2

TaskState task

bool communication_ready
bool motion_allowed
bool localized

float32 battery_voltage
uint8 battery_voltage_validity

uint8 safety_state
uint8 safety_state_validity
uint32 fault_flags
uint8 fault_flags_validity

string navigation_state
