# Protocol 4.4 host maintenance transaction state.

uint8 STATE_IDLE=0
uint8 STATE_WAITING_ACK=1
uint8 STATE_WAITING_REPORT=2
uint8 STATE_WAITING_REBOOT=3
uint8 STATE_SUCCEEDED=4
uint8 STATE_FAILED=5
uint8 STATE_CANCELLED=6

std_msgs/Header header
uint8 state
bool active
uint16 transaction_id
uint8 request_type
uint16 param_id
uint8 attempt
uint8 max_attempts
uint8 result_code
uint16 error_code
uint32 parameter_version
uint64 completed_transactions
uint64 failed_transactions
uint64 retries
uint64 late_or_mismatched_responses
string message
