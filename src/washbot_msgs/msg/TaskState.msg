# Product-layer wash task lifecycle and five-lap wash stages.

uint8 IDLE=0
uint8 PREPARING=1
uint8 NAVIGATING_TO_START=2

uint8 MAPPING=10
uint8 PRE_WASH=11
uint8 RINSE_1=12
uint8 MAIN_WASH=13
uint8 RINSE_2=14

uint8 PAUSED=20
uint8 NAVIGATING_HOME=30
uint8 COMPLETED=40
uint8 FAILED=50

uint8 state
string task_type

float32 progress

uint8 lap_index
uint8 lap_total

string stage
string target_waypoint

string error
