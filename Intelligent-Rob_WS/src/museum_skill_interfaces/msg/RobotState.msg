uint8 LOCALIZATION_UNKNOWN=0
uint8 LOCALIZATION_NOT_READY=1
uint8 LOCALIZATION_READY=2

uint8 MOTION_UNKNOWN=0
uint8 MOVING=1
uint8 STOPPING=2
uint8 STOPPED=3

# ROS time of this state snapshot.
builtin_interfaces/Time stamp
string current_action_request_id
# UNKNOWN when current_action_request_id is empty.
uint8 current_action_status
bool navigation_ready
string navigation_block_reason
bool speech_ready
uint8 localization_state
builtin_interfaces/Time localization_stamp
uint8 motion_state
builtin_interfaces/Time motion_stamp
string map_id
string map_version
