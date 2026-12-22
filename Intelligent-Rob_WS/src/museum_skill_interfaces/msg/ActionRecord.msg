# Stable client request identifier used to query or correlate this action.
string request_id
# Skill name, such as "navigate_to" or "speak".
string skill
uint8 status
string reason_code
string place_id
# Navigation request fields needed to reconstruct an idempotent CLI retry.
uint64 catalog_revision
float32 timeout_s
# Canonical lecture text, retained for exact CLI retries.
string text
# False when the request was rejected before a ROS 2 goal was created.
bool has_goal_id
unique_identifier_msgs/UUID goal_id
builtin_interfaces/Time accepted_at
builtin_interfaces/Time dispatched_at
builtin_interfaces/Time finished_at
string detail
