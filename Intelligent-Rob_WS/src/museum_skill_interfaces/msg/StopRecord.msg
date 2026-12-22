# Lifecycle states for an independently queryable stop request.
uint8 ACCEPTED=0
uint8 STOPPING=1
uint8 STOPPED=2
uint8 UNCONFIRMED=3
uint8 RECOVERED=4
uint8 FAILED=5

string request_id
uint8 status
string related_action_request_id
string reason_code
builtin_interfaces/Time accepted_at
builtin_interfaces/Time finished_at
string detail
