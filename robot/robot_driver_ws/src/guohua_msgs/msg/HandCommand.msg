# B06 controller position units. Factory absolute range 0..1000; not degrees.
# A reported zero does not prove the physical hand is fully open.
std_msgs/Header header
int8 POSITION_CONTROL = 0
int8 RELATIVE_CONTROL = 1
int8 STOP = 2
int8 control_mode
int16[] data        # POSITION: absolute; RELATIVE: signed increments; STOP: ignored.
                    # Side topic: six values. Combined topic: id1 six, then id2 six.
int16 max_delta     # RELATIVE only: 0=no extra cap; 1..1000 explicitly caps each delta.
bool query_only     # Read state; no writes, including when STOP is selected.
