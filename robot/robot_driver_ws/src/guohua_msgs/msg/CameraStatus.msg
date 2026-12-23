# 相机链路状态
std_msgs/Header header
string stream               # rgb / depth
bool online
string last_error
int32 width
int32 height
int32 sequence
int32 age_ms
bool suitable_for_control
bool rgb_depth_aligned
float64 valid_depth_fraction
