# 机械臂状态（bridge 原始语义，未美化）
std_msgs/Header header
bool linked
bool servo_op
bool soft_estop_normal
bool servo_enabled            # 有效使能 = servo_op 且全局使能
bool servo_enabled_reported   # 厂商按臂上报值——该控制器上恒为 false，仅供参考
float64 speed_percent
int32 motion_state            # 0 = 静止
bool ready                    # 是否已执行过 controller_ready
string[] alarms               # 厂家原文，未翻译
string config_sha256
