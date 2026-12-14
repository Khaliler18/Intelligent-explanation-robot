# 单只灵巧手状态（只读寄存器路径）
std_msgs/Header header
string device                # id1 / id2；左右解剖学对应关系未知，故按 ID 标识
bool online
string last_error
int32[] positions            # 0x17 厂商位置单位 0..1153
float64[] joint_angles_deg   # 0x35 0.1 度
int32[] speeds_rpm           # 0x1D
int32[] currents_ma          # 0x23（该固件实测恒为 0，不可信）
float64 voltage              # 0x0A
int32[] stall                # 0x11 任一为 1 即封锁该侧全部运动
int32[] hall_fault           # 0x04
int32[] phase_fault          # 0x29
int32[] current_sample_fault # 0x2F
int32[] position_limit       # 0x0B 上报量程，个别轴不可信
float64[] joint_angle_limit  # 0x3B
