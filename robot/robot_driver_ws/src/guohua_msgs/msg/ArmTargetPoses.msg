# 机械臂目标姿态：在 times[i] 秒内到达 values 的第 i 组关节角（单位：度）。
# 国华侧由 arm_node 分解为受 ±max_joint_step_deg 限制的多次 jog 执行。
std_msgs/Header header
float64[] times            # 到达时间（秒），与 values 的分组一一对应
float64[] values           # 关节角（度），按 joint_names 顺序拼接
string[] joint_names       # 目标关节名；留空 = 两臂全部 14 轴
float64 tolerance_deg      # 判定到位的容差；0 表示用默认 0.2
