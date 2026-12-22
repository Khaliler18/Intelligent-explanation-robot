# 国华 ROS2 SDK 示例

对应 Kuavo `kuavo_sdk/sdk/` 的用法示例目录。每个脚本可直接运行（需先 `source install/setup.bash`，
并保证 bridge 在跑、`ROS_DOMAIN_ID`/`ROS_LOCALHOST_ONLY` 与现场一致）。

| 脚本 | 演示接口 | 说明 |
|---|---|---|
| `01_arm_ready.py` | 服务 `/guohua/arm/ready` | 清警 + 1% 速度 + 双臂使能，**不发轨迹**；运动接口在此之前一律拒绝 |
| `02_arm_move_joints.py` | 话题 `/guohua/arm/target_poses` | 在 `--seconds` 内到达目标角度；绝对角被分解为受 ±1.5° 限制的多次 jog |
| `03_hand_set_positions.py` | 话题 `/guohua/hand/id1/command` | 绝对位置（**厂商单位 0..1153，不是角度**） |
| `04_hand_step.py` | 话题 `/guohua/hand/id1/command` | 相对步进（`jog` 上限 ±5，`probe` ±30） |
| `05_watch_status.py` | 话题 `arm/status`、`hand/*/state`、`camera/*/status` | 打印三部件实时状态 |
| `06_clear_hand_fault.py` | 服务 `/guohua/hand/clear_error` | 清除锁存故障；活跃堵转时 `cleared=false`（不谎报） |
| `07_hand_manual.py` | 话题/服务 `/guohua/hand/{id1,id2}/*` | **交互式手动逐轴运行**：`j` jog(±5)、`p` probe(±30)、`s` 绝对、`z` 回零、`c` 清故障、`t` 停止；打印峰值行程与静置值（`--read` 只读不发命令） |
| `08_arm_fk_ik.py` | 服务 `/guohua/arm/compute_fk`、`/guohua/arm/compute_ik` | 订阅实时关节角，算基座到法兰 FK，再以该位姿求 IK；只读，不发送运动 |

## 双臂 FK/IK（各自基座到法兰）

现有 `guohua_sdk.launch.py` 启动 `arm_node` 时会同时启动 `kinematics_node`，并提供以下服务：

- `/guohua/arm/compute_fk` (`guohua_msgs/srv/ComputeArmFK`)：`arm` 为 `left`/`right`；`joint_source=actual` 时自动用最近 2.5 秒内的真实关节反馈，返回当前法兰位姿；`joint_source=desired` 时必须提供 7 个 `joint_positions_rad`（弧度），计算这组期望关节角对应的假设法兰位姿。省略模式字段时兼容旧行为：没给角度则 actual，给了角度则 desired。返回 frame 为 `left_arm_base`/`right_arm_base`，XYZ 单位米。
- `/guohua/arm/compute_ik` (`guohua_msgs/srv/ComputeArmIK`)：目标 `PoseStamped.header.frame_id` 必须为对应的 `*_arm_base`；可只传目标位姿，服务从 frame_id 推断左右臂，并从最新 JointState 自动取 7 轴初值。也可显式传 `arm` 和 `seed_positions_rad`（7 个弧度角）选指定解分支。返回 7 个弧度角和残差。计算结果尚未校验碰撞或真实机械限位，不能直接下发运动。

摄像头拆除时可用同一个 launch 只启动臂反馈与运动学节点：`ros2 launch guohua_sdk guohua_sdk.launch.py enable_hand:=false enable_camera:=false`。若后台 `guohua-arm-kinematics.service` 正在运行，手动启动前先停它，避免同名节点/服务重复。运行示例：

```bash
source /opt/ros/humble/setup.bash
source /home/jetson/robot_driver_ws/install/setup.bash
cd /home/jetson/robot_driver_ws/src/guohua_sdk
python3 examples/08_arm_fk_ik.py --arm left
python3 examples/08_arm_fk_ik.py --arm right
```

查看服务类型：`ros2 interface show guohua_msgs/srv/ComputeArmFK`、`ros2 interface show guohua_msgs/srv/ComputeArmIK`。TF 可查询 `left_arm_base → left_flange` 和 `right_arm_base → right_flange`；机身到两臂基座的安装外参尚未给出。

也可以直接调用 FK 服务（示例为左臂七轴零位）：

```bash
ros2 service call /guohua/arm/compute_fk guohua_msgs/srv/ComputeArmFK \
  "{arm: left, joint_source: desired, joint_positions_rad: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

读取左右臂当前真实反馈并计算当前法兰位姿时，不用手填关节角：

```bash
ros2 service call /guohua/arm/compute_fk guohua_msgs/srv/ComputeArmFK "{arm: left, joint_source: actual}"
ros2 service call /guohua/arm/compute_fk guohua_msgs/srv/ComputeArmFK "{arm: right, joint_source: actual}"
```

只输入目标位姿调用右臂 IK（启动驱动后须已有最新关节反馈）：

```bash
ros2 service call /guohua/arm/compute_ik guohua_msgs/srv/ComputeArmIK \
  "{target: {header: {frame_id: right_arm_base}, pose: {position: {x: 0.0, y: 0.548, z: -0.087}, orientation: {x: 0.5, y: 0.5, z: 0.5, w: -0.5}}}}"
```

## 公共说明

- 所有写操作都经 bridge 的安全门禁（`lan_test`、admission 令牌、停止代次、命令账本、前置检查），
  所以**必须先就绪**，否则运动接口返回 `ARM_NOT_READY`。
- **灵巧手数值是厂商原始位置单位（0..1153），不是角度**；各轴实际上限不同，
  ID2 电机2 实测在约 96~98 处卡阻，上报量程在该轴不可信。
- `07_hand_manual.py` 的 `s`（绝对位置）走**整手路径**：一次写入会把**六个轴同时**驱到目标，
  未指定的轴填 0 就等于把它们回零；中途堵转中止会把其余轴留在半途。要**只动一根轴、不牵动别的轴**，
  用 `j`/`p`（单电机、1% 速度）。
- 同一个轴"单次大步长（如 +200）10% 速度"会在中途锁 `stall`，而"±5/±30 小步 1% 速度"能走得更远
  （2026-10-01 实测：id1 轴1 大步锁在 125，小步历史到过 147）→ **逐轴确认行程请用小步**，
  锁到 `stall` 后先 `c` 清故障、读到"故障=无"再发下一条。
- 未知结果一律如实打印，不把"未确认"写成成功。

## 运行

```bash
source /opt/ros/humble/setup.bash
source ~/robot_driver_ws/install/setup.bash
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1

python3 examples/01_arm_ready.py
python3 examples/02_arm_move_joints.py --joint right_joint_1 --delta 1.5
python3 examples/05_watch_status.py
```
