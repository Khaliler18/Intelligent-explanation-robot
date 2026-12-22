# robot —— 国华机器人 ROS 2 驱动

实车控制侧的 ROS 2 适配层：底盘、机械臂、灵巧手、相机、雷达诊断。

> **状态（2026-12）**：能跑、能查，但**底盘闭环未验证**，详见「已知限制」。

---

## 一、目录结构

```
robot/
├── README.md                      ← 本文件
├── docs/
│   ├── guohua_驱动包分析报告.md        结构与逻辑分析（220 行）
│   └── guohua_底盘驱动完整性检查.md     底盘驱动专项检查（205 行）
└── robot_driver_ws/
    └── src/
        ├── guohua_msgs/            接口定义（6 msg + 15 srv，ament_cmake）
        └── guohua_sdk/             实现（ament_python，7 个可执行节点）
```

构建产物（`build/ install/ log/`）不入库，见根目录 `.gitignore`。

---

## 二、它只是「门面」，不是驱动

**关键认知**：真正碰硬件的东西**不在这个仓库里**。

```
ROS 2 节点（本目录，Python）        arm_node / hand_node / base_node
        ↓  HTTP + HMAC-SHA256      BridgeClient，签名密钥 ~/.config/robot-agent/guohua-bridge.key
guohua-bridge（127.0.0.1:8765）    ← 不在本仓库，systemd 用户单元
        ↓
SocketCAN can1 (500 kbit/s)         机械臂 / 灵巧手 / 相机 / 雷达
```

全源码搜索 `socketcan` / `python-can` / `serial` / `/dev/tty` —— **零匹配**。
`can_preflight.py` 也只是用 `ip` 命令**只读检查** CAN 链路状态，不做任何 CAN 通信。

所以：

| 想做的事 | 能不能只改这里 |
| --- | --- |
| 加一个 ROS 服务/话题 | ✅ 可以 |
| 改底盘速度换算 | ❌ 需要 bridge 源码与已验证的协议 |
| 换成 C++ 直连 CAN | ❌ 需要 bridge 源码 + 协议验证 + 反馈帧 |
| 修参数校验、打包、测试 | ✅ 可以（本次已做，见提交历史） |

---

## 三、节点与接口

| 节点 | 对外接口 |
| --- | --- |
| `arm_node` | 发布 `/guohua/arm/joint_states`、`/status`；服务 `/arm/{ready,stop,change_ctrl_mode}` |
| `hand_node` | 服务 `/hand/{prepare,configure,clear_error,stop}`；发布 `/guohua/hand/state` 等 |
| `base_node` | 服务 `/guohua/base/{move_raw,stop,drive,query_odometry,query_status}` |
| `camera_node` | 发布 `/guohua/camera/{rgb,depth}/status` |
| `kinematics_node` | 服务 `/arm/{compute_fk,compute_ik}`；发布 TF `*_arm_base → *_flange`（**只算不动**） |
| `lidar_subscriber` | 订阅 `/x10/scan`、`/x10/lslidar_point_cloud`，做链路健康诊断；**只读** |
| `can_preflight` | 检查 `can1` 是否 UP / ERROR-ACTIVE / 500 kbit/s；**只读** |

---

## 四、编译与运行

```bash
cd robot/robot_driver_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 主 launch（默认启用底盘）
ros2 launch guohua_sdk guohua_sdk.launch.py
# 关掉底盘
ros2 launch guohua_sdk guohua_sdk.launch.py enable_base:=false

# 先做 CAN 预检（只读，需要 can1 已由 guohua-can1.service 配好 500 kbit/s）
ros2 run guohua_sdk can_preflight
```

底盘服务示例（**会真实运动，先确认现场安全**）：

```bash
ros2 service call /guohua/base/drive guohua_msgs/srv/BaseDrive \
  "{linear_direction: forward, linear_raw: 48, angular_direction: left, angular_raw: 0, light_bits: 0, duration_ms: 300}"
```

参数范围：`linear_raw` 0..100、`angular_raw` 0..50、`duration_ms` 1..1000、`light_bits` 0..15。
**超限会被拒绝并返回明确原因**，不会静默夹紧。

---

## 五、已知限制（重要）

| 项 | 状态 |
| --- | --- |
| 底盘下行运动 | 现场目视确认「前进了、已停稳」（2026-10-10） |
| **底盘里程计** | ❌ 语义 / 单位 / CRC 均未确认，`units_verified=false`，**不发布 `/odom`** |
| **底盘电量、故障码** | ❌ 实测电量 155%、故障码 250 无法解释，`battery_valid=false` |
| **底盘运动反馈帧** | ❌ 从未收到 RX；`accepted` / `stop_frames_sent` 只表示本机发送成功，**不能证明到位或停稳** |
| **灵巧手电流** | ❌ 该固件恒为 0，不可信 |
| **DH 模型** | ⚠️ 2026-10-03 读取，未做基座→机身安装外参标定 |
| IK 解 | ⚠️ 无碰撞、无真实限位校验，禁止直接下发 |

**协议来源**：厂家 `AGV-CAN协议.xlsx`。其中线速度单位写 `mm/s`，但示例 `0x0064 → 1 m/s` 按数值相当于 `cm/s`——**两种说法矛盾，尚未判定**，因此不换算 SI 单位。

---

## 六、为什么不是 C++ 重写

曾评估「用 C++ 重写底层」，结论是**现在不值得**，理由与语言无关：

1. **瓶颈在协议未验证**：单位矛盾、CRC 未定义、里程计是「小端浮点推断」、底盘无反馈帧。
   换 C++ 只会更快地发出一个语义未确认的帧。
2. **安全门禁全在 bridge 里**：`lan_test` 模式、一次性 admission 令牌、停止代次、持久命令账本、手-臂前置检查。
   ROS 2 侧拿不到也绕不过，这正是当前设计的价值。
3. **Python 层不是瓶颈**：`move_raw` 每 100 ms 重发一次（10 Hz），Python 开销约 1~3 ms，
   而两次本机 HTTP 往返本身就要 1~5 ms。

**什么时候才值得**：协议验证完成 + 底盘反馈可用 + 需要 >50 Hz 闭环
（如 Nav2 直接发 `/cmd_vel`）。那时再写 `socketcan + SCHED_FIFO` 的 C++ 节点。

详见 [`docs/guohua_驱动包分析报告.md`](docs/guohua_驱动包分析报告.md)。

---

## 七、本次已修的问题

| 问题 | 处理 |
| --- | --- |
| `BaseMoveRaw.raw` 是 `int16`、`BaseDrive.raw` 是 `uint16`，负值能直达 CAN | 统一为 `uint16` + 节点侧范围校验（**接口哈希变化，两包需一起重编**） |
| `base_node.stop` / `hand_node` 三处直接调 `bridge._signed_request` | 增加公开方法 `base_stop` / `hand_state` / `hand_stop` / `hand_configuration` |
| `package.xml` 缺 `launch` / `launch_ros` | 补齐；`setup.py` 增加 examples 与文档安装 |
| `lidar.launch.py` 写死 `ROS_DOMAIN_ID=99` | 改为 launch 参数 `lidar_domain_id`（默认 99） |
| `kinematics.py` 无测试 | 新增 `test/test_kinematics.py`，**29 个用例** |
| 构建产物入库（占提交 97%） | 已从版本控制移除，`.gitignore` 已覆盖 |

---

## 八、下一步（优先级）

1. **把 bridge 源码拉进仓库**（或单独建仓）——所有底层工作的前提
2. 用 `candump` 抓 20~30 组样本，判定单位与 CRC
3. 补齐底盘反馈，之后才可能发布 `/odom`
4. 补 `hand_node` 的单测（同 kinematics 一样可脱 ROS 测试的部分）
