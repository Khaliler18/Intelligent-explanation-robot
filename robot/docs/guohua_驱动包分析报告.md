# 国华机器人 ROS 2 驱动包 — 结构与逻辑分析报告

> 分析对象：`robot/robot_driver_ws/src/` 下的两个源码包
> 分析日期：2026-12-01

---

## 一、结论速览

这是一套 **"ROS 2 门面（facade）+ 本机 HTTP 桥"** 风格的驱动包，**不是**直接调用厂商 SDK 的常规驱动。

核心事实：

1. **两包组成**：`guohua_msgs`（纯接口定义，ament_cmake）+ `guohua_sdk`（Python 实现，ament_python，导出 6 个可执行节点）。
2. **真正碰硬件的东西不在这个工作空间里**。所有节点都通过 `BridgeClient` 访问本机 `guohua-bridge` 服务（`http://127.0.0.1:8765`，systemd 用户级单元），由 bridge 再去操作厂商 SDK / SocketCAN。
3. **驱动包本身不含任何 CAN、串口、SDK 调用**，只有 HTTP + HMAC 签名。硬件协议细节（`0x100`/`0x200` 帧、小端浮点解码等）全部封在 bridge 里。
4. **整体设计哲学非常明确**：安全闸优先、如实上报、**拒绝做未经验证的换算**（不发布 `/cmd_vel`、不发布 `/odom`、原始单位直接透传）。

一句话：`guohua_sdk` 是一个**薄但严谨的协议适配层**，把 ROS 2 的"话题/服务"翻译成 bridge 的"组件命令"，并把安全判断尽量留给 bridge。

---

## 二、目录结构

```
robot_driver_ws/
├── src/
│   ├── guohua_msgs/                     # 接口定义包 (ament_cmake)
│   │   ├── CMakeLists.txt               # rosidl 生成 6 msg + 15 srv
│   │   ├── msg/  ArmTargetPoses / ArmStatus / HandCommand /
│   │   │         HandSideState / HandState / CameraStatus
│   │   └── srv/  ArmReady / ArmStop / ChangeArmCtrlMode / ComputeArmFK /
│   │             ComputeArmIK / HandPrepare / HandClearError / HandStop /
│   │             HandConfigure / BaseMoveRaw / BaseStop / BaseDrive /
│   │             BaseQueryOdometry / BaseQueryStatus
│   └── guohua_sdk/                      # 驱动实现包 (ament_python)
│       ├── package.xml / setup.py / setup.cfg
│       ├── guohua_sdk/
│       │   ├── bridge_client.py         # ★ 全包唯一的对外通信层（HMAC 签名客户端）
│       │   ├── arm_node.py              # 机械臂
│       │   ├── hand_node.py             # 灵巧手 B06
│       │   ├── base_node.py             # 底盘
│       │   ├── camera_node.py           # 相机链路状态
│       │   ├── kinematics.py            # 纯数学：DH 正逆解
│       │   ├── kinematics_node.py       # FK/IK 服务 + TF 广播
│       │   └── lidar_subscriber.py      # 雷达只读诊断
│       ├── launch/ guohua_sdk.launch.py, lidar.launch.py
│       ├── examples/ 01~08 示例脚本 + README.md
│       └── README_BASE.md               # 底盘 CAN 实测记录（很有价值）
├── build/ 、install/ 、log/              # colcon 产物（非源码）
```

`setup.py` 的 `entry_points` 定义了 6 个节点：`arm_node`、`hand_node`、`base_node`、`camera_node`、`kinematics_node`、`lidar_subscriber`。

---

## 三、架构分层

```
┌─────────────────────────────────────────────────────────────┐
│ 使用者 / 示例脚本 / 上层应用                                   │
└───────────────┬─────────────────────────────────────────────┘
                │  ROS 2 Topics + Services（/guohua/*）
┌───────────────▼─────────────────────────────────────────────┐
│ 接口层  guohua_sdk 各节点                                     │
│  arm_node  hand_node  base_node  camera_node                 │
│  kinematics_node（纯计算，无写操作）  lidar_subscriber（只读） │
└───────────────┬─────────────────────────────────────────────┘
                │  BridgeClient：HTTP + HMAC-SHA256 签名
                │  GET /v1/health  /v1/interfaces/...  /v1/hands/...
                │  POST /v1/components/prepare → /v1/components/command
┌───────────────▼─────────────────────────────────────────────┐
│ 本机桥  guohua-bridge (127.0.0.1:8765, systemd --user)       │
│  ← 本工作空间之外，不在此仓库                              │
│  安全闸：lan_test 模式 / 单次 admission 令牌 / 停止代次 /     │
│          持久命令账本 / 手-臂 前置检查                        │
└───────────────┬─────────────────────────────────────────────┘
                │
┌───────────────▼─────────────────────────────────────────────┐
│ 硬件  机械臂控制器 / B06 灵巧手(id1,id2) / USB-CAN can1(500k) │
│       Orbbec 相机 / M10P 雷达                                 │
└─────────────────────────────────────────────────────────────┘
```

---

## 四、各节点职责

| 节点 | 对外接口 | 职责 | 关键实现点 |
|---|---|---|---|
| **arm_node** | `/guohua/arm/joint_states`、`/status`（发布）<br>`/guohua/arm/target_poses`（订阅）<br>`/arm/ready`、`/arm/stop`、`/arm/change_ctrl_mode`（服务） | 机械臂双臂控制 | ① **绝对角 → 有界 jog 闭环分解**（见下）② 2 线程执行器，避免运动期间状态静默 ③ 用 `_busy` 锁拒绝并发目标 |
| **hand_node** | `/guohua/hand/command`、`/hand/{id1,id2}/command`（订阅）<br>`/hand/{id1,id2}/state`、`/result`、`/diagnostics`、`/hand/state`（发布）<br>`/hand/prepare`、`/configure`、`/clear_error`、`/stop`（服务） | B06 灵巧手位置/相对控制 | ① **停止代次（generation）** 机制 ② `command_lock` 忙锁 ③ 启动时检测同名节点防重复 ④ 4 线程执行器 + 三类回调组 |
| **base_node** | `/base/move_raw`、`/base/stop`、`/base/drive`<br>`/base/query_odometry`、`/base/query_status`（服务） | 底盘原始 CAN 数值直通 | 纯服务节点、无发布者；`units_verified` 恒为 false |
| **camera_node** | `/camera/{rgb,depth}/status`（发布）<br>可选 `/camera/{rgb,depth}/compressed` | 链路健康度监控 | 只转状态；原始图像由既有 Orbbec 节点发布（注释里说明分工） |
| **kinematics_node** | `/arm/{left,right}/flange_pose`（发布）<br>`/arm/compute_fk`、`/arm/compute_ik`（服务）<br>TF 链 `*_arm_base → *_flange` | 运动学计算 | **只读、绝不发运动**；2.5 s 新鲜度校验 |
| **lidar_subscriber** | 订阅 `/x10/scan`、`/x10/lslidar_point_cloud` | 雷达链路自检 | 独立 `--duration`/`--json-output`/`--log-file` 命令行入口，退出码表示健康与否；固定 `ROS_DOMAIN_ID=99` |

---

## 五、贯穿全包的逻辑主线（最重要的部分）

### 1. 所有写操作统一走 bridge 的"两段式"准入
`bridge_client.py` 的 `command()` 是关键路径：

```
POST /v1/components/prepare  → 拿到 admission_token（一次性）
POST /v1/components/command  → 带 token 真正下发
```

每次请求都带 `X-Bridge-Timestamp` / `X-Bridge-Nonce` / `X-Bridge-Signature`，签名是对
`METHOD\nPATH\nTIMESTAMP\nNONCE\nSHA256(body)` 的 HMAC-SHA256，密钥读自
`~/.config/robot-agent/guohua-bridge.key`。每次命令还强制刷新 `config_sha256()`，确保配置没被人改过 —— 这是一种"配置指纹一致性"校验。

> **含义**：ROS 2 侧拿不到也绕不过安全门禁。急停、admission、命令账本都在 bridge，节点只是调用方。

### 2. 机械臂：为什么是"多次小 jog"而不是"发一条轨迹"
bridge 提供的运动原语是**有界单关节步进（jog）**，不是轨迹流。于是 `arm_node._drive_to()` 把绝对目标拆解：

```
读当前反馈 → 算误差 → 若 |误差| ≤ 容差 结束
           → 若 |误差| < min_executable_step(0.4°) 警告后按"可接受停止"收尾
           → 否则按 max_step(1.5°) 夹紧，发一次 jog，重读反馈，循环（上限 40 次/关节）
```

三个参数都带着**实测依据**（源码注释写得很清楚）：
- `max_step_deg = 1.5`：等于上限会被 STEP_LIMIT 拒，所以留余量；
- `min_executable_step_deg = 0.4`：控制器实测最小可执行步长 0.25°~1.3°，比它小的修正会被判 TIMEOUT；
- `max_steps_per_joint = 40`：防死循环。

**这是一个设计得相当克制的点**：残差小于物理可执行下限时，选择"警告 + 成功"，而不是把整次运动判失败或硬发命令换来 TIMEOUT。

### 3. 灵巧手：停止代次 + 忙锁 + 单实例
- **停止代次**：`stop_generations[side]` 每次 stop 自增；长命令执行中会比对代次，一旦变化立刻放弃剩余动作（`HAND_STOP_GENERATION_CHANGED`）。这是"停止要能打断运动"的正确实现方式。
- **`accept_commands` 闸门**：节点启动后先空转 5 次 `spin_once`，检查是否已有同名 `guohua_hand_node`，有则自杀，没有才开门。防"两套 SDK 同时抢手"。
- 位置模式（`POSITION_CONTROL`）是**整手六轴一次写入**，注释明确警告"未指定轴填 0 等于回零"；相对模式（`RELATIVE`）才是单次六轴增量、不做单指循环 —— 都是为了避开"逐指写导致的途中堵转/半途状态"。

### 4. 底盘：宁可不通透，也不瞎换算
`README_BASE.md` 记录了完整的实测过程，态度非常鲜明：

- 只发厂家原始数值 `linear_raw`/`angular_raw`（0..100 / 0..50），**不换算 m/s、rad/s、米**；
- `accepted` / `stop_frames_sent` 只表示"帧交给 SocketCAN 了"/"停车帧写进本机接口了"，**不表示底盘到位或已停稳**；
- 里程计字段是"小端 IEEE-754 推断"，因此 `units_verified=false` 硬编码为 false；
- 实测发现 `0x301` 的 8 字节与 `0x103` 完全相同 → 明确写下"不能据此当可信电量"，电量 155% 被标 `battery_valid=false`；
- `0x303` 之类 CRC 算法未定义 → 不假装校验通过。

**这是整个包里最专业的部分**：文档区分了"链路已验证" / "现场目视验证" / "语义未确认"三级证据，没有把"能发出去"说成"能控制"。

### 5. 运动学：只算不动
`kinematics.py` 是独立的纯数学模块（7 轴标准 DH、阻尼最小二乘 IK、数值雅可比、6×6 高斯消元），**不依赖 rclpy**，可单独测试。`kinematics_node` 只用它发 TF 和应答 FK/IK 服务，注释与 README 反复强调：IK 结果**未做碰撞与真实限位校验，不能直接下发运动**。

---

## 六、接口清单

**话题（Topics）**
| 方向 | 名称 | 类型 |
|---|---|---|
| 发布 | `/guohua/arm/joint_states` | `sensor_msgs/JointState`（度→弧度已转换） |
| 发布 | `/guohua/arm/status` | `ArmStatus` |
| 发布 | `/guohua/arm/{left,right}/flange_pose` | `geometry_msgs/PoseStamped` |
| 订阅 | `/guohua/arm/target_poses` | `ArmTargetPoses`（度） |
| 发布 | `/guohua/hand/state`、`/hand/{id1,id2}/state`、`/result`、`/diagnostics` | `HandState` / `HandSideState` / `String` |
| 订阅 | `/guohua/hand/command`、`/hand/{id1,id2}/command` | `HandCommand` |
| 发布 | `/guohua/camera/{rgb,depth}/status` | `CameraStatus` |
| 发布 | TF `{left,right}_arm_base → *_link_N → *_flange` | `tf2` |

**服务（Services）**
`/arm/{ready,stop,change_ctrl_mode,compute_fk,compute_ik}`
`/hand/{prepare,configure,clear_error,stop}`
`/base/{move_raw,stop,drive,query_odometry,query_status}`

**并发模型**：`arm_node`/`base_node` 用 `MultiThreadedExecutor(2)`，`hand_node` 用 `(4)` 并配 `ReentrantCallbackGroup`（命令、服务）与 `MutuallyExclusiveCallbackGroup`（状态发布）。`kinematics_node`/`camera_node` 用默认单线程。

---

## 七、值得注意的问题与风险

### 构建/打包层面
1. **`setup.py` 没有安装 `examples/`**，`data_files` 只登记了 launch 和 package.xml —— 示例脚本只能在源码树里跑。
2. **`guohua_sdk/package.xml` 缺 `<exec_depend>launch</exec_depend>` / `launch_ros`**，但两个 launch 文件都 import 了它们；`python3`/`numpy` 类依赖也未声明（当前代码纯标准库，暂无实害）。
3. `package.xml` 的 `<depend>tf2_ros` 等到位，但 `guohua_msgs` 未声明对 `geometry_msgs` 的 `build_depend`（只写了 `<depend>`，实际可用）。
4. 仓库里混入了 `__pycache__/`、`install/`、`build/`、`log/` 以及两个 `.bak-*` 备份文件（`02_arm_move_joints.py.bak-20261012-spinner`、`07_hand_manual.py.bak-20261002-state-wait`），说明这是现场调试留下的工作副本，**建议加 `.gitignore` 并清理**。

### 代码层面
5. **私有方法被外部直接调用**：`hand_node._side_state`/`_stop`/`_on_configure` 与 `base_node.stop` 都直接调 `self.bridge._signed_request(...)`，绕过 `command()` 的统一准入流程。功能上是有意为之（读操作、专用 stop 端点），但把 `_signed_request` 从"私有"变成事实上的公开 API，**建议在 `BridgeClient` 里补 `hand_state()`/`hand_stop()`/`base_stop()` 等正式方法**。
6. **`arm_node._publish_state` 每秒调一次 `bridge.health(refresh=True)`**，即每秒多一次签名 HTTP 往返；若 bridge 卡顿会拖慢状态发布（虽有 try/except 兜底）。
7. **`base_node.move()` 走 `base_velocity` 接口，`drive()` 走 `base_drive` 接口** —— 两个不同 bridge 接口语义相近，命名易混，且 `move_raw` 的 `int16` 与 `drive` 的 `uint16` 类型不一致（负数在后者的 uint 下会溢出）。
8. **`lidar_subscriber` 硬编码 `ROS_DOMAIN_ID=99`**（`additional_env`），而主 launch 未设置 domain。若现场环境变量不是 99，雷达与其他节点会**互相看不见**，属于隐性配置耦合。

### 已验证 / 未验证边界（最重要，直接抄自源码与文档）
| 项 | 状态 |
|---|---|
| 机械臂 jog 运动链路 | 有示例与参数依据，但 `04` 等脚本经历多次修改（有 `.bak`），说明仍在调参 |
| 灵巧手位置/相对控制 | 有实测记录（大步长易锁 `stall`，小步 1% 速度可行） |
| 底盘下行运动 | 现场目视确认"前进了、已停稳"（2026-10-10） |
| **底盘里程计** | ❌ 语义/单位/CRC 均未确认，`units_verified=false`，不发布 `/odom` |
| **底盘电量/故障码** | ❌ 实测电量 155%、故障码 250 无法解释，`battery_valid=false` |
| **底盘反馈帧** | ❌ 从未收到过 RX，`stop_frames_sent` 不能证明真停 |
| **灵巧手电流** | ❌ 该固件恒为 0，不可信 |
| **DH 模型** | ⚠️ 2026-10-03 读取，未做基座→机身的安装外参标定 |
| **IK 解** | ⚠️ 无碰撞、无真实限位校验，禁止直接下发 |

---

## 八、总体评价

**优点：**
- 分层干净，`bridge_client.py` 是唯一的通信出口，易于替换/测试；
- 安全责任下沉到 bridge，ROS 2 层不重复实现门禁，也不试图绕过；
- 运动分解、停止代次、单实例检测、忙锁这一套"现场会踩的坑"都想到了；
- **文档诚实度罕见地高**：明确区分"能发出去"/"看到了"/"语义确认"，未验证项绝不写成已验证；
- 记录了大量实测数据（CAN 帧、计数、卡阻位置），对后续接手的人极有价值。

**主要短板：**
- 缺少单元测试（`kinematics.py` 本是最适合测试的模块，且完全无 ROS 依赖）；
- 打包声明不完整（launch 依赖、examples 未安装）；
- 私有方法外泄、接口命名与类型不统一，属于"能跑但会积债"的状态；
- 底盘反馈缺失是**硬件/协议层面**的硬约束，短期无法靠软件补上 —— 这也是不提供 `/odom` 的原因。

**一句话总结：** 这是一个**为现场调试而生、以"安全 + 不撒谎"为最高优先级**的 ROS 2 适配层，工程骨架克制而清晰；短板集中在打包规范性、测试覆盖和少量接口一致性上，不影响其作为调试/验证工具使用，但在产品化之前需要补齐这部分。
