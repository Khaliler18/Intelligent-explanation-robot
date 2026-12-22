# 国华底盘 ROS 2 封装（2026-10-10）

底盘与机械臂、灵巧手共用本机 `guohua-bridge` 服务，但底盘的实际下行设备是 USB-CAN 的 `can1`。只允许 500 kbit/s、UP、ERROR-ACTIVE 时写入厂家标准帧 `0x200`。桥接命令受现有 HMAC、单次 admission、停止代次和持久命令账本约束。

ROS 2 SDK 提供 `/guohua/base/move_raw`（`guohua_msgs/srv/BaseMoveRaw`）和 `/guohua/base/stop`（`guohua_msgs/srv/BaseStop`）。`move_raw` 接收厂家原始数值 `linear_raw`、`angular_raw`，只支持前进和左转方向；当前上限分别为 100、50，单次时间 1..1000 ms。运动中每约 100 ms 重发，结束或异常时尝试发送五个 `0x200#0000000000000000`。`stop` 独立于机械臂停止入口。

已对照厂家实例验证的编码：`(48,0)` → `200#01003000000000B9`；`(48,48)` → `200#010030010030001B`。现场曾目视确认这两类命令运动、停止，但**没有可靠的底盘反馈帧**。因此返回的 `accepted` 只表示帧曾交给 SocketCAN；`stop_frames_sent` 只表示停车帧已写入本机 CAN 发送接口。不能据此断言底盘到位或实际停止。服务不发布 `/cmd_vel` 和 `/odom`，也不把原始速度换算成 m/s、rad/s 或距离。

主 launch `guohua_sdk.launch.py` 默认启动 `base_node`，可用 `enable_base:=false` 关闭。启动后用 `ros2 service list | grep /guohua/base` 检查两个服务。

2026-10-10 ROS 2 路径两次 500 ms 前进测试：`/guohua/base/move_raw` 两次都返回 accepted=true、stop_frames_sent=true、message=BASE_CAN_SENT_CHASSIS_EXECUTION_UNVERIFIED；每次 `candump` 实录 5 帧 `200#01003000000000B9`，随后 5 帧 `200#0000000000000000`，CAN 错误为 0。第一次遥控器关闭，现场没有给出运动结论；第二次遥控器打开，用户目视确认“前进了，已停稳”。两次 RX 计数始终为 0，未得到底盘反馈。下行运动链路已由现场目视验证；里程计和设备回报仍未验证。

2026-10-11 已在同一 `can1`、500 kbit/s 物理链路实测里程计查询：发送**标准数据帧 ID `0x100`、DLC=0、无数据字节**（SocketCAN 写 16 字节 `can_frame`，其中 `len=0`）。设备立即返回 `101#9C1DDBBC9ABB583E`、`102#ACD59D3F73E3E239`、`103#9BFBFABA01020304`；RX 计数从 488 增至 491，TX 从 20 增至 21。对应 `can-utils` 命令为 `cansend can1 100#`，不是远程帧 `100#R`，也不是八字节全零 `100#0000000000000000`。此结果只确认查询触发和原始报文，不代表两份协议表冲突的 0x102/0x103 字段语义已判定。

2026-10-11 同一链路实测整机状态查询：发送**标准数据帧 ID `0x300`、DLC=0**，立即收到 `301#9BFBFABA01020304`，RX 从 491 增至 492，TX 从 21 增至 22。对应命令 `cansend can1 300#`；`0x301` 为回报 ID，不向它发送查询。注意 `0x301` 的 8 字节与上一次 `0x103` 完全相同，不能据协议表直接当作可信电量或整机状态，需要对照多次样本或固件说明。

## 扩展接口

主 launch 的 `base_node` 另提供 `/guohua/base/drive`（`BaseDrive`）、`/guohua/base/query_odometry`（`BaseQueryOdometry`）、`/guohua/base/query_status`（`BaseQueryStatus`）。原来的 `/guohua/base/move_raw` 和 `/guohua/base/stop` 保持兼容。`drive` 的 `linear_direction` 为 `forward` 或 `backward`，`angular_direction` 为 `left` 或 `right`；`linear_raw` 为 0..100、`angular_raw` 为 0..50 厂家原始数值，`duration_ms` 为 1..1000，`light_bits` 为 0..15，按协议放在数据字节 6 的低四位。每次运动结束仍发送五帧停车帧；响应中的 `accepted` 和 `stop_frames_sent` 是本机发送结果，不能证明底盘里程或设备侧停稳。

`query_odometry` 一次发 `100#`，收齐三帧后按小端 IEEE-754 32 位浮点数**推断**解码 X、Y、车身角度、线速度、角速度，以十进制小数返回；`query_status` 一次发 `300#`，将电量字段和故障码按十进制返回。服务响应不列出报文或十六进制字段。查询使用一个接收 socket 在发出请求前监听，等待最多 0.5 秒。小端浮点是根据现有样本的数值合理性推断，协议表未写明编码、里程计单位或 CRC16 算法；`units_verified=false`，不发布 `/odom`。500 kbit/s 必须先在 `can1` 配好，节点不会暗中改变接口波特率。

本实现以用户指定的 `AGV-CAN协议.xlsx` 为字段映射依据：`0x101` 的前/后四字节为 X/Y，`0x102` 的前/后四字节为角度/线速度，`0x103` 的前四字节为角速度；`0x301` 的字节 0、2 分别标作电量百分比、故障。表中线速度单位写 `mm/s`，但示例 `0x0064 → 1 m/s` 按数值相当于 `cm/s`；因此目前不换算 SI 单位。实测 `0x301` 电量字段十进制为 155，服务将 `battery_valid=false`，不能当作有效电量；故障码十进制为 250，但含义尚未定义。查询回包的校验算法未由表格定义。线速度原始值暂封顶 100、角速度封顶 50；48 是已实测运动的数值，100/50 未做物理运动验收。

进入 Jetson 终端后：

```bash
source /opt/ros/humble/setup.bash
source /home/jetson/robot_driver_ws/install/setup.bash
ros2 service call /guohua/base/query_odometry guohua_msgs/srv/BaseQueryOdometry
ros2 service call /guohua/base/query_status guohua_msgs/srv/BaseQueryStatus
```

运动调用示例（会使底盘运动；现场安全确认后才执行）：

```bash
ros2 service call /guohua/base/drive guohua_msgs/srv/BaseDrive \
  "{linear_direction: forward, linear_raw: 48, angular_direction: left, angular_raw: 0, light_bits: 0, duration_ms: 300}"
```

`linear_raw=0,angular_raw=0,light_bits=0` 会编码为全零停车帧。`drive` 运行期间约每 100 ms 重发运动帧，结束时发五次停车帧。`guohua-can1.service` 应在开机时自动将 `can1` 配置为 500 kbit/s；执行命令前仍应检查接口状态。单独测试用的 `guohua-base-node.service` 是临时服务；运行完整 `guohua_sdk.launch.py` 前应关闭临时节点，避免重复服务。

2026-10-11 扩展后，ROS 2 两包构建通过；八个厂家运动示例及全零停车帧离线编码一致。未执行新的物理运动。现场 ROS 2 查询：`query_odometry` 返回 101=`9C1DDBBC9ABB583E`、102=`ACD59D3F73E3E239`、103=`9BFBFABA01020304`，`query_status` 返回 301=`9BFBFABA01020304`；CAN 错误计数 0。

指定 AGV-CAN 协议后的重建及实测：里程计字段按协议拆成 X=`9C1DDBBC`、Y=`9ABB583E`、角度=`ACD59D3F`、线速度=`73E3E239`、角速度=`9BFBFABA`、CRC16 字节=`0102`；整机回报字段为电量字段字节=`9B`、故障字段字节=`FA`、CRC8 字节=`04`。这些仅是**位置对应的原始字节**，并不证明回报已通过校验或数值有效。服务实测后关闭临时底盘节点，Bridge 仍 active；can1 500 kbit/s、ERROR-ACTIVE、错误计数 0。

2026-10-11 查询显示改为十进制：现有样本在 ROS 2 中返回 `x=-0.026748`、`y=0.211653`、`heading=1.233083`、`linear_speed=0.000433`、`angular_speed=-0.001915`、`units_verified=false`。整机状态返回 `battery_percent=155.0`、`battery_valid=false`、`fault_code=250`。这是小端浮点推断结果，数值编码、单位、校验与实机真实性尚未验收。两包重建与两项现场查询均通过，没有运动测试。用户测试期间临时底盘节点正在后台运行；完整 launch 前须停止它以避免重复服务。
