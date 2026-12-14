# 底盘移动驱动 — 完整性检查

> 检查对象：`base_node.py` + 5 个 `Base*.srv` + launch + README_BASE.md
> 方式：静态审查（本机为 Windows，无法运行 ROS 2；`pwsh` 被沙箱 ACL 拒绝，未做运行期验证）
> 日期：2026-12-01

---

## 结论

| 维度 | 判定 |
|---|---|
| **运动下发链路（命令 → 出帧 → 停车）** | ✅ 闭环完整 |
| **接口定义 ↔ 节点实现** | ✅ 字段 100% 覆盖 |
| **安装产物与源码一致性** | ✅ 完全一致 |
| **传感器/健康反馈面** | ❌ 几乎没有 |
| **工程化（测试/示例/版本控制）** | ❌ 缺失 |
| **综合** | ⚠️ **可作为「执行器驱动」用，不够格叫「底盘驱动」** |

一句话：**它只做了 actuator 那一半，sensor 那一半基本没做。** 能把底盘动起来、能停车、不撒谎；但底盘现在是什么状态、CAN 链路好不好、数据新不新鲜，ROS 侧一概不知道。

评分（主观）：功能闭环 **70%**，工程完整性 **45%**。

---

## 一、先说完整的部分（已验证）

### 1. srv ↔ 节点字段映射 100% 覆盖
逐个核对，无遗漏字段：

| 服务 | 请求字段 | 响应字段 | 结论 |
|---|---|---|---|
| `BaseMoveRaw` | `linear_raw` `angular_raw` `duration_ms` | `accepted` `stop_frames_sent` `message` | 全读全写 ✓ |
| `BaseStop` | — | `stop_frames_sent` `message` | 全写 ✓ |
| `BaseDrive` | 6 个字段全部读取 | 4 个字段全部赋值 | ✓ |
| `BaseQueryOdometry` | — | 8 个字段 | ✓（`units_verified` 恒 false，符合文档） |
| `BaseQueryStatus` | — | 5 个字段 | ✓ |

### 2. 安装产物与源码一致（无「改了没装」问题）
- `install/guohua_sdk/lib/python3.10/site-packages/guohua_sdk/base_node.py` 与 `src/.../base_node.py` **逐行相同**
- `install/guohua_msgs/.../srv/_base_{drive,move_raw,query_odometry,query_status,stop}.py` 五个服务均已生成
- colcon 最近一次构建日志 `packages_select=['guohua_sdk']` —— 只重编了 SDK，msgs 早在之前构建完成，**不存在「新服务没编译」的坑**

### 3. 安全语义如实上报
`units_verified` 硬编码 `False`；`battery_valid` 透传 bridge 判定（实测 155% 被判无效）；不发布 `/cmd_vel` 和 `/odom`；`accepted` / `stop_frames_sent` 的弱语义在 srv 注释和 README 里都写明了。这部分做得比大多数驱动诚实。

### 4. 危险动作有物理刹车
`drive` / `move` 无论成功失败，bridge 侧均尝试发 5 帧 `0x200#00...00` 停车帧（README 有 `candump` 实测记录）。

---

## 二、完整性缺口（按严重度）

### 🔴 严重

**S1. launch 不配置 CAN 接口 —— 起了服务但不保证能用**

`guohua_sdk.launch.py:20-23` 只启动 `guohua-bridge.service`、`guohua-hand@id1/id2`，**没有 `guohua-can1.service`**，且该单元文件也不在仓库里。而 `README_BASE.md:41` 只写「应在开机时自动将 can1 配置为 500 kbit/s」「执行命令前仍应检查接口状态」。

→ **launch 起来后 `/guohua/base/*` 五个服务都在，但底盘到底能不能出帧是未知的**，全靠现场手工 `ip -details link show can1`。这是最实质的一处断裂。

**参考修法**：照 `lidar.launch.py:20-24` 的 `OnProcessExit` + `EmitEvent(Shutdown)` 模式，can1 配置失败就让整个 launch 失败。

**S2. 只有服务，没有任何状态话题**

`base_node.py` 全文**没有 `create_publisher`、没有 `create_timer`**。对比：

| 节点 | 周期状态 | 频率 |
|---|---|---|
| `arm_node` | `/arm/joint_states` + `/arm/status` | 1.0 s |
| `hand_node` | `/hand/state` + 2 路 side state + diagnostics | 0.5 s |
| `camera_node` | `/camera/{rgb,depth}/status` | 1.0 s |
| **`base_node`** | **无** | — |

→ 底盘状态只能靠上层**同步阻塞调用服务**去拉，无法周期监控、无法进 rosbag、无法做「运动中盯状态」。对移动底盘来说这是硬缺口。

**S3. 没有任何链路自检 / 健康查询**

CAN 是否 UP、是否 500 kbit/s、是否 ERROR-ACTIVE、TX/RX 计数、bus-error —— 这些 README 让用户手工查的东西，ROS 侧**一个对应服务都没有**。`query_status` 查的是电量和故障码，不涉及 CAN 链路本身。

→ 建议补 `BaseQueryCanState.srv`（state / bitrate / tx_count / rx_count / error_count）和 `/guohua/base/state` 话题。

### 🟠 中等

**M1. `stop()` 的 `stop_frames_sent` 取值层级与 drive/move 不一致**

```python
# drive  (:45)
response.stop_frames_sent = bool(data.get('stop_frames_sent'))          # 读 data 子层
# move   (:95)
... result.get('data', {}).get('stop_frames_sent')                       # 读 data 子层
# stop   (:107)
response.stop_frames_sent = bool(result.get('stop_frames_sent'))         # 读顶层 ❗
```

三者**不可能同时正确**。读错层级时 `bool(None)` 静默变 `False` —— 把「没读到」说成「没发停车帧」，恰好落在安全侧，但掩盖了契约错误。

**M2. `stop()` 绕过准入协议**

`base_node.py:106` 直接 `_signed_request('POST', '/v1/base/stop', body={})`，不走 `prepare → command`，也没有 stop generation。对比 `hand_node._stop():130-142` 会先自增 `stop_generations`。

→ 底盘**没有「停止要能打断运动」的机制**，只能指望 CAN 帧乱序侥幸。

**M3. 零并发保护**

`:22-32` 五个服务共用 `ReentrantCallbackGroup`，**没有任何锁**：
- 两次 `drive` 并发 → 两股帧交错下发
- `drive` 执行中（最长 ~1000 ms + 5 帧停车）`stop` 并发进入 → 无序号保护

对比：`arm_node` 有 `_busy` 锁（`:103`），`hand_node` 有 `command_lock` + generation。**base 什么都没有**。

**M4. `result.get('data', {})` 空值不安全**

`drive:43` 和 `move:95` 用 `result.get('data', {})`。若 bridge 返回 `{"data": null}`，`.get()` 拿到的仍是 `None`（默认值只在**键不存在**时生效），随后 `None.get(...)` 抛 `AttributeError`，被 `except` 吞掉 → 用户看到的是无关的 `'NoneType' object has no attribute 'get'`。

`hand_node.py:107` 用的是正确写法 `result.get('data') or {}`。**建议全仓统一成后一种。**

**M5. `robot_id` 未参数化**

`arm_node:31`、`hand_node:30`、`camera_node:27` 都声明了 `robot_id`；`base_node:18-21` **只声明了 `bridge_base` 和 `bridge_key`**，`BridgeClient` 用默认 `guohua_01`。多机现场无法配置。

**M6. `main()` 无异常处理，且全仓风格不统一**

`base_node.main():116-126` 只有 `try/finally`，**没有 `except`**。
- `lidar_subscriber:113` 捕获 `(KeyboardInterrupt, ExternalShutdownException)` ← 正确
- `arm_node` / `hand_node` / `camera_node` / `kinematics_node` 只捕获 `KeyboardInterrupt`
- `base_node` 一个都不捕获

ROS 2 Humble 下 Ctrl+C 抛的是 `ExternalShutdownException`，不是 `KeyboardInterrupt` → base_node 退出会打 traceback，arm/hand/camera 大概率也会。

**M7. 无单实例检测**

`hand_node.main():271-275` 会空转 5 次 `spin_once` 查重名节点，重名就自杀。`base_node` **没有**。

而 `README_BASE.md:41` 恰好明确警告：「临时 `guohua-base-node.service` 与完整 launch 的 base_node 会重复服务，须手工关闭」—— 这个坑用 hand 同款检测就能消掉，**属于已知却未修**。

**M8. 响应无时间戳**

`BaseQueryOdometry.srv` 和 `BaseQueryStatus.srv` **都没有 `std_msgs/Header`**。拿到的里程计/电量无法判断数据新鲜度（对比 `ArmStatus` 是有 header 的）。对里程计来说这挺致命——不知道是不是 3 秒前的数据。

### 🟡 轻微 / 一致性

**L1. 无任何范围与枚举校验，全部透传给 bridge**
| 字段 | srv 允许 | 协议实际 | 节点校验 |
|---|---|---|---|
| `light_bits` | 0..255 (uint8) | 0..15（低 4 位） | ❌ |
| `duration_ms` | 0..65535 (uint16) | 1..1000 | ❌ |
| `linear/angular_direction` | 任意字符串 | forward/backward/left/right | ❌ |
| `linear_raw` (drive) | 0..65535 (uint16) | 0..100 | ❌ |

越界后只能得到一个笼统的 bridge 错误串，而不是 `linear_raw 必须 0..100` 这种明确提示。

**L2. `BaseMoveRaw` 与 `BaseDrive` 语义/类型都不统一**
- `BaseMoveRaw.linear_raw` 是 **int16**（可为负），但 README 说「只支持前进和左转」→ **负数语义未定义**，接口自相矛盾
- `BaseDrive.linear_raw` 是 **uint16**，另加 `linear_direction` 字符串表达方向

两代接口并存、类型不同、方向表达方式不同，容易误用。

**L3. `frame_hex` 依赖 bridge 内部键名 `payload_hex`**
`base_node.py:46` 读 `data.get('payload_hex', '')`，srv 字段却叫 `frame_hex`。bridge 键名一改就**静默变成空串**，没有任何告警。

**L4. 无示例脚本**
`examples/01~08` 里 grep `base`/`底盘` **零命中**，全是臂/手/相机/FK-IK。README_BASE.md 只给手抄的 `ros2 service call`。

**L5. 无测试**
`src/**/test/**` 不存在，`colcon test` 无内容。

**L6. 无版本控制**
工作空间没有 `.git`。所谓的「历史」只有两个 `.bak` 文件。对一个会驱动重型设备运动的包来说，这是完整性的一部分。

**L7. `stop()` 把整个 dict 塞进 message**
`:108` `response.message = str(result)` —— 用户看到的是 Python dict 的字符串表示，不是给人读的消息。

---

## 三、修复优先级建议

| 优先级 | 事项 | 工作量 |
|---|---|---|
| P0 | launch 启动并校验 `guohua-can1.service`（照 lidar 的失败即 Shutdown） | 小 |
| P0 | 统一 `stop_frames_sent` 取值层级，`stop()` 走 bridge 正式方法 + 纳入 generation | 小 |
| P1 | 补 `/guohua/base/state` 周期话题 + CAN 链路健康服务 | 中 |
| P1 | 加 `command_lock`：`drive`/`move` 互斥、`stop` 可抢占 | 小 |
| P1 | 全仓 `result.get('data', {})` → `result.get('data') or {}` | 小 |
| P1 | `base_node` 补 `robot_id` 参数、单实例检测、`ExternalShutdownException` | 小 |
| P2 | 两个 Query 响应加 `std_msgs/Header` | 小 |
| P2 | 入口参数范围校验，报错写成 `[0,100]` 这种人话 | 小 |
| P2 | 补 `examples/09_base_selfcheck.py`（默认只读 `query_odometry`/`query_status`，运动需显式 `--confirm`） | 中 |
| P3 | 统一 `BaseMoveRaw` 与 `BaseDrive`（建议废弃 move_raw 的方向语义） | 中 |
| P3 | `git init` + 清理 `.bak` / `__pycache__` | 小 |

---

## 四、附：完整性的具体含义

对这个包来说，「完整」应当至少包含四条链路，当前状态：

| 链路 | 状态 |
|---|---|
| **控制链路**：命令下发 → CAN 出帧 → 停车帧 | ✅ 完整（含安全兜底） |
| **观测链路**：状态回读 → 周期话题 / 带戳响应 | ❌ 断裂（只有一次性服务，无时间戳） |
| **自检链路**：CAN 接口状态 / 链路健康 / 配置断言 | ❌ 断裂（依赖手工命令） |
| **验证链路**：单元测试 / 示例 / 版本控制 | ❌ 缺失 |

前两条里，控制链路做得相当扎实（有实测记录、有停车兜底、有诚实语义）；后三条基本是空的。这就是为什么给它「执行器驱动」及格、「底盘驱动」不及格。
