"""底盘移动专用 launch：CAN 预检 → bridge → base_node（可选 candump 抓帧）。

相对 `guohua_sdk.launch.py` 的差别，全部是为了底盘移动精度测试：
  1. 只拉底盘相关进程，不牵连 hand / camera / lidar；
  2. bridge 的启动独立于 enable_hand，且真正检查 systemctl 退出码
     （原 launch 在 enable_hand:=false 时不启 bridge，也不看返回码）；
  3. 发任何运动帧之前先校验 canX：存在 / UP / ERROR-ACTIVE / 500 kbit/s，
     不通过就直接关掉 launch，而不是把运动帧发进一个没配好的链路；
  4. 可选 candump，把每一帧打到控制台，用来核对帧数与编码。

⚠ 本系统没有可信的底盘反馈帧，里程计 units_verified 恒为 false，
  所以「移动精度」只能靠外部量具测量（卷尺 / 量角器 / 外部跟踪）。
  本 launch 只保证命令链路正确且可重复，不提供真实里程。

用法：
    ros2 launch guohua_sdk base.launch.py
    ros2 launch guohua_sdk base.launch.py enable_candump:=true
    ros2 launch guohua_sdk base.launch.py require_can:=false      # 已知链路 OK 时跳过预检
    ros2 launch guohua_sdk base.launch.py enable_bridge:=false    # bridge 已由别处托管
    ros2 launch guohua_sdk base.launch.py include_arm:=true       # 需要 /guohua/arm/ready 时

启动后可用服务：
    /guohua/base/drive            BaseDrive          方向 + 原始值 + 时长(1..1000 ms)
    /guohua/base/move_raw         BaseMoveRaw        仅前进/左转的老接口
    /guohua/base/stop             BaseStop           独立停车
    /guohua/base/query_odometry   BaseQueryOdometry  里程计（语义未验证）
    /guohua/base/query_status     BaseQueryStatus    电量/故障（可信度未验证）
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _fatal_on_failure(label: str, hint: str):
    """构造一个「子进程非零退出就关闭整个 launch」的事件处理函数。"""
    def handler(event, context):  # noqa: ARG001
        if event.returncode == 0:
            return []
        return [
            LogInfo(msg=f'[base-launch] {label} 失败（rc={event.returncode}）：{hint}'),
            EmitEvent(event=Shutdown(reason=f'{label} failed')),
        ]
    return handler


def generate_launch_description() -> LaunchDescription:
    bridge_base = LaunchConfiguration('bridge_base')
    bridge_key = LaunchConfiguration('bridge_key')
    can_iface = LaunchConfiguration('can_iface')
    can_bitrate = LaunchConfiguration('can_bitrate')

    # ---- 1. CAN 预检：不通过就不让后续运动帧有发出的机会 -------------------
    can_check = ExecuteProcess(
        cmd=['ros2', 'run', 'guohua_sdk', 'can_preflight',
             '--iface', can_iface, '--bitrate', can_bitrate, '--enforce'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('require_can')),
    )

    # ---- 2. bridge：独立启动，失败即关闭 ----------------------------------
    bridge_start = ExecuteProcess(
        cmd=['systemctl', '--user', 'start', 'guohua-bridge.service'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_bridge')),
    )

    # ---- 3. 节点 ---------------------------------------------------------
    arm_node = Node(
        package='guohua_sdk', executable='arm_node', name='guohua_arm_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('include_arm')),
        parameters=[{'bridge_base': bridge_base, 'bridge_key': bridge_key}],
    )

    base_node = Node(
        package='guohua_sdk', executable='base_node', name='guohua_base_node',
        output='screen',
        parameters=[{'bridge_base': bridge_base, 'bridge_key': bridge_key}],
    )

    # ---- 4. 可选抓帧：核对「一次调用到底发了多少帧、编码对不对」 ----------
    candump = ExecuteProcess(
        cmd=['bash', '-c',
             'command -v candump >/dev/null 2>&1 || '
             '{ echo "[base-launch] 未安装 can-utils，跳过 candump"; exit 0; }; '
             'exec candump -ta "$1"',
             'candump', can_iface],
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_candump')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('bridge_base', default_value='http://127.0.0.1:8765'),
        DeclareLaunchArgument('bridge_key',
                              default_value='~/.config/robot-agent/guohua-bridge.key'),
        DeclareLaunchArgument('can_iface', default_value='can1',
                              description='底盘 CAN 接口名'),
        DeclareLaunchArgument('can_bitrate', default_value='500000',
                              description='期望波特率，预检会核对'),
        DeclareLaunchArgument('require_can', default_value='true',
                              description='true=预检不过就关闭 launch'),
        DeclareLaunchArgument('enable_bridge', default_value='true',
                              description='true=由本 launch 启动 guohua-bridge'),
        DeclareLaunchArgument('enable_candump', default_value='false',
                              description='true=把 canX 上每一帧打到控制台'),
        DeclareLaunchArgument('include_arm', default_value='false',
                              description='true=额外起 arm_node，用于调用 /guohua/arm/ready'),

        # 事件处理必须先于目标进程注册
        RegisterEventHandler(OnProcessExit(
            target_action=can_check,
            on_exit=_fatal_on_failure(
                'CAN 预检',
                'canX 未就绪，拒绝向未配置链路发送运动帧'))),
        can_check,

        RegisterEventHandler(OnProcessExit(
            target_action=bridge_start,
            on_exit=_fatal_on_failure(
                'guohua-bridge 启动',
                '检查 systemctl --user status guohua-bridge.service'))),
        bridge_start,

        arm_node,
        base_node,
        candump,

        LogInfo(msg=(
            '[base-launch] 底盘服务就绪后可用：\n'
            '  /guohua/base/drive          方向+原始值+时长(1..1000ms)\n'
            '  /guohua/base/move_raw       仅前进/左转\n'
            '  /guohua/base/stop           独立停车\n'
            '  /guohua/base/query_odometry 里程计（units_verified=false，仅供参考）\n'
            '  /guohua/base/query_status   电量/故障（可信度未验证）\n'
            '[base-launch] 提醒：本底盘无可靠反馈帧，移动精度须用外部量具测量；'
            '若 drive 返回 ARM_NOT_READY，用 include_arm:=true 并先调 /guohua/arm/ready')),
    ])
