"""启动国华 ROS2 SDK（机械臂、运动学、灵巧手、相机和雷达）。

修正了原实现中的三个耦合问题：

1. ``guohua-bridge.service`` 原来和 hand 服务一起、挂在 ``enable_hand`` 下面。
   ``enable_hand:=false`` 时不启 bridge，arm / base / camera 全部连不上。
   现在 bridge 由独立的 ``enable_bridge`` 控制（默认 ``true``）。

2. ``hand_backend`` 的 ``OnProcessExit`` 原来不看返回码，systemctl 失败也会起
   ``hand_node``（然后节点对着不存在的 bridge 空转）。现在只有返回码为 0 才启动。

3. ``lidar.launch.py`` 在 systemctl 失败时会 ``Shutdown`` 整个 launch，
   而 ``enable_lidar`` 原来默认 ``true`` —— 没有 ``guohua-lidar.service`` 的机器上，
   一启动整个 SDK 就被雷达关掉。现在 ``enable_lidar`` 默认 ``false``。
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    bridge_base = LaunchConfiguration('bridge_base')
    bridge_key = LaunchConfiguration('bridge_key')
    compressed = LaunchConfiguration('publish_compressed')
    enable_bridge = LaunchConfiguration('enable_bridge')
    enable_hand = LaunchConfiguration('enable_hand')
    enable_camera = LaunchConfiguration('enable_camera')
    enable_base = LaunchConfiguration('enable_base')

    # ---- bridge：公共依赖，独立于 hand 启停 --------------------------------
    bridge_backend = ExecuteProcess(
        cmd=['systemctl', '--user', 'start', 'guohua-bridge.service'],
        output='screen', condition=IfCondition(enable_bridge))

    def report_bridge_failure(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='[guohua_sdk] guohua-bridge.service 启动失败（rc=%d）；'
                                '检查 systemctl --user status guohua-bridge.service'
                                % event.returncode)]
        return []

    register_bridge = RegisterEventHandler(OnProcessExit(
        target_action=bridge_backend, on_exit=report_bridge_failure))

    # ---- 灵巧手：只有后端启动成功才起 hand_node ----------------------------
    hand_backend = ExecuteProcess(
        cmd=['systemctl', '--user', 'start',
             'guohua-hand@id1.service', 'guohua-hand@id2.service'],
        output='screen', condition=IfCondition(enable_hand))
    hand_adapter = Node(
        package='guohua_sdk', executable='hand_node', name='guohua_hand_node',
        output='screen', condition=IfCondition(enable_hand),
        parameters=[{'bridge_base': bridge_base, 'bridge_key': bridge_key,
                     'state_period_sec': 0.5}])

    def start_hand_adapter(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='[guohua_sdk] 灵巧手后端启动失败（rc=%d），不启动 hand_node'
                                % event.returncode)]
        return [hand_adapter]

    register_hand = RegisterEventHandler(OnProcessExit(
        target_action=hand_backend, on_exit=start_hand_adapter))

    return LaunchDescription([
        DeclareLaunchArgument('bridge_base', default_value='http://127.0.0.1:8765'),
        DeclareLaunchArgument('bridge_key',
                              default_value='~/.config/robot-agent/guohua-bridge.key'),
        DeclareLaunchArgument('publish_compressed', default_value='false'),
        DeclareLaunchArgument('enable_bridge', default_value='true',
                              description='由本 launch 启动 guohua-bridge.service'),
        DeclareLaunchArgument('enable_hand', default_value='true'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_base', default_value='true'),
        # 默认 false：lidar.launch.py 在 systemctl 失败时会关闭整个 launch。
        # 只有确实装了 guohua-lidar.service 的机器才打开它。
        DeclareLaunchArgument('enable_lidar', default_value='false',
                              description='需要 M10P 雷达时显式设为 true'),
        DeclareLaunchArgument('lidar_namespace', default_value='x10'),

        register_bridge,
        bridge_backend,

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('guohua_sdk'), 'launch', 'lidar.launch.py'])),
            condition=IfCondition(LaunchConfiguration('enable_lidar')),
            launch_arguments={'lidar_namespace': LaunchConfiguration('lidar_namespace')}.items()),

        Node(package='guohua_sdk', executable='arm_node', name='guohua_arm_node',
             output='screen',
             parameters=[{'bridge_base': bridge_base, 'bridge_key': bridge_key}]),
        Node(package='guohua_sdk', executable='kinematics_node',
             name='guohua_kinematics_node', output='screen'),

        register_hand,
        hand_backend,

        Node(package='guohua_sdk', executable='base_node', name='guohua_base_node',
             output='screen', condition=IfCondition(enable_base),
             parameters=[{'bridge_base': bridge_base, 'bridge_key': bridge_key}]),
        Node(package='guohua_sdk', executable='camera_node', name='guohua_camera_node',
             output='screen',
             condition=IfCondition(enable_camera),
             parameters=[{'bridge_base': bridge_base, 'bridge_key': bridge_key,
                          'publish_compressed': compressed}]),
    ])
