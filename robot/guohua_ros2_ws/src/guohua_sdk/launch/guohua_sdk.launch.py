"""启动国华 ROS2 SDK（机械臂、运动学、灵巧手、相机和雷达）。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, IncludeLaunchDescription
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
    enable_hand = LaunchConfiguration('enable_hand')
    enable_camera = LaunchConfiguration('enable_camera')
    enable_base = LaunchConfiguration('enable_base')
    hand_backend = ExecuteProcess(
        cmd=['systemctl', '--user', 'start', 'guohua-bridge.service',
             'guohua-hand@id1.service', 'guohua-hand@id2.service'],
        output='screen', condition=IfCondition(enable_hand))
    hand_adapter = Node(
        package='guohua_sdk', executable='hand_node', name='guohua_hand_node',
        output='screen', condition=IfCondition(enable_hand),
        parameters=[{'bridge_base': bridge_base, 'bridge_key': bridge_key,
                     'state_period_sec': 0.5}])
    return LaunchDescription([
        DeclareLaunchArgument('bridge_base', default_value='http://127.0.0.1:8765'),
        DeclareLaunchArgument('bridge_key',
                              default_value='~/.config/robot-agent/guohua-bridge.key'),
        DeclareLaunchArgument('publish_compressed', default_value='false'),
        DeclareLaunchArgument('enable_hand', default_value='true'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_base', default_value='true'),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        DeclareLaunchArgument('lidar_namespace', default_value='x10'),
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
        RegisterEventHandler(OnProcessExit(target_action=hand_backend,
                                           on_exit=[hand_adapter])),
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
