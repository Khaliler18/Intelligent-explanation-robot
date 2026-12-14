"""Start the existing M10P backend and the SDK's read-only subscriber.

ROS_DOMAIN_ID
-------------
后端是 systemd 用户单元 ``guohua-lidar.service``，它自带 ROS_DOMAIN_ID=99。
订阅节点必须处在同一个 domain 才能看到数据，所以这里默认也是 99。

注意：**主 launch（guohua_sdk.launch.py）不设置 domain**，走的是环境里的默认值。
如果两者不一致，雷达与其它节点会互相看不见，且不会有任何报错 ——
这是隐性耦合。需要统一时，把 ``lidar_domain_id`` 显式传成与主 launch 相同的值，
或者在环境里统一设置 ROS_DOMAIN_ID。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend = ExecuteProcess(
        cmd=['systemctl', '--user', 'start', 'guohua-lidar.service'],
        output='screen')
    subscriber = Node(
        package='guohua_sdk', executable='lidar_subscriber',
        name='guohua_lidar_subscriber', output='screen',
        additional_env={'ROS_DOMAIN_ID': LaunchConfiguration('lidar_domain_id')},
        arguments=['--namespace', LaunchConfiguration('lidar_namespace')])

    def on_backend_ready(event, context):
        if event.returncode == 0:
            return [subscriber]
        return [LogInfo(msg='ERROR: Unable to start guohua-lidar.service'),
                EmitEvent(event=Shutdown(reason='LiDAR backend failed to start'))]

    return LaunchDescription([
        DeclareLaunchArgument('lidar_namespace', default_value='x10'),
        # 必须与 guohua-lidar.service 的 ROS_DOMAIN_ID 一致，否则收不到数据且不报错
        DeclareLaunchArgument(
            'lidar_domain_id', default_value='99',
            description='ROS_DOMAIN_ID for the lidar subscriber; must match guohua-lidar.service'),
        RegisterEventHandler(OnProcessExit(target_action=backend,
                                          on_exit=on_backend_ready)),
        backend,
    ])
