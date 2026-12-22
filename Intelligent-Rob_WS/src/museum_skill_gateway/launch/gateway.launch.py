from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_catalog = PathJoinSubstitution([
        FindPackageShare('museum_skill_gateway'),
        'config',
        'mock_places.yaml',
    ])
    gateway_parameters = PathJoinSubstitution([
        FindPackageShare('museum_skill_gateway'),
        'config',
        'gateway.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'catalog_path',
            default_value=default_catalog,
            description='YAML place catalog for the selected map',
        ),
        DeclareLaunchArgument(
            'backend',
            default_value='mock',
            description='Gateway backend. This package version supports mock.',
        ),
        DeclareLaunchArgument(
            'controller_id',
            default_value='operator',
            description='Controller identity used for request deduplication',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the ROS simulation clock for message timestamps',
        ),
        DeclareLaunchArgument(
            'use_security',
            default_value='true',
            description='Enforce the packaged DDS Security policy for the gateway',
        ),
        DeclareLaunchArgument(
            'security_keystore',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'), '.ros', 'museum_skill_keystore',
            ]),
            description='SROS2 keystore containing the gateway enclave artifacts',
        ),
        DeclareLaunchArgument(
            'mock_navigation_duration_s',
            default_value='2.0',
            description='Mock navigation duration in seconds',
        ),
        SetEnvironmentVariable(
            'ROS_SECURITY_ENABLE',
            'true',
            condition=IfCondition(LaunchConfiguration('use_security')),
        ),
        SetEnvironmentVariable(
            'ROS_SECURITY_ENABLE',
            'false',
            condition=UnlessCondition(LaunchConfiguration('use_security')),
        ),
        SetEnvironmentVariable(
            'ROS_SECURITY_STRATEGY',
            'Enforce',
            condition=IfCondition(LaunchConfiguration('use_security')),
        ),
        SetEnvironmentVariable(
            'ROS_SECURITY_KEYSTORE',
            LaunchConfiguration('security_keystore'),
            condition=IfCondition(LaunchConfiguration('use_security')),
        ),
        SetEnvironmentVariable(
            'ROS_SECURITY_ENCLAVE_OVERRIDE',
            '/museum_skill_gateway',
            condition=IfCondition(LaunchConfiguration('use_security')),
        ),
        DeclareLaunchArgument(
            'mock_speech_duration_s',
            default_value='2.0',
            description='Mock speech playback duration in seconds',
        ),
        Node(
            package='museum_skill_gateway',
            executable='museum_skill_gateway_node',
            name='museum_skill_gateway',
            output='screen',
            parameters=[
                gateway_parameters,
                {
                    'catalog_path': LaunchConfiguration('catalog_path'),
                    'backend': LaunchConfiguration('backend'),
                    'controller_id': LaunchConfiguration('controller_id'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'mock_navigation_duration_s': LaunchConfiguration(
                        'mock_navigation_duration_s'
                    ),
                    'mock_speech_duration_s': LaunchConfiguration('mock_speech_duration_s'),
                },
            ],
        ),
    ])
