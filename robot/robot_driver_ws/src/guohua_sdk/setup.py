import glob

from setuptools import find_packages, setup

package_name = 'guohua_sdk'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/guohua_sdk.launch.py',
            'launch/lidar.launch.py',
            'launch/base.launch.py',
        ]),
        # 说明文档随包安装，install 后可在 share/guohua_sdk/ 下查阅，
        # 不必回到源码树（此前只有源码树里能看到）
        ('share/' + package_name + '/docs', [
            'README_BASE.md',
            'examples/README.md',
        ]),
        # 示例脚本随包安装，此前只能在源码树里运行
        ('share/' + package_name + '/examples', glob.glob('examples/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='guohua adapter',
    maintainer_email='dev@example.com',
    description='国华机器人 ROS2 SDK 节点',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'arm_node = guohua_sdk.arm_node:main',
        'hand_node = guohua_sdk.hand_node:main',
        'base_node = guohua_sdk.base_node:main',
        'camera_node = guohua_sdk.camera_node:main',
        'kinematics_node = guohua_sdk.kinematics_node:main',
        'lidar_subscriber = guohua_sdk.lidar_subscriber:main',
        'can_preflight = guohua_sdk.can_preflight:main',
    ]},
)
