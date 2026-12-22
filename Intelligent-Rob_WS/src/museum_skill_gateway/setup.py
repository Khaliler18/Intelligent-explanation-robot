from setuptools import find_packages, setup

package_name = 'museum_skill_gateway'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/gateway.yaml',
            'config/mock_places.yaml',
        ]),
        ('share/' + package_name + '/launch', ['launch/gateway.launch.py']),
        ('share/' + package_name + '/security', [
            'security/README.md',
            'security/permissions.xml',
            'security/check_operator_parameter_denial.py',
        ]),
    ],
    install_requires=['setuptools', 'PyYAML'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Museum Robotics Maintainer',
    maintainer_email='maintainer@example.com',
    description='ROS 2 gateway between clients and museum robot skill backends.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'museum_skill_gateway_node = museum_skill_gateway.gateway_node:main',
            'museum_skill_cli = museum_skill_gateway.cli:main',
        ],
    },
)
