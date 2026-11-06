"""打包 ROS-MQTT 桥接节点、启动文件和默认参数。"""

import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'cerberus_monitor'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装启动文件与参数文件，否则 ros2 launch 在 install 里找不到
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'paho-mqtt'],
    zip_safe=True,
    maintainer='HwHiAiUser',
    maintainer_email='you@example.com',
    description='Cerberus 远程监控桥：ROS 遥测上行 MQTT、云端命令下行 ROS',
    license='Apache2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 可执行文件名与节点名同为 monitor_node：ros2 run cerberus_monitor monitor_node
            'monitor_node = cerberus_monitor.monitor_node:main',
            # 业务逻辑与遥测搬运分开：remote_bridge 解释命令并调 ROS 接口
            'remote_bridge = cerberus_monitor.remote_bridge:main',
        ],
    },
)
