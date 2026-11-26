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
            # monitor_node / remote_bridge 已移植为 cerberus_monitor_cpp
            # （monitor_impl:=cpp）。Python 实现归档在
            # _archive/python_impl/cerberus_monitor/。
            # 网页控制台三件套仍在用：panel（systemd 直接跑）、cam_server
            # （MJPEG 服务）。ros_probe 已由 cerberus_probe_cpp 接管，
            # 入口一并摘掉。
            'panel = cerberus_monitor.panel:main',
            'cam_server = cerberus_monitor.cam_server:main',
        ],
    },
)
