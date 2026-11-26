"""打包底盘 ROS 节点、启动文件和运行参数。"""

import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'cerberus_chassis'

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
        # 参数文件。X5 底盘串口使用 /dev/ttyS1，可用 udev 映射为语义化设备名。
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='HwHiAiUser',
    maintainer_email='you@example.com',
    description='ROS 2 driver for the Cerberus tracked chassis',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # chassis_driver 已完全由 cerberus_chassis_cpp 接管，
            # Python 实现归档在 _archive/python_impl/cerberus_chassis/，
            # 不再注册可执行文件 —— 否则 ros2 run 一下就起个 Python 版，
            # 和 C++ 版抢同一个串口 /dev/cerberus_chassis。
            # 回退办法见 _archive/python_impl/README.md。
        ],
    },
)
