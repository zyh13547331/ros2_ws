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
        # 参数文件。/dev/ttyAMA2 的权限本来就是 root:dialout，不需要 udev 规则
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
            # 可执行文件名与节点名同为 chassis_driver：ros2 run cerberus_chassis chassis_driver
            'chassis_driver = cerberus_chassis.chassis_driver:main',
        ],
    },
)
