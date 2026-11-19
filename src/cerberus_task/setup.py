"""多功能任务层：模式仲裁器 + 各工作模式节点。"""

import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'cerberus_task'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='HwHiAiUser',
    maintainer_email='you@example.com',
    description='多功能任务层：模式仲裁器 + 各工作模式节点',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 模式仲裁器：唯一允许写底盘速度的地方
            'mode_manager = cerberus_task.mode_manager:main',
            # 模式 1：跟随人搬货小车
            'follow_person = cerberus_task.follow_person:main',
            # 模式 2：巡检/航点调度（按路线文件依次下发 Nav2 目标）
            'patrol_executor = cerberus_task.waypoint_executor:main',
        ],
    },
)
