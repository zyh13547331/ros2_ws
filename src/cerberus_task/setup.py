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
            # （尚未移植 C++，仍是唯一实现）
            'mode_manager = cerberus_task.mode_manager:main',
            # 模式 1「跟随人」已移植为 cerberus_follow_cpp/follow_person。
            # Python 实现归档在 _archive/python_impl/cerberus_task/，
            # 不再注册成可执行文件，避免和 C++ 版抢同一批话题。
        ],
    },
)
