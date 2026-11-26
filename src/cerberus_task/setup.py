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
            # 全部 Python 入口已摘除，本包现在只承载 launch 与参数文件：
            #   mode_manager    -> cerberus_task_cpp/mode_manager
            #   follow_person   -> cerberus_follow_cpp/follow_person
            # Python 实现归档在 _archive/python_impl/cerberus_task/。
            # 保留空列表：删掉 entry_points 会让 setuptools 报警告，
            # 而 setup.py 本身还要给 ament_python 提供包元数据。
        ],
    },
)
