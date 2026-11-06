"""安装 Nav2 启动封装及其参数配置。"""

from setuptools import find_packages, setup

package_name = 'cerberus_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/navigation.launch.py',
            'launch/ekf.launch.py',
        ]),
        ('share/' + package_name + '/config', [
            'config/nav2_params.yaml',
            'config/nav2_params_rolling.yaml',
            'config/ekf_params.yaml',
        ]),
        ('share/' + package_name + '/behavior_trees', [
            'behavior_trees/cerberus_navigate_to_pose.xml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='HwHiAiUser',
    maintainer_email='you@example.com',
    description='Navigation and state-estimation configuration for Cerberus',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
)
