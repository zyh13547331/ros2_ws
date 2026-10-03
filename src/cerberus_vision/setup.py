from setuptools import find_packages, setup

package_name = 'cerberus_vision'

# 配置 Python 包安装内容：除模块本身外，也将 ROS 资源索引、
# package.xml、launch、参数配置及 OM 模型安装到对应 share 目录。
setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/vision.launch.py']),
        ('share/' + package_name + '/config', ['config/vision_params.yaml']),
        ('share/' + package_name + '/models', ['models/yolov8n.om']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='orangepi',
    maintainer_email='orangepi@todo.todo',
    description='Cerberus vision node',
    license='TODO',
    tests_require=['pytest'],
    # 注册命令行入口，使安装后可通过 ros2 run cerberus_vision vision_node 启动。
    entry_points={
        'console_scripts': [
            'vision_node = cerberus_vision.vision_node:main',
        ],
    },
)
