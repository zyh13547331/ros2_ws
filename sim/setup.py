#!/usr/bin/env python3

from setuptools import setup

package_name = 'cerberus_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, package_name + '.scripts'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/robot.launch.py',
            'launch/sim.launch.py',
            'launch/full.launch.py',
        ]),
        ('share/' + package_name + '/world', [
            'world/cerberus_sim_apartment.world',
            'world/cerberus_sim_room.world',
        ]),
        ('share/' + package_name + '/urdf', [
            'urdf/cerberus_sim.xacro',
            'urdf/cerberus_sim_plugins.xacro',
            'urdf/cerberus_sim_appearance.xacro',
        ]),
        ('share/' + package_name + '/config', [
            'config/mock_cloud_rules.yaml',
            'config/firmware.yaml',
        ]),
        ('share/' + package_name + '/models/person_sim', [
            'models/person_sim/model.sdf',
        ]),
        ('share/' + package_name + '/models/person_ghost', [
            'models/person_ghost/model.sdf',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='HwHiAiUser',
    maintainer_email='you@example.com',
    description='Cerberus Gazebo simulation harness (x86 dev machine, labs only).',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'odom_tf = cerberus_sim.scripts.odom_tf:main',
            'sim_camera_bridge = cerberus_sim.scripts.sim_camera_bridge:main',
            'sim_target_driver = cerberus_sim.scripts.sim_target_driver:main',
            'sim_detector = cerberus_sim.scripts.sim_detector:main',
            'mock_cloud_server = cerberus_sim.scripts.mock_cloud_server:main',
            'sim_voice_text = cerberus_sim.scripts.sim_voice_text:main',
            'mini_mqtt_broker = cerberus_sim.scripts.mini_mqtt_broker:main',
            'sim_chassis_firmware = cerberus_sim.scripts.sim_chassis_firmware:main',
        ],
    },
)
