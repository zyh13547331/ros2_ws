from setuptools import find_packages
from setuptools import setup

setup(
    name='cerberus_msgs',
    version='0.0.0',
    packages=find_packages(
        include=('cerberus_msgs', 'cerberus_msgs.*')),
)
