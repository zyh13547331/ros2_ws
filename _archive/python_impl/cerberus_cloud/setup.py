from setuptools import find_packages, setup

package_name = "cerberus_cloud"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/media",
         ["media/offline.wav"]),
    ],
    install_requires=["setuptools", "requests"],
    zip_safe=True,
    maintainer="root",
    maintainer_email="root@todo.todo",
    description="Voice consult gateway to the cloud product API.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "cloud_gateway_node = cerberus_cloud.cloud_gateway_node:main",
        ],
    },
)
