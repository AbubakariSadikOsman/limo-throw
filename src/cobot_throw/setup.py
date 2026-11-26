from glob import glob

from setuptools import find_packages, setup

package_name = "cobot_throw"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="Sadik",
    maintainer_email="you@example.com",
    description="myCobot 280 kinematics, dynamics and throwing",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "driver_node = cobot_throw.driver_node:main",
            "throw_node = cobot_throw.throw_node:main",
            "vision_node = cobot_throw.vision_node:main",
        ],
    },
)
