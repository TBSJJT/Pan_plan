from glob import glob
import os
from setuptools import find_packages, setup

package_name = "asmc_controller"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TBSJJT",
    maintainer_email="2799572363@qq.com",
    description="50 Hz Backstepping + Velocity-Level ASMC controller for RK3588.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "asmc_controller_node = asmc_controller.asmc_controller_node:main",
        ],
    },
)
