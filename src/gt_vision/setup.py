from glob import glob
import os
from setuptools import find_packages, setup

package_name = "gt_vision"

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
    description="PC-side overhead AprilTag ground-truth velocity estimator.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mjpg_mono = gt_vision.mjpg_mono:main",
            "gt_velocity_node = gt_vision.gt_velocity_node:main",
            "calibrate_checkerboard = gt_vision.calibrate_checkerboard:main",
        ],
    },
)
