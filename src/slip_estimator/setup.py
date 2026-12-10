from glob import glob
import os
from setuptools import find_packages, setup

package_name = "slip_estimator"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "models"), glob("models/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TBSJJT",
    maintainer_email="2799572363@qq.com",
    description="50 Hz ONNX Runtime online slip estimator for RK3588.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "slip_estimator_node = slip_estimator.slip_estimator_node:main",
        ],
    },
)
