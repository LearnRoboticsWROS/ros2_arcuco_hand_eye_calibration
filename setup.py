import os
from glob import glob
from setuptools import find_packages, setup

package_name = "ros2_aruco_hand_eye_calibration"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "tools"),
            glob("tools/*.py")),
        (os.path.join("share", package_name, "docs"),
            glob("docs/*.md")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Learn Robotics with ROS",
    maintainer_email="ros.master.ai@gmail.com",
    description="Robot-agnostic ArUco hand-eye camera calibration for ROS 2.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "aruco_calibration_node = ros2_aruco_handeye.aruco_calibration_node:main",
        ],
    },
)
