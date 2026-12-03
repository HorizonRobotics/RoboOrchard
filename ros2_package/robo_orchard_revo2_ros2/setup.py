# Project RoboOrchard
#
# Copyright (c) 2024-2026 Horizon Robotics. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#       http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
# implied. See the License for the specific language governing
# permissions and limitations under the License.

import os
from glob import glob

from setuptools import find_packages, setup

PACKAGE_NAME = "robo_orchard_revo2_ros2"

data_files = [
    (
        "share/ament_index/resource_index/packages",
        [f"resource/{PACKAGE_NAME}"],
    ),
    (f"share/{PACKAGE_NAME}", ["package.xml"]),
]
if os.path.isfile("README.md"):
    data_files[1][1].append("README.md")
config_files = sorted(glob(os.path.join("config", "*.yaml")))
if config_files:
    data_files.append(
        (os.path.join("share", PACKAGE_NAME, "config"), config_files)
    )
launch_files = sorted(glob(os.path.join("launch", "*.launch.py")))
if launch_files:
    data_files.append(
        (os.path.join("share", PACKAGE_NAME, "launch"), launch_files)
    )

setup(
    name=PACKAGE_NAME,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=data_files,
    install_requires=[
        "bc-stark-sdk==2.0.9",
        "setuptools",
    ],
    zip_safe=False,
    maintainer="Yiwei Jin",
    maintainer_email="yiwei.jin@horizon.auto",
    description="Standalone BrainCo Revo2 dexterous hand ROS 2 driver.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "revo2_driver_node = robo_orchard_revo2_ros2.node:main",
        ],
    },
)
