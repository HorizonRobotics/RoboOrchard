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

from robo_orchard_revo2_ros2.driver import (
    FakeRevo2Client,
    Revo2Client,
    Revo2ClientConfig,
    Revo2DeviceInfo,
    Revo2MotorStatus,
    StarkRevo2Client,
)
from robo_orchard_revo2_ros2.kinematics import (
    REVO2_DOF,
    REVO2_JOINT_LIMITS_RAD,
    REVO2_MAX_VELOCITIES_RAD_S,
    default_joint_names,
    efforts_from_normalized,
    normalized_to_radians,
    order_command_positions,
    radians_to_normalized,
    velocities_from_normalized,
)

__all__ = [
    "REVO2_DOF",
    "REVO2_JOINT_LIMITS_RAD",
    "REVO2_MAX_VELOCITIES_RAD_S",
    "FakeRevo2Client",
    "Revo2Client",
    "Revo2ClientConfig",
    "Revo2DeviceInfo",
    "Revo2DriverNode",
    "Revo2MotorStatus",
    "StarkRevo2Client",
    "default_joint_names",
    "efforts_from_normalized",
    "normalized_to_radians",
    "order_command_positions",
    "radians_to_normalized",
    "velocities_from_normalized",
]


def __getattr__(name: str):
    if name == "Revo2DriverNode":
        from robo_orchard_revo2_ros2.node import Revo2DriverNode

        return Revo2DriverNode
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
