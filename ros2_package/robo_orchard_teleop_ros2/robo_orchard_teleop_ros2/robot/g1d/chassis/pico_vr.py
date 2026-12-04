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

import rclpy

from robo_orchard_teleop_ros2.robot.common.chassis.pico_vr import (
    ChassisPicoVRTeleOpNode,
)


class G1dChassisPicoVRTeleOpNode(ChassisPicoVRTeleOpNode):
    """Unitree G1-D Pico VR differential-drive chassis velocity teleop node."""

    DEFAULT_NODE_NAME = "g1d_chassis_pico_vr_teleop"
    ROBOT_LABEL = "G1-D"
    DEFAULT_CMD_VEL_TOPIC = "/g1d_teleop/cmd_vel"


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = G1dChassisPicoVRTeleOpNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
