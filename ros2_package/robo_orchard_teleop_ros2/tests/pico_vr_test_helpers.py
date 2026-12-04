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

import importlib
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch


class ControlMode:
    AUTO = "auto"
    TAKEOVER = "takeover"
    STOP = "stop"
    RESETTING = "resetting"


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class JointState:
    def __init__(self, *, name=(), position=()):
        self.header = SimpleNamespace(stamp=None)
        self.name = list(name)
        self.position = list(position)


class Node:
    def __init__(self, name, *, parameter_overrides=()):
        self.node_name = name
        self.parameters = {
            parameter.name: parameter.value
            for parameter in parameter_overrides
        }
        self.publishers = []
        self.subscriptions = []
        self.timers = []
        self.time_s = 0.0
        self.logger = Mock()

    def declare_parameter(self, name, value, descriptor=None):
        self.parameters.setdefault(name, value)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def create_publisher(self, message_type, topic, qos):
        messages = []
        publisher = SimpleNamespace(
            topic=topic, messages=messages, publish=messages.append
        )
        self.publishers.append(publisher)
        return publisher

    def create_subscription(self, message_type, topic, callback, qos):
        subscription = SimpleNamespace(topic=topic, callback=callback, qos=qos)
        self.subscriptions.append(subscription)
        return subscription

    def create_timer(self, period, callback):
        timer = SimpleNamespace(period=period, callback=callback)
        self.timers.append(timer)
        return timer

    def get_clock(self):
        return SimpleNamespace(
            now=lambda: SimpleNamespace(
                nanoseconds=int(self.time_s * 1e9),
                to_msg=lambda: SimpleNamespace(sec=int(self.time_s)),
            )
        )

    def get_logger(self):
        return self.logger


def load_node_module(component, robot="hexfellow"):
    """Load a chassis/lift Pico VR node with isolated ROS test doubles."""
    modules = {}
    for name, attributes in {
        "rclpy": {"ok": lambda: False, "shutdown": lambda: None},
        "rclpy.node": {
            "Node": Node,
            "ParameterDescriptor": SimpleNamespace,
        },
        "geometry_msgs": {},
        "geometry_msgs.msg": {"Twist": Twist},
        "sensor_msgs": {},
        "sensor_msgs.msg": {"JointState": JointState},
        "robo_orchard_pico_msg_ros2": {},
        "robo_orchard_pico_msg_ros2.msg": {"VRState": SimpleNamespace},
        "robo_orchard_teleop_msg_ros2": {},
        "robo_orchard_teleop_msg_ros2.msg": {"ControlMode": ControlMode},
    }.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        modules[name] = module
    package_root = str(Path(__file__).resolve().parents[1])
    module_name = f"robo_orchard_teleop_ros2.robot.{robot}.{component}.pico_vr"
    common_name = f"robo_orchard_teleop_ros2.robot.common.{component}.pico_vr"
    utils_name = "robo_orchard_teleop_ros2.robot.common.pico_utils"
    sys_path_added = False
    if package_root not in sys.path:
        sys.path.insert(0, package_root)
        sys_path_added = True
    try:
        with patch.dict(sys.modules, modules):
            sys.modules.pop(module_name, None)
            sys.modules.pop(common_name, None)
            sys.modules.pop(utils_name, None)
            module = importlib.import_module(module_name)
    finally:
        sys.modules.pop(module_name, None)
        sys.modules.pop(common_name, None)
        sys.modules.pop(utils_name, None)
        if sys_path_added:
            sys.path.remove(package_root)
    return module


def vr_state(**controller_values):
    controller = dict(status=1, axis_x=0.0, axis_y=0.0, axis_click=False)
    controller.update(controller_values)
    return SimpleNamespace(
        left_controller=SimpleNamespace(**controller),
        right_controller=SimpleNamespace(**controller),
    )
