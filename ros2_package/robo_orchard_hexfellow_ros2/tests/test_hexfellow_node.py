# Project RoboOrchard
#
# Copyright (c) 2026 Horizon Robotics. All Rights Reserved.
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
from types import ModuleType, SimpleNamespace

import pytest


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


@pytest.fixture
def ros(monkeypatch):
    """Exercise the HexFellow compatibility node without ROS or hardware."""

    class FakeNode:
        def __init__(self, name):
            self.node_name = name
            self.parameters = {}
            self.messages = []
            self.destroyed = False

        def declare_parameter(self, name, default):
            self.parameters[name] = default

        def get_parameter(self, name):
            return SimpleNamespace(value=self.parameters[name])

        def create_publisher(self, kind, topic, qos):
            self.output_topic = topic
            return SimpleNamespace(publish=self.messages.append)

        def create_subscription(self, kind, topic, callback, qos):
            pass

        def create_timer(self, period, callback):
            self.timer = callback

        def get_logger(self):
            return SimpleNamespace(warning=lambda text: None)

        def destroy_node(self):
            self.destroyed = True

    modules = {
        "rclpy": {
            "init": lambda **kw: None,
            "ok": lambda: True,
            "shutdown": lambda: None,
            "spin": lambda node: None,
        },
        "rclpy.node": {"Node": FakeNode},
        "rclpy.qos": {"qos_profile_sensor_data": object()},
        "rclpy.signals": {"SignalHandlerOptions": SimpleNamespace(NO=0)},
        "geometry_msgs.msg": {"Twist": Twist},
        "nav_msgs.msg": {"Odometry": object, "Path": object},
        "robo_orchard_deploy_msg_ros2.msg": {
            "InferenceStatus": SimpleNamespace(ENABLED="enabled"),
        },
        "robo_orchard_teleop_msg_ros2.msg": {
            "ControlMode": SimpleNamespace(AUTO="auto"),
        },
    }
    for name, attributes in modules.items():
        module = ModuleType(name)
        vars(module).update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    for mod_name in (
        "robo_orchard_chassis_ros2.node",
        "robo_orchard_hexfellow_ros2.node",
    ):
        monkeypatch.delitem(sys.modules, mod_name, raising=False)
    chassis_node = importlib.import_module("robo_orchard_chassis_ros2.node")
    hexfellow_node = importlib.import_module(
        "robo_orchard_hexfellow_ros2.node"
    )
    yield chassis_node, hexfellow_node
    for mod_name in (
        "robo_orchard_hexfellow_ros2.node",
        "robo_orchard_chassis_ros2.node",
    ):
        sys.modules.pop(mod_name, None)


def test_hexfellow_node_subclasses_generic_tracker_and_preserves_name(ros):
    chassis_node, hexfellow_node = ros
    assert issubclass(
        hexfellow_node.HexFellowTrackerNode, chassis_node.ChassisTrackerNode
    )
    assert hexfellow_node.planar_pose is chassis_node.planar_pose
    assert hexfellow_node.stamp_ns is chassis_node.stamp_ns

    node = hexfellow_node.HexFellowTrackerNode()
    assert node.node_name == "hexfellow_tracker"
    assert node.output_topic == "/chassis/cmd_vel"


def test_hexfellow_main_delegates_clean_stop_lifecycle(ros, monkeypatch):
    _, hexfellow_node = ros
    node = hexfellow_node.HexFellowTrackerNode()
    monkeypatch.setattr(hexfellow_node, "HexFellowTrackerNode", lambda: node)
    hexfellow_node.main()
    assert node.destroyed
    assert len(node.messages) == 1
    assert (node.messages[0].linear.x, node.messages[0].angular.z) == (
        0.0,
        0.0,
    )
