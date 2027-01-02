# Copyright 2026 ros2_control Development Team
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import rclpy

from ros2_control_demo_test_utils.test_forward_command import ForwardCommand


class TestForwardCommandModule(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_parameter_defaults(self):
        node = ForwardCommand()
        try:
            self.assertEqual(node.controller_name, "forward_position_controller")
            self.assertEqual(node.joints, ["joint1", "joint2"])
            self.assertEqual(node.publish_topic, "/forward_position_controller/commands")
            self.assertEqual(node.command_value, 0.5)
            self.assertEqual(node.position_tolerance, 0.01)
        finally:
            node.destroy_node()


class TestForwardCommandTiming(unittest.TestCase):

    def run_command(self, subscriber_ready_at, move=True):
        # Each simulated tick represents 100 ms.
        tick = 0
        published_at = None

        node = Mock()
        node.joints = ["joint1", "joint2"]
        node.initial_position = 0.0
        node.command_value = 0.5
        node.position_tolerance = 0.01
        node.min_movement = 0.1

        node.joint_state_msg = SimpleNamespace(
            name=node.joints,
            position=[0.0, 0.0],
        )

        node.get_clock().now.side_effect = lambda: SimpleNamespace(nanoseconds=tick * 100_000_000)

        node.publisher_.get_subscription_count.side_effect = lambda: int(
            tick >= subscriber_ready_at
        )

        def publish(command):
            nonlocal published_at
            published_at = tick

        node.publisher_.publish.side_effect = publish

        def spin_once(*args, **kwargs):
            nonlocal tick
            tick += 1

            if tick > 500:
                raise AssertionError("Unexpected unbounded wait")

            # Use RRBot's nominal threshold-crossing delay (23 updates at 10 Hz).
            # It exceeds the old 1.5 s movement budget in the late-subscriber case.
            if move and published_at is not None and tick - published_at >= 23:
                node.joint_state_msg.position = [0.2, 0.2]

        with patch(
            "ros2_control_demo_test_utils.test_forward_command.rclpy.spin_once",
            side_effect=spin_once,
        ):
            result = ForwardCommand.run(node)

        return result, node

    def test_immediate_subscriber(self):
        result, node = self.run_command(0)

        self.assertEqual(result, 0)
        node.publisher_.publish.assert_called_once()

    def test_late_subscriber_has_full_movement_timeout(self):
        result, node = self.run_command(135)

        self.assertEqual(result, 0)
        node.publisher_.publish.assert_called_once()

    def test_subscriber_timeout_does_not_publish(self):
        result, node = self.run_command(160)

        self.assertEqual(result, 1)
        node.publisher_.publish.assert_not_called()
        node.get_logger().error.assert_called_once_with("Timeout waiting for command subscriber")

    def test_no_movement_still_fails(self):
        result, node = self.run_command(0, move=False)

        self.assertEqual(result, 1)
        node.publisher_.publish.assert_called_once()
