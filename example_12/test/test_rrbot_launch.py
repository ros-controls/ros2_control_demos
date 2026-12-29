# Copyright (c) 2024 AIT - Austrian Institute of Technology GmbH
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Author: Christoph Froehlich

import os
import pytest
import time
import unittest
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest

import launch_testing.markers
import rclpy
from controller_manager import list_controllers
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from controller_manager.test_utils import (
    check_controllers_running,
    check_if_js_published,
    check_node_running,
)


# Executes the given launch file and checks if all nodes can be started
@pytest.mark.rostest
def generate_test_description():
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros2_control_demo_example_12"),
                "launch/rrbot.launch.py",
            )
        ),
        launch_arguments={"gui": "false"}.items(),
    )

    return LaunchDescription([launch_include, ReadyToTest()])


# This is our test fixture. Each method is a test case.
# These run alongside the processes specified in generate_test_description()
class TestFixture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_node")

    def tearDown(self):
        self.node.destroy_node()

    def test_node_start(self):
        check_node_running(self.node, "robot_state_publisher")

    def test_controller_running(self, proc_info):

        cnames = [
            "joint1_position_controller",
            "joint2_position_controller",
            "state_filter",
            "setpoint_characteristic",
            "joint_state_broadcaster",
        ]

        check_controllers_running(self.node, cnames)

        # Wait for controller_spawner to finish and verify successful exit.
        proc_info.assertWaitForShutdown(process="spawner", timeout=30)
        launch_testing.asserts.assertExitCodes(proc_info, process="spawner")

        # Re-check controllers after spawner has exited.
        check_controllers_running(self.node, cnames)

    def test_check_if_msgs_published(self):
        check_if_js_published("/joint_states", ["joint1", "joint2"])

    def test_joint_state_broadcaster_remapped_to_state_filter(self):
        check_controllers_running(self.node, ["state_filter", "joint_state_broadcaster"])
        controllers = list_controllers(self.node, "controller_manager", 5.0).controller
        jsb = next(c for c in controllers if c.name == "joint_state_broadcaster")
        # requested joint1/position and joint2/position, claimed the filtered interfaces
        self.assertEqual(
            sorted(jsb.required_state_interfaces),
            ["state_filter/joint1/position", "state_filter/joint2/position"],
        )

    def test_passthrough_controllers_remapped_to_setpoint_characteristic(self):
        cnames = [
            "setpoint_characteristic",
            "joint1_position_controller",
            "joint2_position_controller",
        ]
        check_controllers_running(self.node, cnames)
        controllers = list_controllers(self.node, "controller_manager", 5.0).controller
        for joint in ["joint1", "joint2"]:
            ctrl = next(c for c in controllers if c.name == f"{joint}_position_controller")
            self.assertEqual(
                ctrl.required_command_interfaces, [f"setpoint_characteristic/{joint}/position"]
            )


# This is our second test fixture. Each method is a test case.
# These run alongside the processes specified in generate_test_description()
class TestFixtureChained(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        # Command to run the launch file
        command = [
            "ros2",
            "launch",
            "ros2_control_demo_example_12",
            "launch_chained_controllers.launch.py",
        ]
        # Execute the command
        subprocess.run(command)

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_node")

    def tearDown(self):
        self.node.destroy_node()

    def test_node_start(self):
        check_node_running(self.node, "robot_state_publisher")

    def test_controller_running(self, proc_info):

        cnames = [
            "joint1_position_controller",
            "joint2_position_controller",
            "state_filter",
            "setpoint_characteristic",
            "joint_state_broadcaster",
            "position_controller",
            "forward_position_controller",
        ]

        check_controllers_running(self.node, cnames)

        # Wait for controller_spawner to finish and verify successful exit.
        proc_info.assertWaitForShutdown(process="spawner", timeout=30)
        launch_testing.asserts.assertExitCodes(proc_info, process="spawner")

        # Re-check controllers after spawner has exited.
        check_controllers_running(self.node, cnames)

    def test_check_if_msgs_published(self):
        check_if_js_published("/joint_states", ["joint1", "joint2"])

    def test_setpoint_characteristic_applied(self):
        positions = {}

        def on_joint_states(msg):
            positions.update(zip(msg.name, msg.position))

        self.node.create_subscription(JointState, "/joint_states", on_joint_states, 10)
        pub = self.node.create_publisher(
            Float64MultiArray, "/forward_position_controller/commands", 10
        )
        end_time = time.time() + 20.0
        while time.time() < end_time and abs(positions.get("joint1", 0.0)) < 0.05:
            # characteristic maps 0.5 -> 0.4125 and 0.1 (inside the deadband) -> 0.0
            pub.publish(Float64MultiArray(data=[0.5, 0.1]))
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreater(positions.get("joint1", 0.0), 0.05, "joint1 did not move")
        # without the characteristic, joint2 would move like joint1 towards 0.1
        self.assertAlmostEqual(positions["joint2"], 0.0, delta=1e-3)


@launch_testing.post_shutdown_test()
# These tests are run after the processes in generate_test_description() have shutdown.
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check if the processes exited normally."""
        launch_testing.asserts.assertExitCodes(proc_info)
