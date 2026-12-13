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
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest

import launch_testing.markers
import rclpy
from controller_manager_testing.test_utils import (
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
                get_package_share_directory("ros2_control_demo_example_15"),
                "launch/multi_controller_manager_example_two_rrbots.launch.py",
            )
        ),
        launch_arguments={"start_rviz_multi": "false"}.items(),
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
            "forward_position_controller",
            "joint_state_broadcaster",
        ]
        check_controllers_running(self.node, cnames, "/rrbot_1", "active")
        check_controllers_running(self.node, cnames, "/rrbot_2", "active")

        cnames = [
            "position_trajectory_controller",
        ]
        check_controllers_running(self.node, cnames, "/rrbot_1", "inactive")
        check_controllers_running(self.node, cnames, "/rrbot_2", "inactive")

        # Wait for controller_spawner to finish and verify successful exit.
        proc_info.assertWaitForShutdown(
            process="spawner", cmd_args="__node:=controller_spawner_rrbot_1", timeout=30
        )
        launch_testing.asserts.assertExitCodes(
            proc_info, process="spawner", cmd_args="__node:=controller_spawner_rrbot_1"
        )
        proc_info.assertWaitForShutdown(
            process="spawner",
            cmd_args=["position_trajectory_controller", "__ns:=/rrbot_1"],
            timeout=30,
        )
        launch_testing.asserts.assertExitCodes(
            proc_info,
            process="spawner",
            cmd_args=["position_trajectory_controller", "__ns:=/rrbot_1"],
        )

        proc_info.assertWaitForShutdown(
            process="spawner", cmd_args="__node:=controller_spawner_rrbot_2", timeout=30
        )
        launch_testing.asserts.assertExitCodes(
            proc_info, process="spawner", cmd_args="__node:=controller_spawner_rrbot_2"
        )
        proc_info.assertWaitForShutdown(
            process="spawner",
            cmd_args=["position_trajectory_controller", "__ns:=/rrbot_2"],
            timeout=30,
        )
        launch_testing.asserts.assertExitCodes(
            proc_info,
            process="spawner",
            cmd_args=["position_trajectory_controller", "__ns:=/rrbot_2"],
        )

        # Re-check controllers after spawner has exited.
        check_controllers_running(self.node, cnames, "/rrbot_1", "inactive")
        check_controllers_running(self.node, cnames, "/rrbot_2", "inactive")

    def test_check_if_msgs_published(self):
        check_if_js_published("/rrbot_1/joint_states", ["rrbot_1_joint1", "rrbot_1_joint2"])
        check_if_js_published("/rrbot_2/joint_states", ["rrbot_2_joint1", "rrbot_2_joint2"])


@launch_testing.post_shutdown_test()
# These tests are run after the processes in generate_test_description() have shutdown.
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check if the processes exited normally."""
        launch_testing.asserts.assertExitCodes(proc_info)
