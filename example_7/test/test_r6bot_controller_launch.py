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
import psutil
import subprocess
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest

import launch_testing.markers
from controller_manager_testing.test_utils import (
    check_controllers_running,
    check_if_js_published,
    check_node_running,
)
from controller_manager_msgs.srv import ListControllers
import rclpy


# Executes the given launch file and checks if all nodes can be started
@pytest.mark.rostest
def generate_test_description():
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros2_control_demo_example_7"),
                "launch/r6bot_controller.launch.py",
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

    def test_check_if_msgs_published(self):
        check_if_js_published(
            "/joint_states", ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
        )

    def test_claimed_interfaces(self):
        # joints and command_interfaces come from the controller's parameters
        check_controllers_running(self.node, ["r6bot_controller"])
        client = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        assert client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        controller = next(c for c in future.result().controller if c.name == "r6bot_controller")
        expected = [f"joint_{i}/{itf}" for i in range(1, 7) for itf in ("position", "velocity")]
        assert sorted(controller.claimed_interfaces) == sorted(expected)

    def test_check_if_trajectory_processed(self, proc_info, proc_output):

        cnames = ["r6bot_controller", "joint_state_broadcaster"]

        check_controllers_running(self.node, cnames)

        # Wait for controller_spawner to finish and verify successful exit.
        proc_info.assertWaitForShutdown(process="spawner", timeout=30)
        launch_testing.asserts.assertExitCodes(proc_info, process="spawner")

        # Re-check controllers after spawner has exited.
        check_controllers_running(self.node, cnames)

        topic = "/r6bot_controller/joint_trajectory"

        command = [
            "ros2",
            "launch",
            "ros2_control_demo_example_7",
            "send_trajectory.launch.py",
        ]
        subprocess.Popen(command)  # the process won't finish
        # poll instead of a fixed sleep: the launch can take several seconds on slow CI runners
        start = time.time()
        pubs = self.node.get_publishers_info_by_topic(topic)
        while not pubs and time.time() - start < 10.0:
            time.sleep(0.1)
            pubs = self.node.get_publishers_info_by_topic(topic)
        assert len(pubs) > 0, f"No publisher for topic '{topic}' not found!"

        # message will be published only once, so WaitForTopics is not suitable here.
        # let's just check if the controller received and processed the message
        proc_output.assertWaitFor("Trajectory execution complete", timeout=10, stream="stderr")

        for proc in psutil.process_iter():
            if "send_trajectory" in proc.name():
                proc.kill()
                print(f"Process {proc.name()} killed")


@launch_testing.post_shutdown_test()
# These tests are run after the processes in generate_test_description() have shutdown.
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check if the processes exited normally."""
        launch_testing.asserts.assertExitCodes(proc_info)
