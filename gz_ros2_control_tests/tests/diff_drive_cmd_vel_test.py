#!/usr/bin/env python3
# Copyright 2026 ros2_control Maintainers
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

# Regression test: the diff drive demo has to remap the command topic of
# diff_drive_base_controller to /cmd_vel, which is the topic used by the docs
# and by the example_mobile_robots node.

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager.test_utils import check_controllers_running
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from launch_testing.util import KeepAliveProc
import psutil
import pytest
import rclpy

CONTROLLER_NAME = 'diff_drive_base_controller'


# This function specifies the processes to be run for our test
@pytest.mark.rostest
def generate_test_description():
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gz_ros2_control_demos'),
                'launch', 'diff_drive_example.launch.py',
            )
        ),
        launch_arguments={'gz_args': '--headless-rendering -s'}.items(),
    )

    return LaunchDescription([launch_include, KeepAliveProc(), ReadyToTest()])


class TestFixture(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        for proc in psutil.process_iter():
            # check whether the process name matches
            if proc.name() == 'ruby' or 'gz sim' in proc.name():
                # up to version 9 of gz-sim
                proc.kill()
            if 'gz-sim' in proc.name():
                # from version 10 of gz-sim
                proc.kill()
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_node')

    def tearDown(self):
        self.node.destroy_node()

    def _subscriber_nodes(self, topic, timeout=10.0):
        """Return the names of the nodes subscribed to topic, waiting for the controller."""
        end_time = time.time() + timeout
        names = []
        while time.time() < end_time:
            names = [
                info.node_name for info in self.node.get_subscriptions_info_by_topic(topic)
            ]
            if CONTROLLER_NAME in names:
                break
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return names

    def test_controller_subscribes_to_cmd_vel(self):
        check_controllers_running(
            self.node, ['joint_state_broadcaster', CONTROLLER_NAME], timeout=30.0
        )

        self.assertIn(
            CONTROLLER_NAME,
            self._subscriber_nodes('/cmd_vel'),
            f'{CONTROLLER_NAME} does not subscribe to /cmd_vel, it listens on '
            f'/{CONTROLLER_NAME}/cmd_vel: '
            f'{self.node.count_subscribers(f"/{CONTROLLER_NAME}/cmd_vel")} subscription(s)',
        )
