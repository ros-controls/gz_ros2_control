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

# Regression test: the internal node that ros2_control creates for every hardware
# component must live in the namespace of the gz_ros2_control plugin.
# Previously the namespace was not forwarded to the hardware components, so with
# <namespace>r1</namespace> the node of <ros2_control name="GazeboSimSystem">
# showed up as /gazebosimsystem instead of /r1/gazebosimsystem.

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager_testing.test_utils import check_controllers_running
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from launch_testing.util import KeepAliveProc
import psutil
import pytest
import rclpy

NAMESPACE = '/r1'
# node name of <ros2_control name="GazeboSimSystem"> in test_diff_drive.xacro.urdf
HARDWARE_NODE_NAME = 'gazebosimsystem'


# This function specifies the processes to be run for our test
@pytest.mark.rostest
def generate_test_description():
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gz_ros2_control_demos'),
                'launch', 'diff_drive_example_namespaced.launch.py',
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

    def _wait_for_node(self, name, namespace, timeout=10.0):
        end_time = time.time() + timeout
        while time.time() < end_time:
            if (name, namespace) in self.node.get_node_names_and_namespaces():
                return True
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return False

    def test_hardware_node_in_namespace(self):
        # the controllers are active only after the hardware components are loaded
        check_controllers_running(
            self.node,
            ['joint_state_broadcaster', 'diff_drive_base_controller'],
            namespace=NAMESPACE,
            timeout=30.0,
        )

        self.assertTrue(
            self._wait_for_node(HARDWARE_NODE_NAME, NAMESPACE),
            f'hardware component node {NAMESPACE}/{HARDWARE_NODE_NAME} not found, '
            f'nodes in the graph: {self.node.get_node_names_and_namespaces()}',
        )
        self.assertNotIn(
            (HARDWARE_NODE_NAME, '/'),
            self.node.get_node_names_and_namespaces(),
            f'hardware component node /{HARDWARE_NODE_NAME} is in the root namespace '
            f'instead of {NAMESPACE}',
        )
