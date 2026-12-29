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

# Regression test: Gazebo has to exit cleanly with the plugin loaded.
# If the plugin does not shut down the ROS context that it created, this happens after the
# logging library was destroyed. The freed memory is overwritten here, so that it always crashes.

import os
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager.test_utils import check_controllers_running
from gz_ros2_control_tests.gazebo import stop_gazebo
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
from launch_testing.actions import ReadyToTest
from launch_testing.util import KeepAliveProc
import pytest
import rclpy


@pytest.mark.rostest
def generate_test_description():
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gz_ros2_control_demos'),
                'launch', 'cart_example_position.launch.py',
            )
        ),
        launch_arguments={'gz_args': '--headless-rendering -s'}.items(),
    )

    return LaunchDescription([
        SetEnvironmentVariable('GLIBC_TUNABLES', 'glibc.malloc.tcache_count=0'),
        SetEnvironmentVariable('MALLOC_PERTURB_', '165'),
        launch_include,
        KeepAliveProc(),
        ReadyToTest(),
    ])


class TestExit(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        stop_gazebo()
        rclpy.shutdown()

    def test_gazebo_exits_cleanly(self, proc_info):
        node = rclpy.create_node('test_node')
        check_controllers_running(
            node, ['joint_trajectory_controller', 'joint_state_broadcaster'])
        node.destroy_node()

        stop_gazebo()
        proc_info.assertWaitForShutdown(process='gazebo', timeout=20)
        launch_testing.asserts.assertExitCodes(proc_info, process='gazebo')
