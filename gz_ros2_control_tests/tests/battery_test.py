#!/usr/bin/env python3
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

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import DynamicInterfaceGroupValues, InterfaceValue
from controller_manager.test_utils import check_controllers_running
from gz_ros2_control_tests.gazebo import stop_gazebo
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from launch_testing.util import KeepAliveProc
import pytest
import rclpy
from sensor_msgs.msg import BatteryState


@pytest.mark.rostest
def generate_test_description():
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gz_ros2_control_demos'),
                'launch/cart_example_battery.launch.py',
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
        stop_gazebo()
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_node')
        self.battery_state = None
        self.node.create_subscription(
            BatteryState, '/battery_state_broadcaster/battery_state', self._on_battery_state, 10)

    def tearDown(self):
        self.node.destroy_node()

    def _on_battery_state(self, msg):
        self.battery_state = msg

    def _wait_for_battery_state(self, condition, timeout=10.0):
        """Spin until a battery state message fulfills the condition, return the message."""
        end_time = time.time() + timeout
        while time.time() < end_time:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.battery_state is not None and condition(self.battery_state):
                return self.battery_state
        return None

    def test_battery(self):
        check_controllers_running(
            self.node,
            ['joint_state_broadcaster', 'joint_trajectory_controller',
             'battery_state_broadcaster', 'gpio_command_controller'])

        # The constant power load drains the battery
        first = self._wait_for_battery_state(lambda msg: True)
        self.assertIsNotNone(first, 'No battery state received')
        self.assertGreater(first.voltage, 11.0)
        self.assertEqual(
            first.power_supply_status, BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        drained = self._wait_for_battery_state(lambda msg: msg.charge < first.charge)
        self.assertIsNotNone(drained, 'The battery does not drain')

        # Set the charge with the GPIO command controller
        publisher = self.node.create_publisher(
            DynamicInterfaceGroupValues, '/gpio_command_controller/commands', 10)
        command = DynamicInterfaceGroupValues()
        command.interface_groups = ['battery']
        command.interface_values = [
            InterfaceValue(interface_names=['battery_charge'], values=[0.02])]

        def charge_is_set(msg):
            publisher.publish(command)
            return 0.019 < msg.charge <= 0.02

        state = self._wait_for_battery_state(charge_is_set)
        self.assertIsNotNone(state, 'The charge command is not applied')
        self.assertAlmostEqual(state.percentage, 20.0, delta=1.0)
