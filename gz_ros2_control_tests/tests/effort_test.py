#!/usr/bin/env python3
# Copyright 2025 ros2_control Maintainers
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
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager.test_utils import (
    check_controllers_running,
    check_if_js_published,
    check_node_running
)
from controller_manager_msgs.srv import SwitchController
from gz_ros2_control_tests.gazebo import stop_gazebo
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing
from launch_testing.actions import ReadyToTest
from launch_testing.util import KeepAliveProc
from launch_testing_ros import WaitForTopics
import pytest
import rclpy
from rclpy.action import ActionClient
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


# This function specifies the processes to be run for our test
@pytest.mark.rostest
def generate_test_description():
    # This is necessary to get unbuffered output from the process under test
    proc_env = os.environ.copy()
    proc_env['PYTHONUNBUFFERED'] = '1'
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gz_ros2_control_demos'),
                'launch/cart_example_effort.launch.py',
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

    def tearDown(self):
        self.node.destroy_node()

    def test_node_start(self, proc_output):
        check_node_running(self.node, 'robot_state_publisher')

    def test_clock(self):
        topic_list = [('/clock', Clock)]
        with WaitForTopics(topic_list, timeout=10.0):
            print('/clock is receiving messages!')

    def test_check_if_msgs_published(self):
        check_if_js_published(
            '/joint_states',
            ['slider_to_cart'],
        )

    # -------------------------------
    # Helpers: joint state and controller switching
    # -------------------------------
    def _wait_for_joint_state(self, predicate=None, timeout_sec=15.0):
        latest = None

        def callback(msg):
            nonlocal latest
            if 'slider_to_cart' not in msg.name:
                return
            idx = msg.name.index('slider_to_cart')
            if idx >= len(msg.position) or idx >= len(msg.velocity):
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            latest = (stamp, msg.position[idx], msg.velocity[idx])

        sub = self.node.create_subscription(
            JointState,
            '/joint_states',
            callback,
            10,
        )

        matched = False
        deadline = time.monotonic() + timeout_sec
        try:
            while time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if latest is not None and (predicate is None or predicate(*latest)):
                    matched = True
                    break
        finally:
            self.node.destroy_subscription(sub)

        self.assertIsNotNone(latest, 'No joint_state message received for slider_to_cart')
        self.assertTrue(
            matched,
            f'JointState condition not met within {timeout_sec}s; last state={latest}',
        )
        return latest

    def _deactivate_controller(self, controller_name, timeout_sec=15.0):
        cli = self.node.create_client(
            SwitchController,
            '/controller_manager/switch_controller',
        )
        try:
            self.assertTrue(
                cli.wait_for_service(timeout_sec=timeout_sec),
                '/controller_manager/switch_controller service not available',
            )
            req = SwitchController.Request()
            req.activate_controllers = []
            req.deactivate_controllers = [controller_name]
            req.strictness = SwitchController.Request.STRICT
            req.activate_asap = True
            req.timeout = Duration(sec=5, nanosec=0)

            future = cli.call_async(req)
            deadline = time.monotonic() + timeout_sec
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.05)

            self.assertTrue(future.done(), 'switch_controller call timed out')
            resp = future.result()
            self.assertIsNotNone(resp, 'switch_controller returned None')
            self.assertTrue(
                resp.ok,
                f'Failed to deactivate {controller_name}: {resp.message}',
            )
        finally:
            self.node.destroy_client(cli)

    def _check_initial_slider_position(self):
        _, actual_value, _ = self._wait_for_joint_state(timeout_sec=10.0)
        expected_initial_value = 1.0

        self.assertAlmostEqual(
            actual_value,
            expected_initial_value,
            places=2,
            msg=f'Initial position mismatch: expected {expected_initial_value}, got {actual_value}'
        )

        print(f'Initial value verified: {actual_value} ≈ {expected_initial_value}')

    def _deactivate_effort_and_verify_hold(self):
        deadline = time.monotonic() + 25.0

        def remaining():
            return max(0.1, deadline - time.monotonic())

        action_client = ActionClient(
            self.node,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory',
        )
        try:
            self.assertTrue(
                action_client.wait_for_server(timeout_sec=remaining()),
                'FollowJointTrajectory action server not available',
            )
            goal_start_stamp, start_pos, _ = self._wait_for_joint_state(timeout_sec=remaining())

            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = ['slider_to_cart']
            point = JointTrajectoryPoint()
            point.positions = [start_pos + 3.0]
            point.time_from_start = Duration(sec=3, nanosec=0)
            goal.trajectory.points = [point]

            send_future = action_client.send_goal_async(goal)
            while not send_future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            self.assertTrue(send_future.done(), 'send_goal_async timed out')
            goal_handle = send_future.result()
            self.assertIsNotNone(goal_handle, 'Goal handle is None')
            self.assertTrue(goal_handle.accepted, 'Trajectory goal was rejected')

            # Wait until the cart is actively cruising under effort control
            move_stamp, _, _ = self._wait_for_joint_state(
                predicate=lambda _t, _p, v: abs(v) > 0.3,
                timeout_sec=remaining(),
            )
            self.assertLess(
                move_stamp - goal_start_stamp,
                2.0,
                'Cart reached velocity threshold too late in the 3s trajectory',
            )

            # Deactivate the effort controller mid-motion (do not wait for goal SUCCEEDED)
            self._deactivate_controller('joint_trajectory_controller', timeout_sec=remaining())

            # Wait 0.2s of sim time for braking, then record baseline hold position
            deact_stamp, _, _ = self._wait_for_joint_state(timeout_sec=remaining())
            hold_stamp, pos_at_hold, _ = self._wait_for_joint_state(
                predicate=lambda t, _p, _v: (t - deact_stamp) >= 0.2,
                timeout_sec=remaining(),
            )

            # Verify the frictionless cart remains stopped for 1.0s of sim time
            _, pos_after, vel_after = self._wait_for_joint_state(
                predicate=lambda t, _p, _v: (t - hold_stamp) >= 1.0,
                timeout_sec=remaining(),
            )
            self.assertLess(
                abs(vel_after),
                0.05,
                f'Cart did not stop after effort deactivation: velocity={vel_after}',
            )
            self.assertLess(
                abs(pos_after - pos_at_hold),
                0.05,
                f'Cart drifted after effort deactivation: {pos_at_hold} -> {pos_after}',
            )
        finally:
            action_client.destroy()

    # -------------------------------
    # Main test
    # -------------------------------
    def test_arm(self, launch_service, proc_info, proc_output):

        # 1) Check initial position BEFORE any motion
        self._check_initial_slider_position()

        # 2) Check controllers
        cnames = [
            'joint_trajectory_controller',
            'joint_state_broadcaster',
        ]
        check_controllers_running(self.node, cnames)

        # 3) Launch the node that moves the joint
        proc_action = Node(
            package='gz_ros2_control_demos',
            executable='example_effort',
            output='screen',
        )

        with launch_testing.tools.launch_process(
            launch_service, proc_action, proc_info, proc_output
        ):
            proc_info.assertWaitForShutdown(process=proc_action, timeout=300)
            launch_testing.asserts.assertExitCodes(
                proc_info,
                process=proc_action,
                allowable_exit_codes=[0]
            )

        # 4) Deactivate effort controller mid-motion and verify joint holds position
        self._deactivate_effort_and_verify_hold()
