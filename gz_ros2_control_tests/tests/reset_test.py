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

import os
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager.test_utils import check_controllers_running
from gz_ros2_control_tests.gazebo import stop_gazebo
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from launch_testing.util import KeepAliveProc
import pytest
import rclpy
from ros_gz_interfaces.srv import ControlWorld
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import xacro

JOINT = 'slider_to_cart'
INITIAL_POSITION = 1.0

# Gazebo removes models that were spawned after the start when it is reset, so the robot has to
# be part of the world
WORLD = """
<sdf version="1.9">
  <world name="empty">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <include><uri>file://{urdf}</uri></include>
  </world>
</sdf>
"""


@pytest.mark.rostest
def generate_test_description():
    demos = get_package_share_directory('gz_ros2_control_demos')
    robot_description = xacro.process_file(
        os.path.join(demos, 'urdf', 'test_cart_position.xacro.urdf')).toxml()
    directory = tempfile.mkdtemp()
    urdf = os.path.join(directory, 'cart.urdf')
    world = os.path.join(directory, 'cart.sdf')
    with open(urdf, 'w') as f:
        f.write(robot_description)
    with open(world, 'w') as f:
        f.write(WORLD.format(urdf=urdf))

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'--headless-rendering -s -r -v 1 {world}'}.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/world/empty/control@ros_gz_interfaces/srv/ControlWorld',
            ],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster', 'joint_trajectory_controller', '--param-file',
                os.path.join(demos, 'config', 'cart_controller_position.yaml'),
            ],
        ),
        KeepAliveProc(),
        ReadyToTest(),
    ])


class TestReset(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        stop_gazebo()
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_node')
        self.joint_states = []
        self.node.create_subscription(
            JointState, '/joint_states', self.joint_states.append, 10)
        self.trajectory_publisher = self.node.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
        self.control_world = self.node.create_client(ControlWorld, '/world/empty/control')

    def tearDown(self):
        self.node.destroy_node()

    def spin_until(self, condition, timeout=10.0):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return condition()

    def position(self):
        msg = self.joint_states[-1]
        return msg.position[msg.name.index(JOINT)]

    def is_at(self, position):
        return bool(self.joint_states) and abs(self.position() - position) < 0.01

    def move_to(self, position):
        point = JointTrajectoryPoint(positions=[position])
        point.time_from_start.sec = 1
        self.trajectory_publisher.publish(
            JointTrajectory(joint_names=[JOINT], points=[point]))
        self.assertTrue(
            self.spin_until(lambda: self.is_at(position)), f'cart did not move to {position}')

    def reset(self):
        request = ControlWorld.Request()
        request.world_control.reset.all = True
        future = self.control_world.call_async(request)
        self.assertTrue(self.spin_until(future.done), 'reset was not answered')
        self.assertTrue(future.result().success)

    def test_controllers_after_reset(self):
        controllers = ['joint_trajectory_controller', 'joint_state_broadcaster']
        check_controllers_running(self.node, controllers)
        self.assertTrue(self.control_world.wait_for_service(10.0))
        self.assertTrue(self.spin_until(lambda: self.is_at(INITIAL_POSITION)))

        for target in (0.4, -0.4):
            self.move_to(target)
            self.reset()

            # The cart is back at the start, and not moved to the old target
            self.assertTrue(
                self.spin_until(lambda: self.is_at(INITIAL_POSITION)),
                'cart is not at its initial position after the reset')
            self.joint_states.clear()
            self.spin_until(lambda: False, timeout=2.0)
            self.assertTrue(self.joint_states, 'no joint states after the reset')
            self.assertTrue(self.is_at(INITIAL_POSITION), f'cart moved to {self.position()}')
            check_controllers_running(self.node, controllers)
