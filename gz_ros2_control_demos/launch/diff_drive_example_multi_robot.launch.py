# Copyright 2024 Open Source Robotics Foundation, Inc.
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

from ament_index_python.packages import get_package_share_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    current_package = get_package_share_path('gz_ros2_control_demos')
    namespaced_launch = os.path.join(current_package, 'launch', 'diff_drive_example_namespaced.launch.py')

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='true',
        description='on true it launches rviz')

    use_relative_tf_arg = DeclareLaunchArgument(
        'use_relative_tf',
        default_value='false',
        description='on true tf is published on /r1/tf, /r2/tf with frames without prefix (base_link), '
                    'on false tf is published on /tf with the namespace as frame prefix (r1/base_link, r2/base_link)')

    def robot(entity_name, x, y, yaw, color, launch_gz_world, use_relative_tf, launch_rviz):
        # GroupAction scopes the launch configurations, so the arguments of r1 do not leak into r2
        return GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(namespaced_launch),
                launch_arguments={
                    'entity_name': entity_name,
                    'x': x,
                    'y': y,
                    'yaw': yaw,
                    'color': color,
                    'launch_gz_world': launch_gz_world,
                    'use_relative_tf': use_relative_tf,
                    'launch_rviz': launch_rviz,
                }.items(),
            )
        ])

    return LaunchDescription([
        launch_rviz_arg,
        use_relative_tf_arg,
        # r1 starts the gazebo world (incl. /clock bridge), launch_rviz:=true starts one rviz per robot
        robot('r1', x='0.0', y='0.0', yaw='0.0', color='red', launch_gz_world='true',
              use_relative_tf=LaunchConfiguration('use_relative_tf'),
              launch_rviz=LaunchConfiguration('launch_rviz')),
        # r2 is spawned into the world started by r1, 3 m in front of r1 (x), 1 m to the side (y), facing r1 (yaw 3.14)
        robot('r2', x='3.0', y='1.0', yaw='3.14', color='blue', launch_gz_world='false',
              use_relative_tf=LaunchConfiguration('use_relative_tf'),
              launch_rviz=LaunchConfiguration('launch_rviz')),
    ])
