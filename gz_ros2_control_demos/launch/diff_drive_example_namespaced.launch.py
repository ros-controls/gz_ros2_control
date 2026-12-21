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
import tempfile

from ament_index_python.packages import get_package_share_path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Launch Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)
    gz_args = LaunchConfiguration('gz_args', default='')
    entity_name = LaunchConfiguration('entity_name')
    current_package = get_package_share_path('gz_ros2_control_demos')

    entity_name_arg = DeclareLaunchArgument(
        'entity_name',
        default_value='r1',
        description='Top-level namespace and gazebo entity name of the robot')

    x_arg = DeclareLaunchArgument(
        'x', default_value='0.0', description='spawn position x [m]')

    y_arg = DeclareLaunchArgument(
        'y', default_value='0.0', description='spawn position y [m]')

    color_arg = DeclareLaunchArgument(
        'color', default_value='orange',
        description='color of the chassis box (material in test_diff_drive.xacro.urdf: orange, blue, red, black, white)')

    yaw_arg = DeclareLaunchArgument(
        'yaw', default_value='0.0', description='spawn orientation yaw [rad]')

    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='false',
        description='on true it launches rviz')

    launch_gz_world_arg = DeclareLaunchArgument(
        'launch_gz_world',
        default_value='true',
        description='on true it launches the gazebo simulation (empty.sdf), on false an already running gazebo is used')

    use_relative_tf_arg = DeclareLaunchArgument(
        'use_relative_tf',
        default_value='false',
        description='on true tf is published on the relative topics tf, tf_static (--> /<entity_name>/tf) '
                    'with frames without prefix (base_link), on false tf is published on /tf, /tf_static '
                    'with the namespace as frame prefix (<entity_name>/base_link)')

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [current_package,
                 'urdf', 'test_diff_drive.xacro.urdf']
            ),
            ' ',
            'namespace:=', entity_name,
            ' chassis_color:=', LaunchConfiguration('color'),
        ]
    )
    robot_description = {'robot_description': robot_description_content}
    robot_controllers = PathJoinSubstitution(
        [
            current_package,
            'config',
            'diff_drive_controller.yaml',
        ]
    )

    # use_relative_tf:=true  --> relative topics tf, tf_static (/<ns>/tf, /<ns>/tf_static),
    #                             frames without prefix (odom, base_link, ...), one tf tree per robot
    # use_relative_tf:=false --> global topics /tf, /tf_static (/tf:=/tf changes nothing),
    #                             frames with namespace prefix (<ns>/odom, <ns>/base_link, ...), all robots in one tf tree
    use_relative_tf = LaunchConfiguration('use_relative_tf')
    tf_remappings = [('/tf', IfElseSubstitution(use_relative_tf, if_value='tf', else_value='/tf')),
                     ('/tf_static', IfElseSubstitution(use_relative_tf, if_value='tf_static', else_value='/tf_static'))]
    tf_frame_prefix = IfElseSubstitution(use_relative_tf, if_value='', else_value=[entity_name, '/'])

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=entity_name,
        output='screen',
        remappings=tf_remappings,
        parameters=[robot_description, {'frame_prefix': tf_frame_prefix}]
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=entity_name,
        output='screen',
        arguments=['-topic', 'robot_description', '-name',
                   entity_name, '-allow_renaming', 'true',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-Y', LaunchConfiguration('yaw')],
    )

    def setup_controllers(context):
        # the spawners are started by event handlers after the robot is spawned. At that time the
        # launch configurations of an including GroupAction (e.g. multi robot launch) are no longer
        # available, so all values are resolved to plain strings here.
        namespace = context.perform_substitution(entity_name)
        use_sim_time_str = context.perform_substitution(use_sim_time)
        use_relative_tf_value = context.perform_substitution(use_relative_tf).lower() == 'true'
        # true: relative tf topics and frames without prefix
        # false: global /tf and the controller prefixes its frames with the namespace
        tf_remap_args = ' -r /tf:=tf -r /tf_static:=tf_static' if use_relative_tf_value else ''
        tf_frame_prefix_enable = 'false' if use_relative_tf_value else 'true'
        robot_controllers_path = context.perform_substitution(robot_controllers)

        # '=' form needed: a separate "-r ..." value would be parsed as a spawner argument.
        # never pass an empty --controller-ros-args: it sets node_options_args to an empty
        # (bool typed) array, which crashes the controller_manager in gazebo
        joint_state_broadcaster_spawner = Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                'joint_state_broadcaster',
                f'--controller-ros-args=-p use_sim_time:={use_sim_time_str}{tf_remap_args}',
            ],
        )
        diff_drive_base_controller_spawner = Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                'diff_drive_base_controller',
                '--param-file',
                robot_controllers_path,
                # ~/cmd_vel (/<ns>/diff_drive_base_controller/cmd_vel) --> /<ns>/cmd_vel
                f'--controller-ros-args=-r ~/cmd_vel:=cmd_vel -p use_sim_time:={use_sim_time_str}'
                f' -p tf_frame_prefix_enable:={tf_frame_prefix_enable}{tf_remap_args}',
            ],
        )
        return [
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=gz_spawn_entity,
                    on_exit=[joint_state_broadcaster_spawner],
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster_spawner,
                    on_exit=[diff_drive_base_controller_spawner],
                )
            ),
        ]

    def launch_rviz(context):
        namespace = context.launch_configurations['entity_name']
        # optional: one can use a different rviz config per robot with:
        # config_name = f'{namespace}.rviz' if namespace else 'default.rviz'
        config_name = 'default.rviz'
        use_sim_time = context.launch_configurations['use_sim_time'].lower() == 'true'
        rviz_config = os.path.join(current_package, 'config', 'rviz', config_name)
        if context.perform_substitution(use_relative_tf).lower() != 'true':
            # the rviz config uses frames without prefix (relative tf). With the global /tf the frames
            # have the namespace as prefix, so the fixed frame and the robot model's TF prefix are set
            # in a copy of the config for this robot.
            with open(rviz_config) as f:
                config = f.read()
            for old, new in (('Fixed Frame: base_link', f'Fixed Frame: {namespace}/base_link'),
                             ('TF Prefix: ""', f'TF Prefix: {namespace}')):
                if old not in config:
                    raise RuntimeError(f'"{old}" not found in {rviz_config}')
                config = config.replace(old, new)
            with tempfile.NamedTemporaryFile('w', prefix=f'{namespace}_', suffix='.rviz',
                                             delete=False) as f:
                f.write(config)
            rviz_config = f.name
        rviz_args = ['-d', rviz_config]
        return [Node(
            package='rviz2',
            executable='rviz2',
            namespace=namespace,
            arguments=rviz_args + ['-t', '{NAMESPACE} - {CONFIG_PATH}/{CONFIG_FILENAME} - RViz2'],
            output='screen',
            remappings=tf_remappings + [
                ('/camera_info', 'camera_info'),
                ('/camera/camera_info', 'camera/camera_info'),
                ('/goal_pose', 'goal_pose'),
                ('/clicked_point', 'clicked_point'),
                ('/initialpose', 'initialpose')],
            parameters=[{'use_sim_time': use_sim_time}])]

    # Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_gz_world'))
    )

    return LaunchDescription([
        entity_name_arg,
        x_arg,
        y_arg,
        yaw_arg,
        color_arg,
        launch_rviz_arg,
        launch_gz_world_arg,
        use_relative_tf_arg,
        # Launch gazebo environment
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [PathJoinSubstitution([FindPackageShare('ros_gz_sim'),
                                       'launch',
                                       'gz_sim.launch.py'])]),
            launch_arguments=[('gz_args', [gz_args, ' -r -v 1 empty.sdf'])],
            condition=IfCondition(LaunchConfiguration('launch_gz_world'))),
        bridge,
        node_robot_state_publisher,
        gz_spawn_entity,
        # Launch Arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='If true, use simulated clock'),
        OpaqueFunction(function=setup_controllers),
        OpaqueFunction(function=launch_rviz,
                       condition=IfCondition(LaunchConfiguration('launch_rviz'))),
    ])
