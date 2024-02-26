# Copyright (c) 2024 PAL Robotics S.L. All rights reserved.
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


from dataclasses import dataclass

from launch_pal.arg_utils import LaunchArgumentsBase
from launch_ros.actions import Node
from launch import LaunchDescription
from launch_pal.include_utils import include_scoped_launch_py_description
import os
from os import environ, pathsep
from ament_index_python.packages import get_package_prefix
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction
from launch_pal.arg_utils import read_launch_argument
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

@dataclass(frozen=True)
class LaunchArguments(LaunchArgumentsBase):

    world_name: DeclareLaunchArgument = DeclareLaunchArgument(
        name='world_name',
        default_value='empty',
        description="Specify world name, we'll convert to full path")

    rviz: DeclareLaunchArgument = DeclareLaunchArgument(
        name='rviz',
        default_value='false',
        choices=['true', 'false'],
        description="Specify if rviz needs to be launched")

def rviz_setup(context, *args, **kwargs):
    rviz_launch = read_launch_argument('rviz', context)
    actions = []
    if rviz_launch == 'true':
        start_joint_pub_gui = Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen')
        actions.append(start_joint_pub_gui)
        rviz_config_file = PathJoinSubstitution(
            [FindPackageShare('allegro_hand_description'), 'config', 'allegro_hand.rviz'])
        
        start_rviz_cmd = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            output='screen')
        actions.append(start_rviz_cmd)
    return actions

def declare_actions(launch_description: LaunchDescription, launch_args: LaunchArguments):
    model_path = get_model_paths('allegro_hand_description')

    gazebo_model_path_env_var = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH', model_path)

    gazebo = include_scoped_launch_py_description(
        pkg_name='pal_gazebo_worlds',
        paths=['launch', 'pal_gazebo.launch.py'],
        env_vars=[gazebo_model_path_env_var],
        launch_arguments={
            "world_name":  launch_args.world_name,
            "model_paths": 'allegro_hand_description',
            "resource_paths": 'allegro_hand_description',
        })

    launch_description.add_action(gazebo)

    robot_state_publisher = include_scoped_launch_py_description(
        pkg_name='allegro_hand_description',
        paths=['launch', 'robot_state_publisher.launch.py'],
        launch_arguments={
            "use_sim_time": 'true'
        })
    launch_description.add_action(robot_state_publisher)

    spawn_model = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description',
                   '-entity', 'allegro_hand',
                   '-x', '0.0', '-y', '0.0', '-z', '0.0',
                   ],
        output='screen')

    launch_description.add_action(spawn_model)
    launch_description.add_action(OpaqueFunction(function=rviz_setup))

    return


def get_model_paths(package_name):
    model_paths = '' + pathsep
    package_path = get_package_prefix(package_name)
    model_path = os.path.join(package_path, 'share')
    model_paths += model_path

    if 'GAZEBO_MODEL_PATH' in environ:
        model_paths += pathsep + environ['GAZEBO_MODEL_PATH']

    return model_paths


def generate_launch_description():

    # Create the launch description and populate
    ld = LaunchDescription()
    launch_arguments = LaunchArguments()

    launch_arguments.add_to_launch_description(ld)

    declare_actions(ld, launch_arguments)

    return ld
