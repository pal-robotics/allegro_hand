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

import os
from os import pathsep, environ
from dataclasses import dataclass


from ament_index_python.packages import get_package_prefix

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.actions import OpaqueFunction
from launch.substitutions import PathJoinSubstitution
from launch_pal.include_utils import include_scoped_launch_py_description
from launch_pal.arg_utils import LaunchArgumentsBase, read_launch_argument
from launch_pal.include_utils import include_launch_py_description
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


@dataclass(frozen=True)
class LaunchArguments(LaunchArgumentsBase):

    rviz: DeclareLaunchArgument = DeclareLaunchArgument(
        name='rviz',
        default_value='false',
        choices=['true', 'false'],
        description="Specify if rviz needs to be launched")

    use_sim_time: DeclareLaunchArgument = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='True',
        description='Use simulation time')

    pid_controllers: DeclareLaunchArgument = DeclareLaunchArgument(
        name='pid_controllers',
        default_value='false',
        choices=['true', 'false'])


def rviz_setup(context, *args, **kwargs):
    rviz_launch = read_launch_argument('rviz', context)
    actions = []
    if rviz_launch == 'true':
        rviz_config_file = PathJoinSubstitution(
            [FindPackageShare('allegro_hand_simulation'), 'config', 'allegro_hand.rviz'])

        start_rviz_cmd = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file],
            output='screen')
        actions.append(start_rviz_cmd)
    return actions


def get_model_paths(packages_names):
    model_paths = ''
    for package_name in packages_names:
        if model_paths != '':
            model_paths += pathsep

        package_path = get_package_prefix(package_name)
        model_path = os.path.join(package_path, 'share')

        model_paths += model_path

    return model_paths


def declare_actions(ld: LaunchDescription, launch_args: LaunchArguments):
    # default models path needed to find the gazebo models
    model_path = '/usr/share/gazebo-11/models'

    robot_state_publisher = include_scoped_launch_py_description(
        pkg_name='allegro_hand_description',
        paths=['launch', 'robot_state_publisher.launch.py'],
        launch_arguments={
            "use_sim_time": launch_args.use_sim_time,
            "pid_controllers": launch_args.pid_controllers
        })
    play_motion2 = include_scoped_launch_py_description(
        pkg_name='allegro_hand_description',
        paths=['launch', 'play_motion2.launch.py'],
        launch_arguments={
            "use_sim_time": launch_args.use_sim_time
        }
    )
    spawn_model = include_launch_py_description(
        'allegro_hand_simulation', ['launch', 'allegro_spawn.launch.py'])

    allegro_hand_controllers = include_launch_py_description(
        pkg_name='allegro_hand_controller_configuration',
        paths=['launch', 'allegro_hand_controller.launch.py'])

    joint_state_broadcaster_launch = include_launch_py_description(
        pkg_name='allegro_hand_controller_configuration',
        paths=['launch', 'joint_state_broadcaster.launch.py'])

    packages = ['allegro_hand_description']
    model_path += pathsep + get_model_paths(packages)

    if 'GAZEBO_MODEL_PATH' in environ:
        model_path += pathsep + environ['GAZEBO_MODEL_PATH']

    gazebo_model_path_env_var = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH', model_path)

    # gazebo = include_scoped_launch_py_description(
    #     pkg_name='gazebo_ros',
    #     paths=['launch', 'gazebo.launch.py'],
    #     env_vars=[gazebo_model_path_env_var],
    #     launch_arguments={
    #         "model_paths": packages,
    #         "resource_paths": packages,
    #     })

    gazebo = include_scoped_launch_py_description(
        pkg_name='pal_gazebo_worlds',
        paths=['launch', 'pal_gazebo.launch.py'],
        env_vars=[gazebo_model_path_env_var],
        launch_arguments={
            "world_name":  'empty',
            "model_paths": packages,
            "resource_paths": packages,
        })

    ld.add_action(gazebo)
    ld.add_action(robot_state_publisher)
    ld.add_action(spawn_model)
    ld.add_action(play_motion2)
    ld.add_action(allegro_hand_controllers)
    ld.add_action(joint_state_broadcaster_launch)
    ld.add_action(OpaqueFunction(function=rviz_setup))


def generate_launch_description():

    ld = LaunchDescription()

    launch_arguments = LaunchArguments()

    launch_arguments.add_to_launch_description(ld)

    declare_actions(ld, launch_arguments)

    return ld
