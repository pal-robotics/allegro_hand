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
from launch_pal.include_utils import include_launch_py_description
import os
from os import environ, pathsep
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction
from launch.actions import IncludeLaunchDescription
from launch_pal.arg_utils import read_launch_argument
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


@dataclass(frozen=True)
class LaunchArguments(LaunchArgumentsBase):

    rviz: DeclareLaunchArgument = DeclareLaunchArgument(
        name='rviz',
        default_value='false',
        choices=['true', 'false'],
        description="Specify if rviz needs to be launched")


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


def declare_actions(launch_description: LaunchDescription, launch_args: LaunchArguments):
    model_path = get_model_paths(['allegro_hand_simulation', 'allegro_hand_description'])

    if 'GAZEBO_MODEL_PATH' in environ:
        model_path += pathsep + environ['GAZEBO_MODEL_PATH']

    launch_description.add_action(SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH', model_path))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'),
            'launch'), '/gazebo.launch.py']),
    )
    
    spawn_model = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description',
                   '-entity', 'allegro_hand',
                   '-x', '0.0', '-y', '0.0', '-z', '0.0',
                   ],
        output='screen')

    launch_description.add_action(gazebo)

    robot_state_publisher = include_scoped_launch_py_description(
        pkg_name='allegro_hand_simulation',
        paths=['launch', 'robot_state_publisher.launch.py'],
        launch_arguments={
            "use_sim_time": 'true'
        })
    launch_description.add_action(robot_state_publisher)



    launch_description.add_action(spawn_model)
    launch_description.add_action(OpaqueFunction(function=rviz_setup))

    allegro_hand_controllers = include_launch_py_description(
        pkg_name='allegro_hand_controller_configuration',
        paths=['launch', 'allegro_hand_controller.launch.py'])
    launch_description.add_action(allegro_hand_controllers)
    joint_state_broadcaster_launch = include_launch_py_description(
        pkg_name='allegro_hand_controller_configuration',
        paths=['launch', 'joint_state_broadcaster.launch.py'])

    launch_description.add_action(joint_state_broadcaster_launch)


    return


def get_model_paths(packages_names):
    model_paths = ''
    for package_name in packages_names:
        if model_paths != '':
            model_paths += pathsep

        package_path = get_package_prefix(package_name)
        model_path = os.path.join(package_path, 'share')

        model_paths += model_path

    return model_paths


def generate_launch_description():
    # Create the launch description and populate
    ld = LaunchDescription()
    launch_arguments = LaunchArguments()

    launch_arguments.add_to_launch_description(ld)

    declare_actions(ld, launch_arguments)

    return ld
