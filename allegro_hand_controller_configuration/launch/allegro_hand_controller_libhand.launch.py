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

from ament_index_python.packages import get_package_share_directory
from controller_manager.launch_utils import generate_load_controller_launch_description
from launch_pal.param_utils import parse_parametric_yaml
from launch_pal.arg_utils import LaunchArgumentsBase, read_launch_argument
from launch.actions import DeclareLaunchArgument, SetLaunchConfiguration, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription, LaunchContext
from launch_ros.actions import Node
from dataclasses import dataclass


@dataclass(frozen=True)
class LaunchArguments(LaunchArgumentsBase):

    side: DeclareLaunchArgument = DeclareLaunchArgument(
        name='side',
        default_value='',
        choices=['', 'left', 'right', 'head'],
        description='side of the end effector')


def declare_actions(launch_description: LaunchDescription, launch_args: LaunchArguments):

    launch_description.add_action(OpaqueFunction(
        function=setup_controller_configuration))

    launch_controller = generate_load_controller_launch_description(
        controller_name=LaunchConfiguration("controller_name"),
        controller_params_file=LaunchConfiguration("controller_config"))

    launch_description.add_action(launch_controller)

    cartesian_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            LaunchConfiguration("controller_name_cartesian"),
            "--param-file", LaunchConfiguration("controller_config_cartesian"), "--inactive"],
    )

    launch_description.add_action(cartesian_controller)

    allegro_hand_analyzer = Node(
        package='diagnostic_aggregator',
        executable='add_analyzer',
        namespace='allegro_hand',
        output='screen',
        emulate_tty=True,
        parameters=[
            os.path.join(
                get_package_share_directory('allegro_hand_controller_configuration'),
                'config', 'allegro_hand_analyzers.yaml')],
    )
    launch_description.add_action(allegro_hand_analyzer)

    return


def setup_controller_configuration(context: LaunchContext):

    side = read_launch_argument('side', context)
    if side:
        which_hand = f"{side}"
    else:
        which_hand = "right"

    controller_name = f"gripper_{which_hand}_controller"
    remappings = {"WHICH_HAND": which_hand}
    param_file = os.path.join(
        get_package_share_directory('allegro_hand_controller_configuration'),
        'config', 'allegro_hand_controller_libhand.yaml')

    parsed_yaml = parse_parametric_yaml(
        source_files=[param_file], param_rewrites=remappings)

    controller_name_cartesian = f"gripper_{which_hand}_controller_cartesian"
    param_file_cartesian = os.path.join(
        get_package_share_directory('allegro_hand_controller_configuration'),
        'config', 'allegro_hand_controller_libhand_cartesian.yaml')

    parsed_yaml_cartesian = parse_parametric_yaml(source_files=[param_file_cartesian],
                                                  param_rewrites=remappings)

    return [SetLaunchConfiguration('controller_name', controller_name),
            SetLaunchConfiguration('controller_config', parsed_yaml),
            SetLaunchConfiguration(
                'controller_name_cartesian', controller_name_cartesian),
            SetLaunchConfiguration('controller_config_cartesian', parsed_yaml_cartesian)]


def generate_launch_description():

    # Create the launch description and populate
    ld = LaunchDescription()
    launch_arguments = LaunchArguments()

    launch_arguments.add_to_launch_description(ld)

    declare_actions(ld, launch_arguments)

    return ld
