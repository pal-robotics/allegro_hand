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
import unittest
# import subprocess

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
import launch_testing

from launch_pal.include_utils import include_scoped_launch_py_description


def generate_test_description():

    allegro_hand_dir = get_package_share_directory('allegro_hand_simulation')

    launch_allegro_gazebo = include_scoped_launch_py_description(
        pkg_name='allegro_hand_simulation',
        paths=['launch', 'gazebo.launch.py'],
        launch_arguments={
            "gui": 'false'
        }
    )
    allegro_hand_test = launch_testing.actions.GTest(
        path=os.path.join(allegro_hand_dir, 'test', 'allegro_gazebo_test'),
        output='screen')

    context = {'allegro_hand_test': allegro_hand_test}
    ld = LaunchDescription()

    ld.add_action(launch_allegro_gazebo)
    ld.add_action(allegro_hand_test)
    ld.add_action(launch_testing.actions.ReadyToTest())

    return ld, context


class TestStarted(unittest.TestCase):

    def test_allegro_hand(self, proc_info, proc_output, allegro_hand_test):
        # Wait until process ends
        proc_info.assertWaitForShutdown(process=allegro_hand_test, timeout=120)


@launch_testing.post_shutdown_test()
class TestProcessOutput(unittest.TestCase):

    def test_exit_code(self, proc_info, allegro_hand_test):
        launch_testing.asserts.assertExitCodes(proc_info, process=allegro_hand_test)
