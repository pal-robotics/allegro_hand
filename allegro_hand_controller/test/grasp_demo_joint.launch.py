
import os
from launch import LaunchDescription

from ament_index_python.packages import get_package_share_directory
import launch_ros.actions


def generate_launch_description():
    return LaunchDescription([
        launch_ros.actions.Node(
            package='allegro_hand_controller', executable='grasp_demo_joint', output='screen',
            parameters=[
                os.path.join(
                    get_package_share_directory('allegro_hand_controller'),
                    'config', 'grasp_demo_joint.yaml'),
            ]
        )])
