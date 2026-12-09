# Start the voice player and optionally monitor demo waypoints.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('frybot_voice'), 'config', 'waypoints.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('monitor_demo_waypoints', default_value='false'),
        Node(
            package='frybot_voice', executable='arrival_monitor', parameters=[cfg],
            condition=IfCondition(LaunchConfiguration('monitor_demo_waypoints')), output='screen',
        ),
        Node(package='frybot_voice', executable='voice_player', output='screen'),
    ])
