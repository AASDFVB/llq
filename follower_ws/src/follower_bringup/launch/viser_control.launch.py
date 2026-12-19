"""Viser motor controller only; starts inactive, does not start or enable the UI."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share=Path(get_package_share_directory('follower_gravity'))
    return LaunchDescription([
        DeclareLaunchArgument('profile',default_value=str(share/'config/follower.viser.yaml')),
        Node(package='follower_gravity',executable='follower_controller',
             parameters=[{'profile':LaunchConfiguration('profile')}],output='screen'),
    ])
