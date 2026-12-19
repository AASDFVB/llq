"""Local-only UI; does not launch any device, controller or enable operation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8080"),
        Node(package="follower_bringup", executable="viser_jog.py",
             arguments=["--port", LaunchConfiguration("port")], output="screen"),
    ])
