"""Read-only real CAN register feedback to temporary RViz model; no controller."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    desc = Path(get_package_share_directory('follower_description'))
    bringup = Path(get_package_share_directory('follower_bringup'))
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace='follower_display', parameters=[{
                  'robot_description': (desc / 'urdf/follower.urdf').read_text(),
                 'frame_prefix': 'follower_display/'}]),
        Node(package='follower_bringup', executable='feedback_display',
             namespace='follower_display', output='screen'),
        Node(package='follower_bringup', executable='feedback_sliders', output='screen'),
        Node(package='rviz2', executable='rviz2', name='follower_feedback_rviz',
             arguments=['-d', str(bringup / 'config/follower.rviz')]),
    ])
