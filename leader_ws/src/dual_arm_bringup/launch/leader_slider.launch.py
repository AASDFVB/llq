"""Leader + read-only slider panel: sliders follow /leader/joint_states.

The slider node publishes only /leader/virtual_joint_states; it never commands
motors and never enables hardware. Run tools/llq leader separately for hardware.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('dual_arm_bringup'))
    return LaunchDescription([
        Node(package='dual_arm_bringup', executable='slider_gui', name='leader_slider_gui',
             parameters=[{'joint_names': [f'j{i}_joint' for i in range(6)],
                          'slider_span': 6.38}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz/leader.rviz')]),
    ])
