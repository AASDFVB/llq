"""Pure display; never imports or opens a hardware adapter."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc = Path(get_package_share_directory('dual_arm_description'))
    share = Path(get_package_share_directory('dual_arm_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': (desc/'urdf/leader.urdf').read_text()}],
             remappings=[('joint_states', '/leader/joint_states')]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(LaunchConfiguration('gui')),
             remappings=[('joint_states', '/leader/joint_states')]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share/'rviz/leader.rviz')])])
