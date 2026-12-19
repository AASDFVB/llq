"""Virtual follower model and sliders only. Never opens a hardware adapter."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description = Path(get_package_share_directory('follower_description'))
    bringup = Path(get_package_share_directory('follower_bringup'))
    def setup(context):
        model = LaunchConfiguration('model').perform(context)
        if model not in ('follower.urdf', 'follower_visual_j6.urdf'):
            raise ValueError('Select the original model or the display-only J6 model')
        robot = (description / 'urdf' / model).read_text()
        return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace='follower_display',
             parameters=[{'robot_description': robot, 'frame_prefix': 'follower_display/'}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             namespace='follower_display', parameters=[{'robot_description': robot}]),
        Node(package='rviz2', executable='rviz2', name='follower_model_rviz',
             arguments=['-d', str(bringup / 'config/follower.rviz')]),
        ]
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='follower.urdf'),
        OpaqueFunction(function=setup),
    ])
