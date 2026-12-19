"""Plain main-arm-style profile; observation only, never motor output."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from follower_gravity.configuration import compose


def setup(context):
    profile = Path(LaunchConfiguration('profile').perform(context)).resolve()
    cfg = yaml.safe_load(profile.read_text())
    params = compose(cfg)
    desc = Path(get_package_share_directory('follower_description'))
    if cfg['model'] != 'follower.urdf':
        raise ValueError('Use original gripper model for dynamics')
    params['model_path'] = str(desc / 'urdf' / cfg['model'])
    nodes = []
    with_feedback = LaunchConfiguration('with_feedback').perform(context)
    if with_feedback not in ('true', 'false'):
        raise ValueError('with_feedback must be true/false')
    if with_feedback == 'true':
        bringup = Path(get_package_share_directory('follower_bringup'))
        nodes.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace='follower_display', parameters=[{
                     'robot_description': (desc / 'urdf/follower.urdf').read_text(),
                     'frame_prefix': 'follower_display/'}]),
            Node(package='follower_bringup', executable='feedback_display',
                 namespace='follower_display', parameters=[{'profile': str(profile)}], output='screen'),
            Node(package='rviz2', executable='rviz2', name='follower_feedback_rviz',
                 arguments=['-d', str(bringup / 'config/follower.rviz')]),
        ])
    nodes.append(Node(package='follower_gravity', executable='gravity_observer',
                      name='gravity_observer', parameters=[params], output='screen'))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('follower_gravity'))
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=str(share / 'config/gravity.yaml')),
        DeclareLaunchArgument('with_feedback', default_value='false'),
        OpaqueFunction(function=setup),
    ])
