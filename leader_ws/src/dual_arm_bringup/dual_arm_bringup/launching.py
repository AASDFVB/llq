"""Launch composition, deliberately separated from pure validation."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from .configuration import compose


def _control(context, real, with_follower=True):
    share = Path(get_package_share_directory('dual_arm_bringup'))
    desc = Path(get_package_share_directory('dual_arm_description'))
    profile = Path(LaunchConfiguration('profile').perform(context))
    cfg = yaml.safe_load(profile.read_text(encoding='utf-8'))
    model = desc / 'urdf/leader.urdf'
    enable_home = False
    if real and not with_follower:
        requested = LaunchConfiguration('enable_home', default='false').perform(context)
        if requested not in ('true', 'false'):
            raise ValueError('enable_home must be true or false')
        enable_home = requested == 'true'
    robot, manager_params, controller_params = compose(
        model.read_text(), cfg, model, real, with_follower=with_follower, enable_home=enable_home)
    # controller_manager loads parameters for spawned controllers via --param-file.
    # Use a private process-owned temporary file rather than a shared fixed /tmp name.
    import tempfile
    handle = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='llq_controllers_', delete=False)
    yaml.safe_dump({'gravity_controller': {'ros__parameters': controller_params},
                    'joint_state_broadcaster': {'ros__parameters': {
                        'joints': [j['name'] for j in cfg['joints']],
                        'interfaces': ['position', 'velocity', 'effort'],
                        'use_local_topics': True}}}, handle)
    handle.close()
    from launch.actions import OpaqueFunction as Cleanup
    def clean(_context):
        Path(handle.name).unlink(missing_ok=True)
        return []
    from launch.event_handlers import OnShutdown
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}],
             remappings=[('joint_states', '/leader/joint_states')], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[manager_params, {'robot_description': robot},
                         *([{'hardware_components_initial_state.inactive': ['LeaderSystem']}] if real else [])],
             output='screen', on_exit=Shutdown()),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--param-file', handle.name], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['gravity_controller', '--param-file', handle.name] + (['--inactive'] if real else []),
             output='screen'),
        RegisterEventHandler(OnShutdown(on_shutdown=[Cleanup(function=clean)])),
        *([Node(package='dual_arm_teleop', executable='mirror_node', name='mirror_node',
             parameters=[LaunchConfiguration('mirror_profile').perform(context),
                         {'mock': not real,
                          'joint_names': [j['name'] for j in cfg['joints']],
                          'leader_limit_lo': [float(j['lower']) - float(j['scale'])*2*float(j['p_max'])/65535
                                              for j in cfg['joints']],
                          'leader_limit_hi': [float(j['upper']) + float(j['scale'])*2*float(j['p_max'])/65535
                                              for j in cfg['joints']],
                          'follower_port': LaunchConfiguration('follower_port').perform(context)}],
             output='screen')] if with_follower else []),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share/'rviz/leader.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen')]
    return nodes


def control_launch(real=False, with_follower=True):
    share = Path(get_package_share_directory('dual_arm_bringup'))
    name = 'hardware.uncommissioned.yaml' if real else 'mock.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=str(share/'config'/name)),
        DeclareLaunchArgument('rviz', default_value='false'),
        *([DeclareLaunchArgument('enable_home', default_value='false')]
          if real and not with_follower else []),
        *([DeclareLaunchArgument('follower_port', default_value=''),
           DeclareLaunchArgument('mirror_profile', default_value=str(share/'config/mirror.yaml'))]
          if with_follower else []),
        OpaqueFunction(function=lambda context: _control(context, real, with_follower))])
