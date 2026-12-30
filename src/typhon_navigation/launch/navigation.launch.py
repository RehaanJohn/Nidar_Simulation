"""Humble navigation with one explicit, monitored velocity pipeline."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = LaunchConfiguration('params_file')
    sim = LaunchConfiguration('use_sim_time')
    servers = [
        ('nav2_controller', 'controller_server'),
        ('nav2_smoother', 'smoother_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_waypoint_follower', 'waypoint_follower'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
        ('nav2_collision_monitor', 'collision_monitor'),
    ]
    nodes = []
    for package, name in servers:
        remap = []
        if name in ('controller_server', 'behavior_server'):
            remap = [('cmd_vel', 'cmd_vel_nav')]
        elif name == 'velocity_smoother':
            remap = [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')]
        nodes.append(Node(package=package, executable=name, name=name,
                          output='screen', parameters=[params, {'use_sim_time': sim}],
                          remappings=remap))
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': sim, 'autostart': True,
                     'node_names': [name for _, name in servers]}]))
    from launch.substitutions import PythonExpression
    profile = LaunchConfiguration('profile')
    config = PythonExpression(["'facility.yaml' if '", profile, "' == 'facility' else 'nav2_uav.yaml'"])
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='airmouse_sar',
                              choices=['facility', 'airmouse_sar']),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('typhon_navigation'), 'config', config])),
        *nodes,
    ])
