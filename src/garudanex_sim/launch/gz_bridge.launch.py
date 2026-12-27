"""Fortress simulation clock bridge. Perception owns /scan."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='garudanex_facility'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='garudanex_clock_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
             parameters=[{'use_sim_time': False}]),
    ])
