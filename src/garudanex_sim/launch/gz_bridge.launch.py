"""Fortress simulation clock bridge. Perception owns /scan."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    world = LaunchConfiguration('world')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='garudanex_facility'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='garudanex_clock_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
             parameters=[{'use_sim_time': False}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='airmouse_camera_bridge', output='screen',
             condition=IfCondition(PythonExpression(["'", world, "' == 'nidar_airmouse'"])),
             arguments=['/airmouse/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image']),
    ])
