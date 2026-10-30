"""Verify package installation without starting motion or simulation."""
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='g13_bringup', executable='interface_check', output='screen'),
    ])
