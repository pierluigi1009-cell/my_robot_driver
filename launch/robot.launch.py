import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='my_robot_driver',
            executable='odom_publisher',
            name='custom_odom',
            output='screen'
        )
    ])
