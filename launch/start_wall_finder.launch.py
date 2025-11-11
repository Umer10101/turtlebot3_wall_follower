# ~/ros2_ws/src/wall_follower/launch/start_wall_finder.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wall_follower',
            executable='wall_finder',
            name='wall_finder',
            output='screen'
        )
    ])
