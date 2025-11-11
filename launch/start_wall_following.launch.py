# ~/ros2_ws/src/wall_follower/launch/start_wall_following.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wall_follower',
            executable='wall_following',
            name='wall_following',
            output='screen',
            parameters=[{
                'target_right': 0.25,
                'min_right': 0.20,
                'max_right': 0.30,
                'forward_speed': 0.15,
                'turn_speed': 0.6,
                'hard_turn_speed': 1.0,
                'front_block': 0.5
            }]
        )
    ])
