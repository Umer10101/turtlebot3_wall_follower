from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1) Service server first (align)
        Node(
            package='wall_follower',
            executable='wall_finder',
            name='wall_finder',
            output='screen'
        ),
        # 2) Action server (record odom)
        Node(
            package='wall_follower',
            executable='odom_recorder',
            name='odom_recorder',
            output='screen'
        ),
        # 3) Wall follower (client to both)
        Node(
            package='wall_follower',
            executable='wall_following',
            name='wall_following',
            output='screen'
        ),
    ])
