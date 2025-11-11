from setuptools import setup

package_name = 'wall_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/start_wall_following.launch.py',
            'launch/start_wall_finder.launch.py',
            'launch/main.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Muhammad Umer',
    maintainer_email='mumer10101@gmail.com',
    description='Wall following with find-wall service and odom recorder action for TurtleBot3 (ROS2)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wall_following = wall_follower.wall_following:main',
            'wall_finder = wall_follower.wall_finder:main',
            'odom_recorder = wall_follower.odom_recorder:main',
        ],
    },
)
