# TurtleBot3 Wall Follower (ROS2, Real Robot Deployment)

This project implements a complete wall-following behavior for a TurtleBot3 robot using ROS2.
The robot first locates and aligns to the nearest wall, then follows it while maintaining a stable distance,
and additionally records its odometry path during navigation.

The system was developed in simulation and then successfully deployed on a real TurtleBot3
through The Construct Remote Real Robot Lab.


Project Presentation (YouTube)
-------------------------------------------------------------------
Title: Muhammad Umer ROS 2 Basics Project Presentation  
Channel: Becoming a ROS Developer (The Construct)  
Video Link: https://www.youtube.com/live/AuCyd-Idoss?si=P4r9uYRnLzSTBfSy

In this presentation, I demonstrated the system in both simulation and a real TurtleBot3,
including the service-based wall alignment and action-based odometry recording.


System Features
-------------------------------------------------------------------
- Wall following based on LiDAR distance control
- Automatic wall alignment using a service server
- Odometry recording via an action server
- Works in simulation and on real hardware
- Clean modular ROS2 architecture


Package Structure
-------------------------------------------------------------------
wall_follower/
    wall_following.py        Main wall-following control node
    wall_finder.py           Service server: find and align to nearest wall
    odom_recorder.py         Action server: record odometry during motion

    srv/
        FindWall.srv         Custom service

    action/
        OdomRecord.action    Custom action

    launch/
        start_wall_finder.launch.py
        start_wall_following.launch.py
        main.launch.py       Launches the full system


How to Run in Simulation
-------------------------------------------------------------------
1. Start the simulation:
    source ~/simulation_ws/install/setup.bash
    ros2 launch turtlebot3_gazebo main_turtlebot3_lab.launch.xml

2. Launch this project:
    source ~/ros2_ws/install/setup.bash
    ros2 launch wall_follower main.launch.py


How to Run on the Real Robot (The Construct)
-------------------------------------------------------------------
1. Book a session in the Real Robot Lab.
2. Open the rosject when your session time begins.
3. Connect using the Real Robot Lab icon.
4. Move the robot near a wall using the joystick.
5. Run:
    source ~/ros2_ws/install/setup.bash
    ros2 launch wall_follower main.launch.py


Control Logic Summary
-------------------------------------------------------------------
Service "/find_wall":
- Detect nearest wall
- Rotate to face it
- Approach to about 0.30 m distance
- Rotate to position wall on the right side

Wall Following:
- If right distance > 0.30: turn right
- If right distance < 0.20: turn left
- If front distance < 0.50: rotate to avoid collision
- Otherwise, drive forward

Action "/record_odom":
- Records (x,y) every second
- Computes traveled distance as feedback
- Stops recording when robot returns near starting position


Certification
-------------------------------------------------------------------
Completed: ROS2 Basics Python Course
Presented Project Live on YouTube
Certificate Awarded


Author
-------------------------------------------------------------------
Muhammad Umer
Master's in Automation and Electrical Engineering, Aalto University
Focus: Robotics, Autonomous Systems, AI and Machine Learning
