cmake_minimum_required(VERSION 3.8)
project(wall_follower)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

# Generate the custom interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/FindWall.srv"
  "action/OdomRecord.action"
  DEPENDENCIES geometry_msgs
)

# Install Python nodes as suffix-less executables (ensure scripts have #!/usr/bin/env python3 and +x)
install(PROGRAMS wall_follower/wall_finder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME wall_finder
)
install(PROGRAMS wall_follower/wall_following.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME wall_following
)
install(PROGRAMS wall_follower/odom_recorder.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME odom_recorder
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Export runtime deps for generated interfaces
ament_export_dependencies(rosidl_default_runtime geometry_msgs)

ament_package()
