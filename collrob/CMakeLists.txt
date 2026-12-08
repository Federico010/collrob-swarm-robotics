cmake_minimum_required(VERSION 3.8)
project(collrob)

# Warnings
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(ros_gz_sim REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY control
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY sensors
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY robot_body
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

install(
  PROGRAMS
    control/main.py
    control/swarm_runner.py
    sensors/collision_avoidance.py
    sensors/move.py
    sensors/wall_follower.py
    sensors/cleaning_robot.py
    sensors/swarm_robot.py
  DESTINATION lib/${PROJECT_NAME}
)

# Package export
ament_package()
