cmake_minimum_required(VERSION 3.8)
project(cmd_vel)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/can_node.py
  scripts/waveshare_can.py
  scripts/wheel_odometry.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
