cmake_minimum_required(VERSION 3.8)
project(obstacle_detection)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/lidar_detection.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
