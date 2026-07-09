cmake_minimum_required(VERSION 3.8)
project(subscribe_mqtt)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/waypoints_subscriber.py
  scripts/xoay_subscriber.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
