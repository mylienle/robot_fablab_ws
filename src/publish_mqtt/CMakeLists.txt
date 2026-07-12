cmake_minimum_required(VERSION 3.8)
project(publish_mqtt)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/publish_mqtt_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
