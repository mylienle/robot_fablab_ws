cmake_minimum_required(VERSION 3.8)
project(guidance_node)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/guidance_node.py
  scripts/pid.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
