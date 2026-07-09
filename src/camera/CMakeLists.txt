cmake_minimum_required(VERSION 3.8)
project(camera)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  src/camera_server.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
