cmake_minimum_required(VERSION 3.8)
project(mqtt_bridge)

find_package(ament_cmake REQUIRED)

install(DIRECTORY scripts/
  DESTINATION share/${PROJECT_NAME}/scripts
  USE_SOURCE_PERMISSIONS
  FILES_MATCHING PATTERN "*.py"
)

ament_package()
