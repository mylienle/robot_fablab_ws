cmake_minimum_required(VERSION 3.8)
project(robot_fablab)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/fake_robot_sim.py
  scripts/set_initial_pose.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch maps rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
