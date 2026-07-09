cmake_minimum_required(VERSION 3.8)
project(robot_fablab)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(set_initial_pose src/set_initial_pose.cpp)
ament_target_dependencies(set_initial_pose rclcpp geometry_msgs ament_index_cpp)
target_link_libraries(set_initial_pose yaml-cpp)

install(TARGETS set_initial_pose
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/fake_robot_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch maps rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
