cmake_minimum_required(VERSION 3.8)
project(cmd_vel)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(utils REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(can_node src/can_node.cpp src/wheel_odometry.cpp)
target_include_directories(can_node PUBLIC include)
ament_target_dependencies(can_node
  rclcpp
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
  utils
  ament_index_cpp
)
rosidl_get_typesupport_target(cpp_typesupport_target utils "rosidl_typesupport_cpp")
target_link_libraries(can_node "${cpp_typesupport_target}")

install(TARGETS can_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
