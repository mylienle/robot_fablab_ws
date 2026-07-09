cmake_minimum_required(VERSION 3.8)
project(guidance_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(utils REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(guidance_node src/guidance_node.cpp src/PID.cpp)
target_include_directories(guidance_node PUBLIC include)
ament_target_dependencies(guidance_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  utils
  ament_index_cpp
)
rosidl_get_typesupport_target(cpp_typesupport_target utils "rosidl_typesupport_cpp")
target_link_libraries(guidance_node "${cpp_typesupport_target}")

install(TARGETS guidance_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
