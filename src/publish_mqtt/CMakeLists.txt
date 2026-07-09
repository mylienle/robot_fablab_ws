cmake_minimum_required(VERSION 3.8)
project(publish_mqtt)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(utils REQUIRED)
find_package(tf2 REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(publish_mqtt_node src/publish.cpp)
target_include_directories(publish_mqtt_node PUBLIC include)
ament_target_dependencies(publish_mqtt_node
  rclcpp
  std_msgs
  geometry_msgs
  utils
  tf2
  ament_index_cpp
)
rosidl_get_typesupport_target(cpp_typesupport_target utils "rosidl_typesupport_cpp")
target_link_libraries(publish_mqtt_node "${cpp_typesupport_target}")

install(TARGETS publish_mqtt_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
