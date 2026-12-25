cmake_minimum_required(VERSION 3.8)
project(sentry_decision)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(sentry_decision_msgs REQUIRED)

add_executable(sentry_decision_node
  src/sentry_decision_node.cpp
  src/bt_nodes.cpp
  src/region_map.cpp
  src/waypoints.cpp
)

target_include_directories(sentry_decision_node PRIVATE
  include
  ${behaviortree_cpp_INCLUDE_DIRS}
)

ament_target_dependencies(sentry_decision_node
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  ament_index_cpp
  sentry_decision_msgs
)

target_link_libraries(sentry_decision_node
  ${behaviortree_cpp_LIBRARIES}
  yaml-cpp
)

install(TARGETS sentry_decision_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  behavior_trees
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
