cmake_minimum_required(VERSION 3.10)
project(goal_approach_controller)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_theta_star_planner REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED src/goal_approach_controller.cpp src/exact_goal_planner.cpp src/goal_blocked_progress_checker.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs nav_msgs nav2_core nav2_msgs nav2_costmap_2d nav2_util nav2_theta_star_planner pluginlib
  rclcpp rclcpp_lifecycle std_msgs tf2 tf2_ros)

pluginlib_export_plugin_description_file(nav2_core goal_approach_controller_plugin.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_approach_speed test/test_approach_speed.cpp)
  target_include_directories(test_approach_speed PRIVATE include)
  ament_target_dependencies(test_approach_speed geometry_msgs)
  ament_add_gtest(test_exact_endpoint test/test_exact_endpoint.cpp)
  target_include_directories(test_exact_endpoint PRIVATE include)
  ament_target_dependencies(test_exact_endpoint nav_msgs nav2_costmap_2d)
endif()

ament_package()
