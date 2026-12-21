cmake_minimum_required(VERSION 3.16)
project(pb_minimum_snap_smoother)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_BUILD_TYPE Release)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(OsqpEigen REQUIRED)

add_library(pb_minimum_snap_smoother SHARED
  src/minimum_snap_smoother.cpp
  vendor/tdt_nav_kit/minimumSnap.cpp
  vendor/tdt_nav_kit/sfcSquare.cpp
)
target_include_directories(pb_minimum_snap_smoother PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/tdt_nav_kit
  ${EIGEN3_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/vendor/tdt_nav_kit/../tdt_nav_kit
)
target_compile_definitions(pb_minimum_snap_smoother PUBLIC
  OSQP_EIGEN_OSQP_IS_V1
  OSQP_EIGEN_OSQP_IS_V1_FINAL
)
ament_target_dependencies(pb_minimum_snap_smoother
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util
  nav_msgs geometry_msgs pluginlib tf2_ros
)
target_link_libraries(pb_minimum_snap_smoother OsqpEigen::OsqpEigen)
install(TARGETS pb_minimum_snap_smoother
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(FILES pb_minimum_snap_smoother_plugin.xml DESTINATION share/pb_minimum_snap_smoother)
pluginlib_export_plugin_description_file(nav2_core pb_minimum_snap_smoother_plugin.xml)
ament_export_libraries(pb_minimum_snap_smoother)
ament_package()
