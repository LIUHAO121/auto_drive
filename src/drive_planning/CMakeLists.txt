cmake_minimum_required(VERSION 3.8)
project(drive_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(drive_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

add_executable(global_planner_node src/global_planner.cpp)
target_include_directories(global_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(global_planner_node
  rclcpp geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs drive_msgs visualization_msgs)

add_executable(local_planner_node src/local_planner.cpp)
target_include_directories(local_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
ament_target_dependencies(local_planner_node
  rclcpp geometry_msgs sensor_msgs nav_msgs tf2_ros tf2_geometry_msgs drive_msgs visualization_msgs pcl_conversions)
target_link_libraries(local_planner_node ${PCL_LIBRARIES})

install(TARGETS global_planner_node local_planner_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
