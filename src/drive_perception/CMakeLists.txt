cmake_minimum_required(VERSION 3.8)
project(drive_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(drive_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
cmake_policy(SET CMP0074 NEW)
find_package(PCL REQUIRED COMPONENTS common kdtree)

add_executable(obstacle_detector_node src/obstacle_detector.cpp)
target_include_directories(obstacle_detector_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(obstacle_detector_node ${PCL_LIBRARIES})
ament_target_dependencies(obstacle_detector_node
  rclcpp sensor_msgs geometry_msgs visualization_msgs drive_msgs pcl_conversions pcl_ros)

install(TARGETS obstacle_detector_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
