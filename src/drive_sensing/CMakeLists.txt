cmake_minimum_required(VERSION 3.8)
project(drive_sensing)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
cmake_policy(SET CMP0074 NEW)
find_package(PCL REQUIRED COMPONENTS common filters)

add_executable(pointcloud_preprocessor_node src/pointcloud_preprocessor.cpp)
target_include_directories(pointcloud_preprocessor_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(pointcloud_preprocessor_node ${PCL_LIBRARIES})
ament_target_dependencies(pointcloud_preprocessor_node
  rclcpp sensor_msgs pcl_conversions pcl_ros tf2_ros tf2_sensor_msgs)

install(TARGETS pointcloud_preprocessor_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
