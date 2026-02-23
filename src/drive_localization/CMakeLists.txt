cmake_minimum_required(VERSION 3.8)
project(drive_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(Eigen3 REQUIRED)
cmake_policy(SET CMP0074 NEW)
find_package(PCL REQUIRED COMPONENTS common kdtree)

add_executable(ekf_localizer_node src/ekf_localizer.cpp)
target_include_directories(ekf_localizer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS})
target_link_libraries(ekf_localizer_node ${PCL_LIBRARIES})
ament_target_dependencies(ekf_localizer_node
  rclcpp sensor_msgs geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs)

add_executable(icp_localizer_node src/icp_localizer.cpp)
target_include_directories(icp_localizer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS})
target_link_libraries(icp_localizer_node ${PCL_LIBRARIES})
ament_target_dependencies(icp_localizer_node
  rclcpp sensor_msgs geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs pcl_conversions pcl_ros)

install(TARGETS ekf_localizer_node icp_localizer_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
