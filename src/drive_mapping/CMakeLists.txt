cmake_minimum_required(VERSION 3.8)
project(drive_mapping)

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
find_package(drive_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(Eigen3 REQUIRED)
cmake_policy(SET CMP0074 NEW)
find_package(PCL REQUIRED COMPONENTS common io filters)

add_executable(occupancy_grid_mapper_node src/occupancy_grid_mapper.cpp)
target_include_directories(occupancy_grid_mapper_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(occupancy_grid_mapper_node ${PCL_LIBRARIES})
ament_target_dependencies(occupancy_grid_mapper_node
  rclcpp sensor_msgs geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs drive_msgs pcl_conversions pcl_ros)

add_executable(map_loader_node src/map_loader.cpp)
target_include_directories(map_loader_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(map_loader_node ${PCL_LIBRARIES})
ament_target_dependencies(map_loader_node
  rclcpp nav_msgs sensor_msgs pcl_conversions pcl_ros)

install(TARGETS occupancy_grid_mapper_node map_loader_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
