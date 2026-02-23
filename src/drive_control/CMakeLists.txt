cmake_minimum_required(VERSION 3.8)
project(drive_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(drive_msgs REQUIRED)

add_executable(pure_pursuit_node src/pure_pursuit.cpp)
target_include_directories(pure_pursuit_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(pure_pursuit_node
  rclcpp geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs drive_msgs)

add_executable(vehicle_interface_node src/vehicle_interface.cpp)
target_include_directories(vehicle_interface_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(vehicle_interface_node
  rclcpp geometry_msgs nav_msgs tf2_ros tf2_geometry_msgs drive_msgs)

install(TARGETS pure_pursuit_node vehicle_interface_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
