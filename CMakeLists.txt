cmake_minimum_required(VERSION 3.5)
project(bridge_mapping)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

find_package(PCL REQUIRED COMPONENTS io filters)
find_package(pcl_conversions REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

add_executable(gps_imu_pose_broadcaster
  src/gps_imu_pose_broadcaster.cpp)
ament_target_dependencies(gps_imu_pose_broadcaster
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
)

add_executable(bridge_mapper
  src/bridge_mapper_node.cpp)
ament_target_dependencies(bridge_mapper
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
  pcl_conversions
)

target_link_libraries(bridge_mapper
  ${PCL_LIBRARIES}
)

install(TARGETS
  gps_imu_pose_broadcaster
  bridge_mapper
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
