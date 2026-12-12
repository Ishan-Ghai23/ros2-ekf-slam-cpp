cmake_minimum_required(VERSION 3.8)
project(cpp_pubsub)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(talker src/publisher_lambda_function.cpp)
ament_target_dependencies(talker rclcpp std_msgs)


add_executable(listener src/subscriber_lambda_function.cpp)
ament_target_dependencies(listener rclcpp std_msgs)


add_executable(odom_data src/collect_odom.cpp)
ament_target_dependencies(odom_data rclcpp std_msgs nav_msgs tf2 tf2_geometry_msgs)

add_executable(lidar_data src/collect_lidar.cpp)
ament_target_dependencies(lidar_data rclcpp std_msgs nav_msgs tf2 tf2_geometry_msgs sensor_msgs geometry_msgs)

add_executable(ekf src/EKF.CPP)
ament_target_dependencies(ekf rclcpp std_msgs nav_msgs tf2 tf2_geometry_msgs sensor_msgs geometry_msgs)
add_executable(collect src/collect_land.cpp)
ament_target_dependencies(collect rclcpp std_msgs nav_msgs tf2 tf2_geometry_msgs sensor_msgs geometry_msgs)

install(TARGETS
  talker
  listener
  odom_data 
  lidar_data
  ekf
  collect

  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch urdf
  DESTINATION share/${PROJECT_NAME}
)
ament_package()

install(
  DIRECTORY worlds
  DESTINATION share/${PROJECT_NAME}
)