cmake_minimum_required(VERSION 3.8)
project(px4_ego_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(px4_odom_to_planner src/px4_odom_to_planner.cpp)
target_compile_features(px4_odom_to_planner PUBLIC cxx_std_17)
ament_target_dependencies(px4_odom_to_planner
  rclcpp px4_msgs nav_msgs geometry_msgs tf2_ros)
target_link_libraries(px4_odom_to_planner Eigen3::Eigen)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(px4_odom_to_planner PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(ego_offboard_tracker src/ego_offboard_tracker.cpp)
target_compile_features(ego_offboard_tracker PUBLIC cxx_std_17)
ament_target_dependencies(ego_offboard_tracker
  rclcpp px4_msgs quadrotor_msgs std_srvs)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ego_offboard_tracker PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(TARGETS px4_odom_to_planner ego_offboard_tracker
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
