cmake_minimum_required(VERSION 3.8)
project(px4_offboard)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(offboard_mission src/offboard_mission.cpp)
target_compile_features(offboard_mission PUBLIC cxx_std_17)
ament_target_dependencies(offboard_mission rclcpp px4_msgs std_srvs)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(offboard_mission PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(TARGETS offboard_mission DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()
