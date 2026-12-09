cmake_minimum_required(VERSION 3.22)
project(orb_slam3_ros2 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
include(cmake/OrbSlam3.cmake)

add_executable(slam_node src/slam_node.cpp)
ament_target_dependencies(slam_node
  rclcpp rcl_interfaces builtin_interfaces sensor_msgs geometry_msgs diagnostic_msgs cv_bridge)
target_link_libraries(slam_node orb_slam3_core)
target_compile_options(slam_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS slam_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES "${orb_source}/LICENSE" DESTINATION share/${PROJECT_NAME})
install(FILES "${orb_source}/Thirdparty/DBoW2/LICENSE.txt"
  DESTINATION share/${PROJECT_NAME}/licenses RENAME DBoW2-license.txt)
install(FILES "${orb_source}/Thirdparty/g2o/license-bsd.txt"
  DESTINATION share/${PROJECT_NAME}/licenses RENAME g2o-license.txt)
install(FILES "${orb_source}/Thirdparty/Sophus/LICENSE.txt"
  DESTINATION share/${PROJECT_NAME}/licenses RENAME Sophus-license.txt)
install(FILES third_party/pangolin/LICENCE
  DESTINATION share/${PROJECT_NAME}/licenses RENAME Pangolin-license.txt)
install(FILES "${orb_vocabulary}" DESTINATION share/${PROJECT_NAME}/vocabulary)
install(DIRECTORY "${orb_source}/Examples/" DESTINATION share/${PROJECT_NAME}/settings)

ament_package()
