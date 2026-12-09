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

add_library(orb_slam3_ros_node STATIC src/slam_node.cpp)
target_include_directories(orb_slam3_ros_node PUBLIC src)
ament_target_dependencies(orb_slam3_ros_node
  rclcpp rcl_interfaces builtin_interfaces sensor_msgs geometry_msgs diagnostic_msgs cv_bridge)
target_link_libraries(orb_slam3_ros_node orb_slam3_core)
target_compile_options(orb_slam3_ros_node PRIVATE -Wall -Wextra -Wpedantic)

add_executable(slam_node src/main.cpp)
target_link_libraries(slam_node orb_slam3_ros_node)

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

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest_executable(test_slam_node test/test_slam_node.cpp)
  if(TARGET test_slam_node)
    target_link_libraries(test_slam_node orb_slam3_ros_node)
    target_compile_definitions(test_slam_node PRIVATE
      ORB_TEST_SETTINGS="${orb_source}/Examples" ORB_TEST_VOCABULARY="${orb_vocabulary}")
    # ORB-SLAM3 uses process-wide camera calibration state. Isolate each input mode.
    foreach(test_case IN ITEMS Mono Stereo Rgbd MonoInertial StereoInertial
        Fisheye BundledSettings InvalidSettings ViewerUnavailable)
      set(result "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/${test_case}.gtest.xml")
      ament_add_test(slam_${test_case}
        COMMAND "$<TARGET_FILE:test_slam_node>" "--gtest_filter=*.${test_case}"
          "--gtest_output=xml:${result}"
        RESULT_FILE "${result}"
        OUTPUT_FILE "${CMAKE_CURRENT_BINARY_DIR}/slam_${test_case}.log"
        TIMEOUT 60)
    endforeach()
  endif()
endif()

ament_package()
