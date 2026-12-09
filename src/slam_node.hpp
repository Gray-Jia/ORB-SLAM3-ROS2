#pragma once

#include <rclcpp/rclcpp.hpp>

namespace orb_slam3_ros2
{
rclcpp::Node::SharedPtr make_slam_node(const rclcpp::NodeOptions & options);
int run_slam_node(int argc, char * argv[]);
}  // namespace orb_slam3_ros2
