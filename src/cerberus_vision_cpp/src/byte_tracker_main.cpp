#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cerberus_vision_cpp/byte_tracker_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cerberus_vision_cpp::ByteTrackerNode>(
    rclcpp::NodeOptions()));
  rclcpp::shutdown();
  return 0;
}