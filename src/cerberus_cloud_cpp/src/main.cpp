// 可执行入口：ROS 初始化 + 信号处理。
#include <signal.h>

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cerberus_cloud_cpp/cloud_gateway_node.hpp"

namespace
{
void on_sig(int) {rclcpp::shutdown();}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  signal(SIGINT, on_sig);
  signal(SIGTERM, on_sig);

  auto node = std::make_shared<cerberus_cloud_cpp::CloudGatewayNode>(
    rclcpp::NodeOptions());
  if (rclcpp::ok()) {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
