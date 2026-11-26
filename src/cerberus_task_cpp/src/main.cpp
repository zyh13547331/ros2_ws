// 可执行入口：ROS 初始化、信号处理、退出前发一帧零速。
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cerberus_task_cpp/mode_manager_node.hpp"

namespace
{
void on_sig(int) {rclcpp::shutdown();}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::signal(SIGINT, on_sig);
  std::signal(SIGTERM, on_sig);

  int rc = 0;
  try {
    auto node = std::make_shared<cerberus_task_cpp::ModeManagerNode>(
      rclcpp::NodeOptions());
    rclcpp::spin(node);
    // 退出前把底盘松开。spin 收到 SIGINT 后 context 已 shutdown，
    // shutdown_publish_zero() 里判了 rclcpp::ok()，所以这里是安全空操作。
    node->shutdown_publish_zero();
  } catch (const std::exception & e) {
    std::fprintf(stderr, "mode_manager 异常退出：%s\n", e.what());
    rc = 1;
  }

  rclcpp::shutdown();
  return rc;
}