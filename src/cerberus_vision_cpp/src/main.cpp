#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"

// 在独立节点工厂中构造视觉节点，入口负责 ROS 生命周期与异常退出码。
std::shared_ptr<rclcpp::Node> make_vision_node();

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = make_vision_node();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("cerberus_vision_cpp"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
