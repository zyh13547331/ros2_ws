// 可执行入口：只负责 ROS 初始化、信号处理、优雅退出。
//
// 单独一个文件的理由：节点类不关心信号；main 不关心跟随逻辑。
// 停机时要发零速（车不能带着最后的速度继续走），这一步必须在
// node 还活着的时候做。
#include <csignal>
#include <memory>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "cerberus_follow_cpp/follow_person_node.hpp"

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
    auto node = std::make_shared<cerberus_follow_cpp::FollowPersonNode>(
      rclcpp::NodeOptions());
    rclcpp::spin(node);
    // 停机：撤目标 + 停速。
    // rclcpp 的 spin 收到 SIGINT 后会自行 shutdown context，此时 publish
    // 会撞「context is invalid」。publish_velocity 里已经判了 rclcpp::ok()，
    // 所以这里调用是安全的空操作。
    node->shutdown_follow();
  } catch (const std::exception & e) {
    fprintf(stderr, "follow_person 异常退出：%s\n", e.what());
    rc = 1;
  }

  rclcpp::shutdown();
  return rc;
}