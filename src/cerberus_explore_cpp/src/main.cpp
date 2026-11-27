#include <cstring>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cerberus_explore_cpp/explore_node.hpp"

namespace cerberus_explore_cpp
{
int runSelftest();
}  // namespace cerberus_explore_cpp

int main(int argc, char ** argv)
{
  // 车下自检：不需要 ROS、不需要机器人，跑合成地图用例。
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--selftest") == 0) {
      return cerberus_explore_cpp::runSelftest();
    }
  }

  rclcpp::init(argc, argv);
  auto node = std::make_shared<cerberus_explore_cpp::ExploreNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
