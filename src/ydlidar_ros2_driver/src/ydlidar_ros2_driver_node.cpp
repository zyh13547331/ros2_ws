/*
 *  YDLIDAR SYSTEM
 *  YDLIDAR ROS 2 Node
 *
 *  Copyright 2017 - 2020 EAI TEAM
 *  http://www.eaibot.com
 *
 */

#ifdef _MSC_VER
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#endif

#include "src/CYdLidar.h"
#include <math.h>
#include <chrono>
#include <algorithm>
#include <limits>
#include <iostream>
#include <memory>
#include "sensor_msgs/msg/point_cloud.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time_source.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_srvs/srv/empty.hpp"
#include <vector>
#include <iostream>
#include <string>
#include <thread>
#include <signal.h>

#define ROS2Verision "1.0.1"

// 启动扫描并确认真的有数据出来。
//
// 【2026-12-09 实测】X4 上电后第一次 turnOn() 经常“成功”但电机没转：
//   Successed to start scan mode, Elapsed time 4565 ms
//   timeout count: 1 / 2 / 1 / 2
//   Failed to turn on the Lidar, because the lidar is [Device is not open]
// 然后节点 return 0 干净退出，launch 认为“正常结束”不会重起，
// 于是 /scan 的 publisher 数变成 0，costmap/slam_toolbox 全部空等，
// 网页上只显示“雷达 —”，看不出是雷达死了。
//
// 手工验证过：DTR 拉高 → 等 1s → 发 STOP(A5 65) → 等 1s → 发 START(A5 60)
// 立刻出流（182 字节的欢迎包 → 6 秒 72930 字节的扫描帧）。
// 也就是命令本身没错，是**时序**问题：turnOn 发得太早。
// 所以这里按“turnOn → 等首帧 → 失败就 turnOff 再来”重试，
// 重试仍失败就以非 0 退出，交给 launch 的 respawn 兜底。
static bool start_scan_with_retry(
  CYdLidar & laser, const rclcpp::Node::SharedPtr & node, int attempts)
{
  for (int i = 1; i <= attempts && rclcpp::ok(); i++) {
    if (!laser.turnOn()) {
      RCLCPP_WARN(node->get_logger(),
        "[YDLIDAR] turnOn 失败（第 %d/%d 次）：%s",
        i, attempts, laser.DescribeError());
    } else {
      // turnOn 返回 true 不代表电机真的转了，必须等到第一帧算数的扫描数据。
      LaserScan probe_scan;
      const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(6);
      while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (laser.doProcessSimple(probe_scan)) {
          RCLCPP_INFO(node->get_logger(),
            "[YDLIDAR] 扫描已启动，收到首帧（第 %d/%d 次）", i, attempts);
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      RCLCPP_WARN(node->get_logger(),
        "[YDLIDAR] turnOn 返回成功但 6s 内没有扫描帧（第 %d/%d 次），"
        "重新拉一次", i, attempts);
      laser.turnOff();
    }
    if (i < attempts) {
      // 给电机/LDO 一点恢复时间，立刻重发往往还是同样失败
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
  return false;
}


int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("ydlidar_ros2_driver_node");

  RCLCPP_INFO(node->get_logger(), "[YDLIDAR INFO] Current ROS Driver Version: %s\n", ((std::string)ROS2Verision).c_str());

  CYdLidar laser;
  std::string str_optvalue = "/dev/ydlidar";
  node->declare_parameter("port", str_optvalue);
  node->get_parameter("port", str_optvalue);
  ///lidar port
  laser.setlidaropt(LidarPropSerialPort, str_optvalue.c_str(), str_optvalue.size());

  ///ignore array
  str_optvalue = "";
  node->declare_parameter("ignore_array", str_optvalue);
  node->get_parameter("ignore_array", str_optvalue);
  laser.setlidaropt(LidarPropIgnoreArray, str_optvalue.c_str(), str_optvalue.size());

  std::string frame_id = "laser_frame";
  node->declare_parameter("frame_id", frame_id);
  node->get_parameter("frame_id", frame_id);

  //////////////////////int property/////////////////
  /// lidar baudrate
  int optval = 230400;
  node->declare_parameter("baudrate", optval);
  node->get_parameter("baudrate", optval);
  laser.setlidaropt(LidarPropSerialBaudrate, &optval, sizeof(int));
  /// tof lidar
  optval = TYPE_TRIANGLE;
  node->declare_parameter("lidar_type", optval);
  node->get_parameter("lidar_type", optval);
  laser.setlidaropt(LidarPropLidarType, &optval, sizeof(int));
  /// device type
  optval = YDLIDAR_TYPE_SERIAL;
  node->declare_parameter("device_type", optval);
  node->get_parameter("device_type", optval);
  laser.setlidaropt(LidarPropDeviceType, &optval, sizeof(int));
  /// sample rate
  optval = 9;
  node->declare_parameter("sample_rate", optval);
  node->get_parameter("sample_rate", optval);
  laser.setlidaropt(LidarPropSampleRate, &optval, sizeof(int));
  /// abnormal count
  optval = 4;
  node->declare_parameter("abnormal_check_count", optval);
  node->get_parameter("abnormal_check_count", optval);
  laser.setlidaropt(LidarPropAbnormalCheckCount, &optval, sizeof(int));

  /// Intenstiy bit count
  optval = 0;
  node->declare_parameter("intensity_bit", optval);
  node->get_parameter("intensity_bit", optval);
  laser.setlidaropt(LidarPropIntenstiyBit, &optval, sizeof(int));
     
  //////////////////////bool property/////////////////
  /// fixed angle resolution
  bool b_optvalue = false;
  node->declare_parameter("fixed_resolution", b_optvalue);
  node->get_parameter("fixed_resolution", b_optvalue);
  laser.setlidaropt(LidarPropFixedResolution, &b_optvalue, sizeof(bool));
  /// 时间戳模式：start（默认）/ center。切建图后端时需要跟着变，见下方发布处的注释。
  std::string s_stampmode = "start";
  node->declare_parameter("stamp_mode", s_stampmode);
  node->get_parameter("stamp_mode", s_stampmode);
  /// rotate 180
  b_optvalue = true;
  node->declare_parameter("reversion", b_optvalue);
  node->get_parameter("reversion", b_optvalue);
  laser.setlidaropt(LidarPropReversion, &b_optvalue, sizeof(bool));
  /// Counterclockwise
  b_optvalue = true;
  node->declare_parameter("inverted", b_optvalue);
  node->get_parameter("inverted", b_optvalue);
  laser.setlidaropt(LidarPropInverted, &b_optvalue, sizeof(bool));
  b_optvalue = true;
  node->declare_parameter("auto_reconnect", b_optvalue);
  node->get_parameter("auto_reconnect", b_optvalue);
  laser.setlidaropt(LidarPropAutoReconnect, &b_optvalue, sizeof(bool));
  /// one-way communication
  b_optvalue = false;
  node->declare_parameter("isSingleChannel", b_optvalue);
  node->get_parameter("isSingleChannel", b_optvalue);
  laser.setlidaropt(LidarPropSingleChannel, &b_optvalue, sizeof(bool));
  /// intensity
  b_optvalue = false;
  node->declare_parameter("intensity", b_optvalue);
  node->get_parameter("intensity", b_optvalue);
  laser.setlidaropt(LidarPropIntenstiy, &b_optvalue, sizeof(bool));
  /// Motor DTR
  b_optvalue = false;
  node->declare_parameter("support_motor_dtr", b_optvalue);
  node->get_parameter("support_motor_dtr", b_optvalue);
  laser.setlidaropt(LidarPropSupportMotorDtrCtrl, &b_optvalue, sizeof(bool));
  /// auto intensity
  /// 三角雷达(X4等)的强度位是固定的(见 intensity_bit)，这里必须关闭自动识别：
  /// 开着的话一旦连续2个包校验失败，SDK 就会翻转强度位(16->8->0->16...)，
  /// 而强度位是参与校验和计算的，翻转后反而必然继续错，形成永不恢复的自毁循环。
  b_optvalue = false;
  node->declare_parameter("auto_intensity", b_optvalue);
  node->get_parameter("auto_intensity", b_optvalue);
  // setAutoIntensity() 是 YDLidar-SDK 1.2.x 才有的接口；当前 SDK 1.1.21 不存在该功能，
  // 即“自动强度位识别”默认就是关闭的，与这里 auto_intensity=false 的语义一致。
  // laser.setAutoIntensity(b_optvalue);
  //是否启用调试
  b_optvalue = false;
  node->declare_parameter("debug", b_optvalue);
  node->get_parameter("debug", b_optvalue);
  // laser.setEnableDebug(b_optvalue);   // 同上，SDK 1.2.x 才有

  //////////////////////float property/////////////////
  /// unit: °
  float f_optvalue = 180.0f;
  node->declare_parameter("angle_max", f_optvalue);
  node->get_parameter("angle_max", f_optvalue);
  laser.setlidaropt(LidarPropMaxAngle, &f_optvalue, sizeof(float));
  f_optvalue = -180.0f;
  node->declare_parameter("angle_min", f_optvalue);
  node->get_parameter("angle_min", f_optvalue);
  laser.setlidaropt(LidarPropMinAngle, &f_optvalue, sizeof(float));
  /// unit: m
  f_optvalue = 64.f;
  node->declare_parameter("range_max", f_optvalue);
  node->get_parameter("range_max", f_optvalue);
  laser.setlidaropt(LidarPropMaxRange, &f_optvalue, sizeof(float));
  f_optvalue = 0.1f;
  node->declare_parameter("range_min", f_optvalue);
  node->get_parameter("range_min", f_optvalue);
  laser.setlidaropt(LidarPropMinRange, &f_optvalue, sizeof(float));
  /// unit: Hz
  f_optvalue = 10.f;
  node->declare_parameter("frequency", f_optvalue);
  node->get_parameter("frequency", f_optvalue);
  laser.setlidaropt(LidarPropScanFrequency, &f_optvalue, sizeof(float));

  bool invalid_range_is_inf = false;
  node->declare_parameter("invalid_range_is_inf", invalid_range_is_inf);
  node->get_parameter("invalid_range_is_inf", invalid_range_is_inf);


  bool ret = laser.initialize();
  if (ret) 
  {
    //设置GS工作模式（非GS雷达请无视该代码）
    int i_v = 0;
    node->declare_parameter("m1_mode", i_v);
    node->get_parameter("m1_mode", i_v);
    laser.setWorkMode(i_v, 0x01);
    i_v = 0;
    node->declare_parameter("m2_mode", i_v);
    node->get_parameter("m2_mode", i_v);
    laser.setWorkMode(i_v, 0x02);
    i_v = 1;
    node->declare_parameter("m3_mode", i_v);
    node->get_parameter("m3_mode", i_v);
    laser.setWorkMode(i_v, 0x04);
    //启动扫描（带重试，见 start_scan_with_retry 的注释）
    ret = start_scan_with_retry(laser, node, 3);
  } 
  else 
  {
    RCLCPP_ERROR(node->get_logger(), "%s\n", laser.DescribeError());
  }

  // 启不起来就明确以非 0 退出：
  // launch 的 respawn 只在进程“死掉”时有意义，而原来这条路径 return 0，
  // 上层完全看不出雷达已经死了（本次故障就是这样：栈 active、雷达没了）。
  if (!ret) {
    RCLCPP_ERROR(node->get_logger(),
      "[YDLIDAR] 雷达启动失败，退出（期望由 launch respawn 重试）");
    laser.turnOff();
    laser.disconnecting();
    rclcpp::shutdown();
    return 1;
  }

  auto laser_pub = node->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
  auto pc_pub = node->create_publisher<sensor_msgs::msg::PointCloud>("point_cloud", rclcpp::SensorDataQoS());
  
  // 这两个 service 回调的参数由 ROS 2 传入但用不上。
  // 去掉参数名而不是用 [[maybe_unused]]——本包是 C++14，该属性是 C++17 的，
  // 用了可能刷出 -Wattributes。匿名参数在 C++11 起就合法。
  auto stop_scan_service =
    [&laser](const std::shared_ptr<rmw_request_id_t>,
  const std::shared_ptr<std_srvs::srv::Empty::Request>,
  std::shared_ptr<std_srvs::srv::Empty::Response>) -> bool
  {
    return laser.turnOff();
  };

  auto stop_service = node->create_service<std_srvs::srv::Empty>("stop_scan",stop_scan_service);

  auto start_scan_service =
    [&laser](const std::shared_ptr<rmw_request_id_t>,
  const std::shared_ptr<std_srvs::srv::Empty::Request>,
  std::shared_ptr<std_srvs::srv::Empty::Response>) -> bool
  {
    return laser.turnOn();
  };

  auto start_service = node->create_service<std_srvs::srv::Empty>("start_scan",start_scan_service);

  rclcpp::WallRate loop_rate(20);

  while (ret && rclcpp::ok()) {

    LaserScan scan;//

    if (laser.doProcessSimple(scan)) {

      auto scan_msg = std::make_shared<sensor_msgs::msg::LaserScan>();
      auto pc_msg = std::make_shared<sensor_msgs::msg::PointCloud>();

      // header.stamp 的处理方式由 stamp_mode 参数决定，launch 会按建图后端自动切换：
      //
      //   start（默认）—— sensor_msgs 约定：第 i 个点的时刻 = stamp + i*time_increment。
      //     Cartographer 的 num_subdivisions_per_laser_scan 就靠这个递推式反算每个点
      //     的时间再逐片补位姿，**必须**是帧起始。若整体改成帧中心，后半帧点会落在
      //     “未来”，TF 查不到就阻塞等待，等回来时后续点已过期被丢弃
      //     （日志 "Dropped N earlier points"），同时把 CPU 吃满。
      //
      //   center —— 整帧中心时刻。只适合 slam_toolbox：它把一帧当一个刚体位姿插入，
      //     用起始时刻等于让位姿超前半帧，车在转时每帧被统一拧一个角度，叠出重影。
      if (s_stampmode == "center") {
        double half = (scan.config.scan_time > 0.0) ? scan.config.scan_time * 0.5 : 0.0;
        scan_msg->header.stamp = node->now() - rclcpp::Duration::from_seconds(half);
      } else {
        scan_msg->header.stamp.sec = RCL_NS_TO_S(scan.stamp);
        scan_msg->header.stamp.nanosec = scan.stamp - RCL_S_TO_NS(scan_msg->header.stamp.sec);
      }
      scan_msg->header.frame_id = frame_id;
      pc_msg->header = scan_msg->header;
      scan_msg->angle_min = scan.config.min_angle;
      scan_msg->angle_max = scan.config.max_angle;
      scan_msg->angle_increment = scan.config.angle_increment;
      scan_msg->scan_time = scan.config.scan_time;
      scan_msg->time_increment = scan.config.time_increment;
      scan_msg->range_min = scan.config.min_range;
      scan_msg->range_max = scan.config.max_range;
      
      int size = (scan.config.max_angle - scan.config.min_angle)/ scan.config.angle_increment + 1;
      scan_msg->ranges.resize(size);
      scan_msg->intensities.resize(size);
      // resize() 会把新元素值初始化成 0.0f，而下面只给“收到有效点”的 bin 赋值。
      // 于是没有回波的 bin（本雷达实测约 34%）发出去就是 0.0，而 range_min=0.1，
      // 下游（nav2 的 laser 投影 / cartographer）会把它当作“非法距离”直接丢掉，
      // 等于把“这个方向什么都没有”的证据全部扔掉 →
      // 局部代价地图里一旦标出鬼影就再也清不掉，只能等 rolling window 滚出去。
      //
      // invalid_range_is_inf=true 时改成填 inf：
      //   nav2     —— inf_is_valid: true 会让 ObstacleLayer 走
      //                laserScanValidInfCallback，把 inf 换成 range_max，
      //                于是这些射线能按 raytrace_max_range 正常清除。
      //   cartographer —— 它按 range < min_range || range > max_range 过滤，
      //                inf 和 0.0 一样被跳过，建图行为不变。
      // 想回退就把 params/X4.yaml 里 invalid_range_is_inf 改回 false。
      if (invalid_range_is_inf) {
        std::fill(scan_msg->ranges.begin(), scan_msg->ranges.end(),
                  std::numeric_limits<float>::infinity());
      }

      pc_msg->channels.resize(2);
      int idx_intensity = 0;
      pc_msg->channels[idx_intensity].name = "intensities";
      int idx_timestamp = 1;
      pc_msg->channels[idx_timestamp].name = "stamps";

      for(size_t i=0; i < scan.points.size(); i++) {
        int index = std::ceil((scan.points[i].angle - scan.config.min_angle)/scan.config.angle_increment);
        if(index >=0 && index < size) {
	  if (scan.points[i].range >= scan.config.min_range) {
            scan_msg->ranges[index] = scan.points[i].range;
            scan_msg->intensities[index] = scan.points[i].intensity;
	  }
        }

	if (scan.points[i].range >= scan.config.min_range &&
             scan.points[i].range <= scan.config.max_range) {
          geometry_msgs::msg::Point32 point;
          point.x = scan.points[i].range * cos(scan.points[i].angle);
          point.y = scan.points[i].range * sin(scan.points[i].angle);
          point.z = 0.0;
          pc_msg->points.push_back(point);
          pc_msg->channels[idx_intensity].values.push_back(scan.points[i].intensity);
          pc_msg->channels[idx_timestamp].values.push_back(i * scan.config.time_increment);
        }

      }

      laser_pub->publish(*scan_msg);
      pc_pub->publish(*pc_msg);

    } else {
      RCLCPP_ERROR(node->get_logger(), "Failed to get scan");
    }
    if(!rclcpp::ok()) {
      break;
    }
    rclcpp::spin_some(node);
    loop_rate.sleep();
  }


  RCLCPP_INFO(node->get_logger(), "[YDLIDAR INFO] Now YDLIDAR is stopping .......");
  laser.turnOff();
  laser.disconnecting();
  rclcpp::shutdown();

  return 0;
}
