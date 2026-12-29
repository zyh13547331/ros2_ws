// 底盘驱动节点（C++ 版，1:1 移植自 cerberus_chassis/{chassis_driver,serial_link,
// x5_protocol,odom_integrator,publishers,safety,velocity_intent,diagnostics,
// seq_recovery,down_seq}.py）。
//
// 为什么移植：Python 版每条消息都要序列化 + DDS 拷贝，上行 100Hz 时底盘进程
// 实测独占整机 29% CPU，3 核板子被压到 load 20+，EKF/Nav2 因此丢帧。降频只能
// 掩盖问题，C++ 版把这条链路的固定开销降到 2% 量级。
//
// 对外契约与 Python 版完全一致（launch/参数文件/下游节点都不用改）：
//   订阅 cmd_vel           发布 odom、imu、gps/fix、ultrasonic/{left,center,right}、
//                          battery_state、diagnostics、TF odom->base_footprint
//   服务 chassis/estop (SetBool)、chassis/clear_fault (Trigger)
#include <fcntl.h>
#include <termios.h>
//
// 【文件组织】本文件只保留节点本体（参数声明、订阅/发布/服务装配、定时器、
// 上行帧到各模块的分发）。具体逻辑已按职责拆到 include/cerberus_chassis_cpp/：
//   down_seq.hpp        跨会话下行序号（重放保护）
//   serial_link.hpp     串口字节层 + 协议层
//   odom_integrator.hpp 差速里程计积分与滤波
//   safety_manager.hpp  使能/急停/清故障锁存
//   velocity_intent.hpp cmd_vel -> 轮速意图（解算/限幅/看门狗/死区）
//   seq_recovery.hpp    下行序号被判旧时的自恢复
//   publishers.hpp      上行帧 -> imu/gps/battery/ultrasonic
//   diagnostics.hpp     1Hz 诊断聚合
//   rate_gate.hpp       降频发布节拍门
//   util.hpp            mono()/fmt_* 小工具

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// 拆分后的模块（每个文件只负责一件事，见各自文件头注释）
#include "cerberus_chassis_cpp/diagnostics.hpp"
#include "cerberus_chassis_cpp/down_seq.hpp"
#include "cerberus_chassis_cpp/odom_integrator.hpp"
#include "cerberus_chassis_cpp/protocol.hpp"
#include "cerberus_chassis_cpp/publishers.hpp"
#include "cerberus_chassis_cpp/rate_gate.hpp"
#include "cerberus_chassis_cpp/safety_manager.hpp"
#include "cerberus_chassis_cpp/seq_recovery.hpp"
#include "cerberus_chassis_cpp/serial_link.hpp"
#include "cerberus_chassis_cpp/util.hpp"
#include "cerberus_chassis_cpp/velocity_intent.hpp"
// 三项增强的影子模块（默认只算不生效，见各自文件头注释）
#include "cerberus_chassis_cpp/deadband_estimator.hpp"
#include "cerberus_chassis_cpp/odom_dither_smoother.hpp"
#include "cerberus_chassis_cpp/thermal_dither_scheduler.hpp"

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

using namespace cerberus_chassis_cpp;  // NOLINT(build/namespaces)
using namespace std::chrono_literals;

namespace
{

class ChassisDriver : public rclcpp::Node
{
public:
  ChassisDriver()
  : rclcpp::Node("chassis_driver")
  {
    // ---- 串口参数 ----
    // RDK X5 的 40pin UART1 对应 /dev/ttyS1；不要误用系统调试口 /dev/ttyS0。
    // 接线：X5 Pin 8 (TX) -> GD32 PA3 (USART2_RX)，Pin 10 (RX) -> GD32 PA2，
    // GND 共地。3.3V TTL，不要直连 5V。接成 TX->TX / RX->RX 会完全静默。
    port_ = declare_parameter<std::string>("port", "/dev/cerberus_chassis");
    baud_ = declare_parameter<int>("baud", 115200);
    // track_mm 在 params.yaml / Python 版里都是整数（car_v3 为 324），这里必须按 int64 声明，
    // 否则 ros__parameters 里的整数值无法赋给 double 参数直接报类型错误。
    const double track_mm = static_cast<double>(declare_parameter<int64_t>("track_mm", 324));
    // cmd_vel 看门狗超时(s)，0=关闭。判定与恢复见 velocity_intent.py
    const double cmd_timeout = declare_parameter<double>("cmd_timeout", 0.5);
    lidar_watchdog_enabled_ =
      declare_parameter<bool>("lidar_watchdog_enabled", false);
    lidar_scan_topic_ = declare_parameter<std::string>("lidar_scan_topic", "/scan");
    lidar_scan_timeout_s_ = declare_parameter<double>("lidar_scan_timeout", 3.0);
    // 默认 25s 而不是 7s：必须覆盖雷达自身启动耗时。实测 YDLidar
    // 从进程起到出首帧要 4.6s，而分步上电时雷达比底盘晚 5s 起，
    // 首帧要到 ~14.6s。再留一倍余量应付偶发重试（驱动的
    // start_scan_with_retry 最多重试 3 次，每次 6s）。
    lidar_startup_grace_s_ = declare_parameter<double>("lidar_startup_grace", 25.0);
    if (lidar_watchdog_enabled_ &&
      (lidar_scan_timeout_s_ <= 0.0 || lidar_startup_grace_s_ < 0.0))
    {
      throw std::runtime_error(
              "lidar_scan_timeout must be positive and lidar_startup_grace non-negative");
    }
    // 轮速死区（mm/s）：实测这台底盘 90mm/s 轮子仍不转，100mm/s 才起转，取 110 留余量
    const double deadband = declare_parameter<double>("wheel_deadband_mmps", 110.0);
    const double deadband_floor =
      declare_parameter<double>("wheel_deadband_floor_mmps", 20.0);
    deadband_floor_ = deadband_floor;
    // 【死区抖振】把「低于死区抬到满幅」改成「满幅/0 按占空比交替」，
    // 从而在不改固件的前提下提高可执行车速/转速的分辨率。
    //
    // 为什么需要：不开抖振时 0~110mm/s 全部塔缩成 110，于是
    //   最小纯转角速度 = 110/(track/2)；car_v3 track=324 时为 0.679 rad/s
    //   （旧车 track=211 时为 1.0427 rad/s），6Hz 下每步约 6.5°。而 min_vel_x=0（不能倒车），
    //   所以目标在侧方/后方时车只能「边走边转画大弧」——
    //   实测侧向目标实际路程是直线的 9.8 倍、横向偏离 1.99m。
    // 开了之后下行 50Hz 约 4 帧凑一个脉冲，等效分辨率提升 4 倍，
    // 角速度台阶 10° -> 约 2.5°。
    //
    // 默认【关闭】：抖振会让轮子一顿一顿地走，属于行为改变，
    // 必须在明确需要的场景下才开。
    // 默认值与 params.yaml / chassis_driver.launch.py 保持一致（生产整机启用）。
    const bool wheel_dither = declare_parameter<bool>("wheel_dither_enabled", true);
    // 抖振脉冲宽度（帧，1 帧 = 20ms @50Hz）。
    // 【2026-12-27】默认 1 保持旧行为；固件加了 PWM 上升压摆（软启动）后，
    // 20ms 脉冲升不到有效 PWM（低速几乎不动），调大后脉冲能到满幅，
    // 同时开关次数降到 1/N（减少电流冲击 → 避免 20V→12V 降压被拉低导致 MCU POR）。
    const int64_t dither_pulse_frames_raw =
      declare_parameter<int64_t>("wheel_dither_pulse_frames", 1);
    const int dither_pulse_frames =
      static_cast<int>(std::max<int64_t>(1, dither_pulse_frames_raw));
    // 下行序号落盘文件。固件有跨会话重放保护，序号必须续上（见 down_seq.py）
    seq_file_ = declare_parameter<std::string>("seq_file", "~/.ros/cerberus_chassis_seq");
    // 生产默认 false：由 EKF 唯一发布 odom->base_footprint；不用 EKF 时由
    // launch 显式传 publish_tf:=true。三处默认值必须一致（CT-9）。
    publish_tf_ = declare_parameter<bool>("publish_tf", false);
    // 固件 IMU 的 yaw 方向与 ROS 相反，默认取反
    const bool imu_invert_yaw = declare_parameter<bool>("imu_invert_yaw", true);

    // ---- 发布降频 ----
    // 上行约 100Hz，若每帧把 odom/imu/gps/3 路超声全发一遍约 600 条/s。
    // 降频对下游没有影响：EKF 跑 20Hz、costmap 5Hz、amcl 只用 /scan。
    g_odom_.period = 1.0 / std::max(0.1, declare_parameter<double>("odom_rate", 50.0));
    g_imu_.period = 1.0 / std::max(0.1, declare_parameter<double>("imu_rate", 50.0));
    g_gps_.period = 1.0 / std::max(0.1, declare_parameter<double>("gps_rate", 1.0));
    g_us_.period = 1.0 / std::max(0.1, declare_parameter<double>("ultrasonic_rate", 10.0));
    g_batt_.period = 1.0 / std::max(0.1, declare_parameter<double>("battery_rate", 1.0));

    const std::string expanded = expand_home(seq_file_);
    serial_ = std::make_unique<SerialLink>(port_, baud_, expanded);
    // 序号落盘失败会让重启后出现“底盘不响应”的盲区，必须告警
    if (!serial_->persist_error().empty()) {
      RCLCPP_WARN(
        get_logger(),
        "下行序号落盘失败(%s)，重启后可能出现底盘不响应的盲区，见 down_seq.py",
        serial_->persist_error().c_str());
    }

    odom_ = std::make_unique<OdomIntegrator>(track_mm);
    pubs_ = std::make_unique<Publishers>(this, imu_invert_yaw ? -1.0 : 1.0);
    safety_ = std::make_unique<SafetyManager>();
    intent_ = std::make_unique<VelocityIntent>(
      this, track_mm, CHASSIS_MAX_WHEEL_MMPS, cmd_timeout,
      0.3, deadband, deadband_floor, wheel_dither, dither_pulse_frames);
    diag_ = std::make_unique<Diagnostics>(this, *serial_, *safety_, *intent_);
    seq_recovery_ = std::make_unique<StaleSeqRecovery>(serial_->seq(), this);

    // ---- 三项增强影子模块（默认关闭；shadow=true 时只算不生效）----
    // M1 死区在线估计（步 6）
    {
      DeadbandEstimator::Config c;
      c.deadband_mmps = deadband;
      c.min_mmps = declare_parameter<double>("deadband_min_mmps", 70.0);
      c.max_mmps = declare_parameter<double>("deadband_max_mmps", 200.0);
      deadband_max_ = c.max_mmps;
      c.floor_mmps = deadband_floor;
      c.window_s = declare_parameter<double>("deadband_learn_window_s", 0.5);
      c.hold_s = declare_parameter<double>("deadband_hold_s", 10.0);
      c.update_limit_mmps =
        declare_parameter<double>("deadband_update_limit_mmps", 1.0);
      c.persist_file = declare_parameter<std::string>(
        "deadband_persist_file", "");
      const bool online =
        declare_parameter<bool>("deadband_online_enabled", false);
      deadband_online_ = online;
      const bool shadow =
        declare_parameter<bool>("deadband_online_shadow", true);
      // 影子阶段：只要 enabled 或 shadow 任一为真就创建（只算不生效）。
      if (online || shadow) {
        deadband_est_ = std::make_unique<DeadbandEstimator>(c);
        diag_->set_deadband_estimator(deadband_est_.get());
      }
    }
    // M3 抖振感知里程计平滑（步 7）
    {
      OdomDitherSmoother::Config c;
      c.enabled = declare_parameter<bool>("odom_dither_smoothing_enabled", false);
      c.shadow = declare_parameter<bool>("odom_dither_shadow", true);
      c.window_s = declare_parameter<double>("odom_dither_window_s", 0.35);
      c.stop_timeout_s =
        declare_parameter<double>("odom_dither_stop_timeout_s", 0.4);
      c.stall_timeout_s =
        declare_parameter<double>("odom_dither_stall_timeout_s", 0.8);
      c.stall_eps_mmps =
        declare_parameter<double>("odom_dither_stall_eps_mmps", 5.0);
      c.prior_weight = declare_parameter<double>("odom_dither_prior_weight", 0.0);
      odom_smooth_apply_ = c.enabled && !c.shadow;   // 【步 11】enabled && !shadow 才真正替换 odom 输入
      if (c.enabled || c.shadow) {
        odom_smoother_ = std::make_unique<OdomDitherSmoother>(c, track_mm);
        diag_->set_odom_smoother(odom_smoother_.get());
      }
    }
    // M2a 热模型/降额（步 8）
    {
      ThermalDitherScheduler::Config c;
      c.enabled = declare_parameter<bool>("dither_thermal_enabled", false);
      c.shadow = declare_parameter<bool>("dither_thermal_shadow", true);
      c.cool_tau_s = declare_parameter<double>("dither_thermal_cool_tau_s", 120.0);
      c.pulse_energy = declare_parameter<double>("dither_thermal_pulse_energy", 1.0);
      c.continuous_loss =
        declare_parameter<double>("dither_thermal_continuous_loss", 0.15);
      // 【2026-12-29 步 10 重标】阈值单位是模型温升（稳态 T_ss = pulse_energy*tau
      //   = 120）。默认按稳态 0.55/0.75/0.90 定 → 连续满幅 dither 约 95s/148s/276s
      //   才升级（旧值 30/40/50 只有稳态的 1/4~1/2，实车 45s 就 WARN）。
      c.warn_threshold =
        declare_parameter<double>("dither_thermal_warn", 66.0);
      c.derate_threshold =
        declare_parameter<double>("dither_thermal_derate", 90.0);
      c.limit_threshold =
        declare_parameter<double>("dither_thermal_limit", 108.0);
      c.min_pulse_interval_frames = static_cast<int>(
        declare_parameter<int64_t>("dither_thermal_min_pulse_interval_frames", 0));
      c.stall_timeout_s =
        declare_parameter<double>("dither_thermal_stall_timeout_s", 0.8);
      c.battery_vref = declare_parameter<double>("dither_thermal_battery_vref", 12.3);
      // 归一化用死区与脉冲宽度必须与抖振本身一致，否则模型与降额都算错
      c.deadband_mmps =
        declare_parameter<double>("dither_thermal_deadband_mmps", deadband);
      c.pulse_frames = dither_pulse_frames;
      c.derate_floor_ratio =
        declare_parameter<double>("dither_thermal_derate_floor_ratio", 1.0);
      thermal_apply_ = c.enabled && !c.shadow;   // 【步 10】enabled && !shadow 才真正按 derate 限幅下发
      if (c.enabled || c.shadow) {
        thermal_ = std::make_unique<ThermalDitherScheduler>(c);
        diag_->set_thermal_scheduler(thermal_.get());
      }
    }

    // 不发布 TF 时干脆不创建广播者：否则 /tf 上会多出一个空发布者，
    // Foxglove/tf2_monitor 里看起来像“有两个节点抢 odom”
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    }

    pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    sub_cmd_vel_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr msg) {on_cmd(*msg);});
    if (lidar_watchdog_enabled_) {
      sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
        lidar_scan_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {on_scan(msg);});
    }

    srv_estop_ = create_service<std_srvs::srv::SetBool>(
      "chassis/estop",
      [this](
        const std_srvs::srv::SetBool::Request::SharedPtr req,
        std_srvs::srv::SetBool::Response::SharedPtr resp) {on_estop(*req, *resp);});
    srv_clear_ = create_service<std_srvs::srv::Trigger>(
      "chassis/clear_fault",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr resp) {on_clear(*resp);});

    serial_->set_callback([this](const UpFrame & f) {on_frame_received(f);});
    serial_->start();

    timer_tx_ = create_wall_timer(20ms, [this]() {tx_tick();});     // 下行 50Hz
    timer_diag_ = create_wall_timer(1s, [this]() {diag_->publish();});  // 诊断 1Hz

    RCLCPP_INFO(get_logger(), "Chassis driver node started (C++)");
  }

  ~ChassisDriver() override
  {
    // 先置停止标志让在途回调立刻返回，再停串口线程（join 会等它退出），
    // 避免线程 publish 撞上已销毁的 publisher
    stopping_ = true;
    if (serial_) {
      serial_->stop();
    }
  }

private:
  static std::string expand_home(const std::string & path)
  {
    if (!path.empty() && path[0] == '~') {
      const char * home = std::getenv("HOME");
      if (home != nullptr) {
        return std::string(home) + path.substr(1);
      }
    }
    return path;
  }

  // 串口帧到达（串口接收线程）
  void on_frame_received(const UpFrame & f)
  {
    if (stopping_ || !rclcpp::ok()) {
      return;   // Ctrl-C 后在途帧不再 publish，否则刷 context is invalid
    }
    const rclcpp::Time stamp = now();
    diag_->on_frame(f);

    // 检查“下行序号被判旧命令丢弃”，必要时前跳下行序号。
    // 固件在“收到合法帧但不采纳命令”时仍会报 RUN + MOTION_EN，所以必须把
    // 目标轮速与实际轮速一起交给它判断（见 seq_recovery.py）。
    //
    // 【CT-1】接收线程不得调用 intent_->targets()：它会推进抖振 carry，
    // 抖振只能在 tx_tick（50Hz）推进。这里用只读 snapshot()，且取 raw 目标
    // （不用 effective：抖振下 effective 多数帧是 0，会让 seq_recovery
    //  误判“没在下发非零目标”）。
    const IntentSnapshot snap = intent_->snapshot();
    seq_recovery_->observe(
      safety_->is_enabled(), f.state,
      (f.flags & FLAG_MOTION_EN) != 0,
      std::max(std::abs(snap.raw_left), std::abs(snap.raw_right)),
      std::max(std::abs(f.speed_left), std::abs(f.speed_right)));

    if (intent_->observe_motion_allowed(f.motion_allowed())) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "底盘持续不在受控运行状态，已撤销速度意图");
    }

    // ---- 增强模块：M1/M2a 只算不生效；M3 在 odom_smooth_apply_ 时替换 odom 输入 ----
    const double mono_now = mono();
    const bool motion_ok = f.motion_allowed();
    last_speed_zero_.store(
      std::abs(f.speed_left) <= 5 && std::abs(f.speed_right) <= 5);
    if (deadband_est_ != nullptr) {
      deadband_est_->observe(
        snap.raw_left, snap.raw_right, f.speed_left, f.speed_right,
        motion_ok, snap.dither_active, mono_now);
    }
    // 【步 11/M3】抖振时间窗平滑：影子时只进诊断；
    // enabled && !shadow 时用平滑值替换 odom 输入
    int odom_l = f.speed_left;
    int odom_r = f.speed_right;
    if (odom_smoother_ != nullptr) {
      const auto sm = odom_smoother_->update(
        f.speed_left, f.speed_right, snap.effective_left, snap.effective_right,
        snap.dither_active, motion_ok, mono_now);
      if (odom_smooth_apply_ && motion_ok) {
        odom_l = static_cast<int>(std::lround(sm.smooth_left));
        odom_r = static_cast<int>(std::lround(sm.smooth_right));
      }
    }

    // 里程计：speed_left/right 只在 RUN 时可积分（非 RUN 时固件会把这两个字段
    // 冻结在最后一次 RUN 的值上，直接积分会让 /odom 在车静止时持续漂移）
    std::pair<double, double> vw{0.0, 0.0};
    if (f.motion_allowed()) {
      vw = odom_->update(odom_l, odom_r);
    } else {
      vw = odom_->update(0, 0);
    }
    // 尖峰丢弃计数持续增长说明上行速度里有毛刺，用节流日志提示
    if (odom_->spike_drops() != spike_drops_seen_) {
      spike_drops_seen_ = odom_->spike_drops();
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "odom: 上行速度尖峰已丢弃 %d 次（限幅/中位数滤波）", spike_drops_seen_);
    }

    auto odom_msg = odom_->to_odom(stamp);
    odom_msg.twist.twist.linear.x = vw.first;
    odom_msg.twist.twist.angular.z = vw.second;

    // 积分仍按每帧做，只有“发布”降频：状态一直在最新
    // 【P3】降频判断必须用单调时钟（mono()），不能用 ROS 时间 stamp.seconds()：
    // 系统时钟跳变（NTP/手动改时）时 ROS 时间回归会让 rate_due 长期返回 false
    // （话题停更）或突然全发。消息 header.stamp 仍用 ROS 时间。
    const double now_s = mono();
    if (rate_due(g_odom_, now_s)) {
      pub_odom_->publish(odom_msg);
      if (tf_broadcaster_) {
        tf_broadcaster_->sendTransform(odom_->to_tf(stamp));
      }
    }
    if (rate_due(g_imu_, now_s)) {
      pubs_->publish_imu(f, stamp);
    }
    if (rate_due(g_gps_, now_s)) {
      pubs_->publish_gps(f, stamp);
    }
    if (rate_due(g_us_, now_s)) {
      pubs_->publish_ultrasonic(f, stamp);
    }
    if (rate_due(g_batt_, now_s)) {
      pubs_->publish_battery(f, stamp);
    }
  }

  // cmd_vel 回调：差速解算 + 限幅 + 喂看门狗；收到指令即置使能位
  void on_cmd(const geometry_msgs::msg::Twist & msg)
  {
    intent_->update_from_twist(msg);
    safety_->set_enable(true);
  }

  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr & msg)
  {
    // 【2026-12-13 修正】空 ranges 不能当成「失流」。
    //
    // YDLidar 启动瞬间会先发若干帧 ranges=[] 的空包（驱动刚建立连接、
    // 还没攒到一圈数据），旧实现在这里直接 return 不更新时间戳，
    // 结果首帧之前一直算「从未收到」→ 宽限期一到就误锁存急停。
    //
    // 正确语义：只要【收到了帧】就说明话题活着，时间戳就该刷新。
    // 空包只说明这一圈没测到点（正前方无回波时会这样），不代表雷达死。
    // 「雷达真死」的判据只有一个：连续 lidar_scan_timeout 秒【一帧都没有】。
    if (msg->ranges.empty()) {
      RCLCPP_DEBUG(
        get_logger(), "雷达看门狗：收到空 /scan（无回波），仅刷时间戳");
    }
    if (!last_scan_at_) {
      RCLCPP_INFO(
        get_logger(), "雷达看门狗：收到首帧 %s（%zu 点），失流监控生效",
        lidar_scan_topic_.c_str(), msg->ranges.size());
    }
    last_scan_at_ = std::chrono::steady_clock::now();
  }

  bool lidar_scan_fresh() const
  {
    if (!last_scan_at_) {
      return false;
    }
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - *last_scan_at_).count();
    return age <= lidar_scan_timeout_s_;
  }

  void check_lidar_watchdog()
  {
    if (!lidar_watchdog_enabled_ || lidar_fault_latched_) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    double age;
    double timeout;
    if (last_scan_at_) {
      age = std::chrono::duration<double>(now - *last_scan_at_).count();
      timeout = lidar_scan_timeout_s_;
    } else {
      // 【从未收到过帧】：宽限期内不干预；宽限期后也【只警告、不锁存】。
      //
      // 为什么不锁存：这种情况几乎总是「雷达真的没起来」（硬件没插、
      // 驱动反复重启失败），而车此时通常也还没开始导航。把它变成急停
      // 只会让现场看到「车莫名其妙动不了」却找不到原因，排查成本极高。
      // 真正的危险是「雷达曾经好过、中途挂了」，那种情况一定有
      // last_scan_at_，走下面的正常分支，会被正确锁存。
      age = std::chrono::duration<double>(now - lidar_watchdog_started_at_).count();
      if (age > lidar_startup_grace_s_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 30000,
          "雷达 %s 启动后 %.0fs 仍无任何帧（宽限期 %.0fs）。"
          "不锁存急停（从未收到过数据，多半是雷达没起）；"
          "若确实要靠雷达行驶，请先检查雷达供电/串口",
          lidar_scan_topic_.c_str(), age, lidar_startup_grace_s_);
      }
      return;
    }
    if (age <= timeout) {
      return;
    }

    lidar_fault_latched_ = true;
    safety_->estop();
    intent_->clear();
    RCLCPP_ERROR(
      get_logger(),
      "雷达 %s 已 %.2fs 未更新（阈值 %.2fs），底盘急停已锁存；"
      "雷达恢复后需人工调用 chassis/estop(false)",
      lidar_scan_topic_.c_str(), age, timeout);
  }

  // 下行定时器（50Hz）
  void tx_tick()
  {
    check_lidar_watchdog();
    // 看门狗：超时则关使能位，底盘进 DISABLED 软停车。
    // check_timeout 只在状态跳变那一刻返回 true，日志不会被 20ms 周期刷屏
    if (intent_->check_timeout()) {
      RCLCPP_WARN(
        get_logger(), "cmd_vel timeout %.2fs > %.2fs, stopping chassis (watchdog)",
        intent_->age().value_or(0.0), intent_->timeout_s());
      safety_->set_enable(false);
    }
    const uint8_t flags = safety_->build_flags();
    if (!serial_->is_alive()) {
      // 失联时连同速度意图一起清掉，否则链路一恢复就会按旧目标速度冲出去
      intent_->clear();
      serial_->send_down(0, 0, flags);
      return;
    }
    // 【步 9/M1】用在线死区估计值驱动死区/抖振幅值：
    //   抖振时取偏高侧（避免估计偏小导致不动），非抖振时取中位；
    //   置信度=0 回退配置值；夹在 [floor, max] 内。
    if (deadband_online_ && deadband_est_ != nullptr) {
      const auto ds = deadband_est_->snapshot();
      if (ds.conf > 0.0) {
        const bool dither_now = intent_->snapshot().dither_active;
        double v = dither_now ? std::max(ds.left_mmps, ds.right_mmps)
                              : 0.5 * (ds.left_mmps + ds.right_mmps);
        v = std::max(deadband_floor_, std::min(v, deadband_max_));
        intent_->set_deadband_mmps(v);
      } else {
        intent_->set_deadband_mmps(0.0);   // 回退配置值
      }
    }
    // 一次取出左右目标：分两次读会被 100Hz 的接收线程插进来改掉
    const auto targets = intent_->targets();
    int out_l = targets.first;
    int out_r = targets.second;
    if (thermal_ != nullptr) {
      const IntentSnapshot snap = intent_->snapshot();
      const auto f_last = diag_->last_frame_copy();
      const double batt_v =
        f_last.has_value() ? f_last->batt_voltage_v().value_or(0.0) : 0.0;
      const bool meas_zero = last_speed_zero_.load();
      const auto th = thermal_->step(
        snap.raw_left, snap.raw_right, targets.first, targets.second,
        snap.dither_active, batt_v, meas_zero, mono());
      // 【步 10/M2a】限幅方式 = 拉长脉冲间隔（不是砍幅值）。
      // 2026-12-27 实测：把幅值按 derate=0.35 砍成 28mm/s 会掉进死区 → 轮不转 →
      // 堵转因子再把模型推高 → 死锁在 LIMIT。脉冲间隔降额保证每个脉冲仍是
      // 满幅死区值（轮子真的动），只是发得更稀 → 平均速度按 derate 下降。
      if (thermal_apply_) {
        intent_->set_dither_gap_frames(th.pulse_gap_frames);
      }
    }
    serial_->send_down(out_l, out_r, flags);
  }

  // 急停：data=true 锁存并撤销速度意图；data=false 解除锁存（不会自动使能）
  void on_estop(
    const std_srvs::srv::SetBool::Request & req,
    std_srvs::srv::SetBool::Response & resp)
  {
    if (req.data) {
      safety_->estop();
      intent_->clear();
      RCLCPP_WARN(get_logger(), "E-STOP requested via service (latched)");
    } else {
      if (lidar_fault_latched_ && !lidar_scan_fresh()) {
        resp.success = false;
        resp.message = "雷达仍未恢复，拒绝解除失流急停";
        RCLCPP_WARN(get_logger(), "%s", resp.message.c_str());
        return;
      }
      safety_->clear_estop();
      lidar_fault_latched_ = false;
      RCLCPP_WARN(get_logger(), "E-STOP latch cleared via service (waiting for cmd_vel)");
    }
    resp.success = true;
  }

  // 清除底盘锁存故障
  void on_clear(std_srvs::srv::Trigger::Response & resp)
  {
    safety_->clear_fault();
    RCLCPP_WARN(get_logger(), "clear_fault requested via service");
    resp.success = true;
  }

  std::string port_;
  int baud_;
  std::string seq_file_;
  bool publish_tf_;
  bool lidar_watchdog_enabled_ = false;
  double lidar_scan_timeout_s_ = 3.0;
  double lidar_startup_grace_s_ = 7.0;
  std::string lidar_scan_topic_;
  std::chrono::steady_clock::time_point lidar_watchdog_started_at_ =
    std::chrono::steady_clock::now();
  std::optional<std::chrono::steady_clock::time_point> last_scan_at_;
  bool lidar_fault_latched_ = false;
  std::atomic<bool> stopping_{false};
  int spike_drops_seen_ = 0;
  // 【步 9/M1】在线死区估计值接入
  bool   deadband_online_ = false;
  double deadband_floor_  = 20.0;
  double deadband_max_    = 200.0;

  std::unique_ptr<SerialLink> serial_;
  std::unique_ptr<OdomIntegrator> odom_;
  std::unique_ptr<Publishers> pubs_;
  std::unique_ptr<SafetyManager> safety_;
  std::unique_ptr<VelocityIntent> intent_;
  std::unique_ptr<Diagnostics> diag_;
  std::unique_ptr<StaleSeqRecovery> seq_recovery_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  // 三项增强影子模块（可空=未启用）
  std::unique_ptr<DeadbandEstimator> deadband_est_;
  std::unique_ptr<OdomDitherSmoother> odom_smoother_;
  bool odom_smooth_apply_ = false;
  bool thermal_apply_ = false;   // 【步 10】热降额是否真正作用于下发   // 【步 11】平滑输出是否真正替换 odom 输入
  std::unique_ptr<ThermalDitherScheduler> thermal_;
  std::atomic<bool> last_speed_zero_{true};

  RateGate g_odom_, g_imu_, g_gps_, g_us_, g_batt_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_estop_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_;
  rclcpp::TimerBase::SharedPtr timer_tx_;
  rclcpp::TimerBase::SharedPtr timer_diag_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<ChassisDriver>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("chassis_driver"), "启动失败: %s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}

