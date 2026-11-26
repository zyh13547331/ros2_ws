// Nav2 目标生命周期。1:1 移植自 follow_person.py 的 _request_navigation /
// _send_desired_goal / _on_goal_response / _on_goal_result /
// _cancel_current_goal / _on_cancel_response。
#include "cerberus_follow_cpp/nav2_goal_client.hpp"

#include <chrono>
#include <cmath>

#include "cerberus_follow_cpp/tf_math.hpp"

namespace cerberus_follow_cpp
{
namespace
{
double now_s()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}
}  // namespace

Nav2GoalClient::Nav2GoalClient(
  rclcpp::Node * node, const std::string & action_name,
  const Nav2GoalConfig & cfg, StopCallback stop_cb)
: node_(node), cfg_(cfg), stop_cb_(std::move(stop_cb)),
  logger_(node->get_logger())
{
  client_ = rclcpp_action::create_client<NavigateToPose>(node_, action_name);
}

bool Nav2GoalClient::server_ready() const
{
  // 不阻塞：控制环 20Hz，等 server 会把整个节点卡住。
  // rclcpp_action 的 action_server_is_ready() 只是查图缓存，
  // 与 Python 版 server_is_ready() 语义一致。
  return client_ != nullptr && client_->action_server_is_ready();
}

void Nav2GoalClient::request(
  double robot_x, double robot_y, double target_x, double target_y)
{
  const GoalPose g = make_goal(
    robot_x, robot_y, target_x, target_y,
    cfg_.follow_distance, cfg_.goal_min_advance);

  if (!g.valid) {
    has_desired_ = false;
    return;
  }

  // stamp 必须留 0（未定义），不能填 now()。
  // Nav2 planner 用 goal.header.stamp 去查 map->odom 的 TF
  // （transformPoseInTargetFrame）；若填成「发送时刻」，goal 存活几十秒后
  // 这个时间就落在 tf buffer 之外，planner 每个 BT tick 都报
  // Extrapolation into the past 并 abort，表现为「有目标但车完全不动、
  // cmd_vel 恒为 0」。stamp=0 表示「取最新可用变换」，不会腐烂。
  desired_goal_.header.frame_id = cfg_.global_frame;
  desired_goal_.header.stamp.sec = 0;
  desired_goal_.header.stamp.nanosec = 0;
  desired_goal_.pose.position.x = g.x;
  desired_goal_.pose.position.y = g.y;
  desired_goal_.pose.position.z = 0.0;
  desired_goal_.pose.orientation.x = 0.0;
  desired_goal_.pose.orientation.y = 0.0;
  desired_goal_.pose.orientation.z = std::sin(g.yaw / 2.0);
  desired_goal_.pose.orientation.w = std::cos(g.yaw / 2.0);
  has_desired_ = true;

  const double now = now_s();
  if (response_pending_ || canceling_) {
    return;
  }

  if (goal_handle_ != nullptr && has_sent_xy_) {
    const double moved = std::hypot(g.x - sent_x_, g.y - sent_y_);
    if (moved < cfg_.goal_update_distance ||
      now - goal_sent_at_ < cfg_.goal_update_interval)
    {
      return;
    }
    // 直接发新目标，让 Nav2 抢占（preempt）旧目标，不再「先 cancel 再 send」。
    // NavigateToPose 收到新 goal 会自动终止旧的；旧 goal 的结果回调在
    // on_goal_result 开头因 goal id 不匹配被丢弃，所以不会误清新目标。
    //
    // 原写法要两次 action 往返（cancel 响应回来才允许 send），而
    // canceling_ 期间 request() 直接 return，load 20+ 时实测这段空窗
    // 100~300ms，期间 Nav2 不输出速度 —— 表现就是跟随一顿一顿。
    send_desired_goal();
    return;
  }

  if (now - goal_request_at_ < cfg_.goal_retry_interval) {
    return;
  }
  send_desired_goal();
}

void Nav2GoalClient::send_desired_goal()
{
  if (!active_ || !has_desired_ || !server_ready()) {
    return;
  }
  NavigateToPose::Goal goal;
  // 同上：stamp 保持 0，不要每帧刷新成 now()。刷新后如果
  // send_desired_goal 只被调一次（目标稳定时就会这样），
  // 时间戳同样会腐烂。0 才是正确值。
  goal.pose = desired_goal_;
  goal.pose.header.stamp.sec = 0;
  goal.pose.header.stamp.nanosec = 0;

  has_request_xy_ = true;
  request_x_ = goal.pose.pose.position.x;
  request_y_ = goal.pose.pose.position.y;
  goal_request_at_ = now_s();
  response_pending_ = true;

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions opts;
  opts.goal_response_callback =
    [this](const GoalHandle::SharedPtr & handle) {on_goal_response(handle);};
  opts.feedback_callback =
    [](GoalHandle::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback>) {};
  opts.result_callback =
    [this](const GoalHandle::WrappedResult & result) {on_goal_result(result);};

  try {
    client_->async_send_goal(goal, opts);
  } catch (const std::exception & e) {
    response_pending_ = false;
    has_request_xy_ = false;
    RCLCPP_ERROR(logger_, "发送 Nav2 跟随目标失败：%s", e.what());
  }
}

void Nav2GoalClient::on_goal_response(const GoalHandle::SharedPtr & handle)
{
  response_pending_ = false;
  if (handle == nullptr) {
    has_request_xy_ = false;
    RCLCPP_WARN(logger_, "Nav2 拒绝了当前跟随目标");
    return;
  }

  goal_handle_ = handle;
  goal_id_ = handle->get_goal_id();
  has_goal_id_ = true;
  has_sent_xy_ = has_request_xy_;
  sent_x_ = request_x_;
  sent_y_ = request_y_;
  has_request_xy_ = false;
  goal_sent_at_ = now_s();

  if (cancel_on_accept_ || !active_ || !has_desired_) {
    cancel_on_accept_ = false;
    cancel_current_goal();
    return;
  }

  // 竞态保护：响应回来之前，另一条路径（换目标 / cancel_on_accept）
  // 可能已经把发送坐标清掉。Python 版这里直接下标取值会抛 TypeError 把
  // 整个节点带崩 —— 现象是「车突然彻底不动，status 也收不到了」，
  // 而 mode/state 仍显示 follow，很容易误判成感知问题。
  if (!has_sent_xy_) {
    RCLCPP_WARN(
      logger_, "目标已被接受，但目标坐标在此之前被清空，取消这个目标");
    cancel_current_goal();
    return;
  }

  const double moved = std::hypot(
    desired_goal_.pose.position.x - sent_x_,
    desired_goal_.pose.position.y - sent_y_);
  if (moved >= cfg_.goal_update_distance &&
    now_s() - goal_sent_at_ >= cfg_.goal_update_interval)
  {
    // 与 request() 保持一致：直接重发让 Nav2 抢占，不走 cancel 往返。
    send_desired_goal();
  }
}

void Nav2GoalClient::on_goal_result(const GoalHandle::WrappedResult & result)
{
  // 只处理当前目标的结果：抢占后旧目标的结果也会回调到这里。
  const bool current =
    has_goal_id_ && result.goal_id == goal_id_;
  if (!current) {
    return;
  }

  goal_handle_ = nullptr;
  has_goal_id_ = false;
  has_sent_xy_ = false;
  canceling_ = false;

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      has_desired_ = false;
      break;
    case rclcpp_action::ResultCode::CANCELED:
      break;
    default:
      RCLCPP_WARN(
        logger_, "Nav2 跟随目标结束，状态码=%d",
        static_cast<int>(result.code));
      break;
  }

  if (active_ && has_desired_) {
    send_desired_goal();
  }
}

void Nav2GoalClient::cancel_current_goal()
{
  if (canceling_) {
    return;
  }
  if (response_pending_) {
    // 响应还没回来，没有 goal handle 可以 cancel；记下来，
    // 等 on_goal_response 接受后立刻撤。
    cancel_on_accept_ = true;
    return;
  }
  if (goal_handle_ == nullptr) {
    return;
  }

  canceling_ = true;
  auto handle = goal_handle_;
  try {
    client_->async_cancel_goal(
      handle,
      [this](const action_msgs::srv::CancelGoal::Response::SharedPtr & resp) {
        on_cancel_response(resp);
      });
  } catch (const std::exception & e) {
    canceling_ = false;
    RCLCPP_ERROR(logger_, "取消 Nav2 跟随目标失败：%s", e.what());
  }
}

void Nav2GoalClient::on_cancel_response(
  const action_msgs::srv::CancelGoal::Response::SharedPtr & response)
{
  if (response == nullptr || response->return_code != 0) {
    canceling_ = false;
    goal_sent_at_ = now_s();
    RCLCPP_WARN(logger_, "Nav2 未接受跟随目标取消请求");
  }
}

void Nav2GoalClient::cancel(bool stop)
{
  // 两种模式都在这里停车：直控模式没有 Nav2 目标可取消，
  // Nav2 模式则是不能用车载旧速度继续走。
  if (stop && stop_cb_) {
    stop_cb_();
  }
  has_desired_ = false;
  if (response_pending_) {
    cancel_on_accept_ = true;
    return;
  }
  cancel_on_accept_ = false;
  cancel_current_goal();
}

}  // namespace cerberus_follow_cpp