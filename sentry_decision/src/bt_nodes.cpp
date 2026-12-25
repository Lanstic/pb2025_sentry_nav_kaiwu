#include "sentry_decision/bt_nodes.hpp"

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp_action/exceptions.hpp>

#include <algorithm>
#include <cmath>
#include <sstream>

namespace sentry_decision
{
namespace
{

rclcpp::Logger decisionLogger()
{
  return rclcpp::get_logger("sentry_decision");
}

geometry_msgs::msg::PoseStamped poseFromWaypoint(const Waypoint & waypoint)
{
  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.position.x = waypoint.x;
  goal.pose.position.y = waypoint.y;
  goal.pose.position.z = waypoint.z;
  goal.pose.orientation.x = waypoint.qx;
  goal.pose.orientation.y = waypoint.qy;
  goal.pose.orientation.z = waypoint.qz;
  goal.pose.orientation.w = waypoint.qw;
  return goal;
}

}  // namespace

// ---------------------------------------------------------------------------
// RefereeGuard
// ---------------------------------------------------------------------------
RefereeGuard::RefereeGuard(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context)
: BT::ConditionNode(name, config), context_(std::move(context))
{
}

BT::PortsList RefereeGuard::providedPorts()
{
  return {BT::InputPort<double>("timeout_s", 3.0, "裁判系统消息超时阈值 (s)")};
}

BT::NodeStatus RefereeGuard::tick()
{
  const auto timeout = getInput<double>("timeout_s");
  const double threshold = timeout ? timeout.value() : 3.0;
  if (context_->refereeStale(threshold)) {
    context_->setDecisionState("WAIT_REFEREE");
    context_->setSpinModeRequest(context_->spin_normal_mode);
    context_->setAutoaimEnable(false);
    context_->setAutoaimEngaged(false);
    return BT::NodeStatus::RUNNING;
  }
  return BT::NodeStatus::FAILURE;
}

// ---------------------------------------------------------------------------
// Conditions
// ---------------------------------------------------------------------------
HpBelow::HpBelow(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context)
: BT::ConditionNode(name, config), context_(std::move(context))
{
}

BT::PortsList HpBelow::providedPorts()
{
  return {BT::InputPort<double>("threshold", 210.0, "低血量回防阈值")};
}

BT::NodeStatus HpBelow::tick()
{
  const auto threshold = getInput<double>("threshold");
  if (!threshold) {
    return BT::NodeStatus::FAILURE;
  }
  return context_->hpBelow(threshold.value()) ?
         BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

ZoneMissing::ZoneMissing(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context)
: BT::ConditionNode(name, config), context_(std::move(context))
{
}

BT::PortsList ZoneMissing::providedPorts()
{
  return {};
}

BT::NodeStatus ZoneMissing::tick()
{
  return context_->zoneMissing() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

DefenceActive::DefenceActive(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context)
: BT::ConditionNode(name, config), context_(std::move(context))
{
}

BT::PortsList DefenceActive::providedPorts()
{
  return {};
}

BT::NodeStatus DefenceActive::tick()
{
  return context_->defenceActive() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ---------------------------------------------------------------------------
// EngageTarget
// ---------------------------------------------------------------------------
EngageTarget::EngageTarget(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context)
: BT::ConditionNode(name, config), context_(std::move(context))
{
}

BT::PortsList EngageTarget::providedPorts()
{
  return {};
}

BT::NodeStatus EngageTarget::tick()
{
  if (!context_->autoaimEngagedFresh(context_->autoaim_engaged_timeout_s)) {
    return BT::NodeStatus::FAILURE;
  }
  if (context_->decisionState() != "ENGAGE_TARGET") {
    context_->setDecisionState("ENGAGE_TARGET");
    RCLCPP_INFO(
      decisionLogger(), "[%s] 自瞄发现目标，暂停导航并保持当前小陀螺模式 (mode=%u)",
      name().c_str(), static_cast<unsigned>(context_->spinModeRequest()));
  }
  return BT::NodeStatus::RUNNING;
}

// ---------------------------------------------------------------------------
// WaitDuration
// ---------------------------------------------------------------------------
WaitDuration::WaitDuration(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
}

BT::PortsList WaitDuration::providedPorts()
{
  return {BT::InputPort<double>("duration_sec", 0.0, "等待时长 (s)")};
}

BT::NodeStatus WaitDuration::onStart()
{
  const auto duration = getInput<double>("duration_sec");
  const double seconds = duration ? std::max(0.0, duration.value()) : 0.0;
  if (seconds <= 1e-6) {
    return BT::NodeStatus::SUCCESS;
  }
  deadline_ = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(seconds));
  RCLCPP_INFO(decisionLogger(), "在航点等待 %.2f s", seconds);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus WaitDuration::onRunning()
{
  if (std::chrono::steady_clock::now() >= deadline_) {
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::RUNNING;
}

void WaitDuration::onHalted()
{
  deadline_ = std::chrono::steady_clock::time_point{};
}

// ---------------------------------------------------------------------------
// Waypoint blackboard helpers
// ---------------------------------------------------------------------------
GetCurrentWaypoint::GetCurrentWaypoint(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context)
: BT::SyncActionNode(name, config), context_(std::move(context))
{
}

BT::PortsList GetCurrentWaypoint::providedPorts()
{
  return {
    BT::InputPort<int>("wp_idx", 0, "当前航点索引"),
    BT::OutputPort<double>("current_wait_sec", "当前航点等待时间")
  };
}

BT::NodeStatus GetCurrentWaypoint::tick()
{
  const auto idx_res = getInput<int>("wp_idx");
  if (!idx_res) {
    RCLCPP_ERROR(decisionLogger(), "GetCurrentWaypoint 读取 wp_idx 失败");
    return BT::NodeStatus::FAILURE;
  }
  const int idx = idx_res.value();
  if (idx < 0 || idx >= static_cast<int>(context_->waypoints.size())) {
    RCLCPP_ERROR(
      decisionLogger(), "航点索引越界: idx=%d, size=%zu", idx,
      context_->waypoints.size());
    return BT::NodeStatus::FAILURE;
  }
  const auto & waypoint = context_->waypoints[static_cast<std::size_t>(idx)];
  double wait_sec = waypoint.wait_sec;
  const std::string region = context_->regions.regionAt(waypoint.x, waypoint.y);
  if (!context_->spin_region.empty() && region == context_->spin_region &&
    context_->spin_region_wait_sec >= 0.0)
  {
    wait_sec = context_->spin_region_wait_sec;
  }
  setOutput("current_wait_sec", wait_sec);
  RCLCPP_INFO(
    decisionLogger(), "当前目标航点[%d]: (%.2f, %.2f), 区域=%s, 等待 %.1f s",
    idx, waypoint.x, waypoint.y, region.empty() ? "OUTSIDE" : region.c_str(), wait_sec);
  return BT::NodeStatus::SUCCESS;
}

NextWaypoint::NextWaypoint(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context)
: BT::SyncActionNode(name, config), context_(std::move(context))
{
}

BT::PortsList NextWaypoint::providedPorts()
{
  return {BT::BidirectionalPort<int>("wp_idx", "当前航点索引")};
}

BT::NodeStatus NextWaypoint::tick()
{
  const auto idx_res = getInput<int>("wp_idx");
  const int current = idx_res ? idx_res.value() : 0;
  const int total = static_cast<int>(context_->waypoints.size());
  const int next = total > 0 ? (current + 1) % total : 0;
  setOutput("wp_idx", next);
  RCLCPP_INFO(decisionLogger(), "航点切换: %d -> %d (共 %d 个)", current, next, total);
  return BT::NodeStatus::SUCCESS;
}

// ---------------------------------------------------------------------------
// NavigateGoalNode
// ---------------------------------------------------------------------------
NavigateGoalNode::NavigateGoalNode(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context,
  rclcpp_action::Client<NavigateToPose>::SharedPtr client)
: BT::StatefulActionNode(name, config),
  context_(std::move(context)),
  client_(std::move(client))
{
}

BT::PortsList NavigateGoalNode::basePorts()
{
  return {
    BT::InputPort<std::string>("decision_state", "", "进入该动作时发布的决策状态"),
    BT::InputPort<double>("timeout_s", 60.0, "单次导航超时，被目标阻塞的时间不计入"),
    BT::InputPort<int>("max_retries", 2, "动作失败/被拒绝后的重试次数"),
    BT::InputPort<double>("retry_wait_s", 1.0, "重试前等待时间 (s)")
  };
}

BT::NodeStatus NavigateGoalNode::onStart()
{
  const auto timeout = getInput<double>("timeout_s");
  timeout_s_ = (timeout && timeout.value() > 0.0) ? timeout.value() : 60.0;
  const auto retries = getInput<int>("max_retries");
  max_retries_ = retries ? std::max(0, retries.value()) : 2;
  const auto retry_wait = getInput<double>("retry_wait_s");
  retry_wait_s_ = (retry_wait && retry_wait.value() >= 0.0) ? retry_wait.value() : 1.0;

  resetActive();
  retry_count_ = 0;
  waiting_retry_ = false;
  blocked_logged_ = false;
  arrived_ = false;
  waiting_spin_down_ = false;
  spin_low_active_ = false;
  spin_wait_logged_ = false;
  const auto now = std::chrono::steady_clock::now();
  started_at_ = now;
  last_tick_ = now;

  goal_ = geometry_msgs::msg::PoseStamped{};
  if (!resolveGoal(goal_)) {
    return BT::NodeStatus::FAILURE;
  }
  if (goal_.header.frame_id.empty()) {
    goal_.header.frame_id = "map";
  }
  goal_.header.stamp = rclcpp::Clock().now();
  const auto state = getInput<std::string>("decision_state");
  if (state && !state.value().empty()) {
    context_->setDecisionState(state.value());
  }

  double current_rate = 0.0;
  const bool rate_fresh = context_->spinFeedback(current_rate);
  const bool high_requested =
    context_->spinModeRequest() == context_->spin_high_mode;
  const bool still_fast = rate_fresh &&
    std::abs(current_rate) > context_->spin_down_threshold_rad_s;
  if (high_requested || still_fast) {
    context_->setSpinModeRequest(context_->spin_normal_mode);
    waiting_spin_down_ = true;
    spin_down_started_ = now;
    spin_low_active_ = false;
    spin_low_since_ = now;
    RCLCPP_INFO(
      decisionLogger(),
      "[%s] 收到新航点，先请求小陀螺减速到 mode=%u (当前 %.2f rad/s)",
      name().c_str(), static_cast<unsigned>(context_->spin_normal_mode),
      rate_fresh ? current_rate : 0.0);
    return BT::NodeStatus::RUNNING;
  }

  RCLCPP_INFO(
    decisionLogger(), "[%s] 发送导航目标: (%.2f, %.2f) frame=%s",
    name().c_str(), goal_.pose.position.x, goal_.pose.position.y,
    goal_.header.frame_id.c_str());
  sendCurrentGoal();
  return BT::NodeStatus::RUNNING;
}

void NavigateGoalNode::resetActive()
{
  goal_response_future_ = std::shared_future<GoalHandle::SharedPtr>();
  result_future_ = std::shared_future<GoalHandle::WrappedResult>();
  goal_handle_.reset();
  response_pending_ = false;
  result_pending_ = false;
}

void NavigateGoalNode::scheduleRetry()
{
  resetActive();
  waiting_retry_ = true;
  retry_at_ = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(retry_wait_s_));
}

void NavigateGoalNode::cancelActiveGoal()
{
  if (goal_handle_ && client_) {
    try {
      client_->async_cancel_goal(goal_handle_);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // Goal already finished or invalidated.
    } catch (const std::exception & e) {
      RCLCPP_WARN(
        decisionLogger(), "[%s] 取消导航目标异常: %s", name().c_str(), e.what());
    }
  }
  resetActive();
  waiting_retry_ = false;
}

void NavigateGoalNode::sendCurrentGoal()
{
  if (!client_ || !client_->action_server_is_ready()) {
    RCLCPP_WARN(
      decisionLogger(), "[%s] navigate_to_pose action server 尚未就绪，稍后重试",
      name().c_str());
    scheduleRetry();
    return;
  }
  NavigateToPose::Goal goal;
  goal.pose = goal_;
  goal.pose.header.stamp = rclcpp::Clock().now();
  context_->setAutoaimEnable(true);
  goal_response_future_ = client_->async_send_goal(goal);
  response_pending_ = true;
  result_pending_ = false;
  goal_handle_.reset();
  waiting_retry_ = false;
}

bool NavigateGoalNode::handleFailure(const std::string & reason)
{
  ++retry_count_;
  if (retry_count_ > max_retries_) {
    RCLCPP_ERROR(
      decisionLogger(), "[%s] %s，重试 %d 次仍失败，放弃当前目标",
      name().c_str(), reason.c_str(), retry_count_);
    waiting_retry_ = false;
    resetActive();
    return false;
  }
  RCLCPP_WARN(
    decisionLogger(), "[%s] %s，%.1f s 后重试 (%d/%d)",
    name().c_str(), reason.c_str(), retry_wait_s_, retry_count_, max_retries_);
  scheduleRetry();
  return true;
}

BT::NodeStatus NavigateGoalNode::onRunning()
{
  if (waiting_spin_down_) {
    const auto now = std::chrono::steady_clock::now();
    double rate = 0.0;
    const bool fresh = context_->spinFeedback(rate);
    const double threshold = context_->spin_down_threshold_rad_s;
    if (fresh && std::abs(rate) <= threshold) {
      if (!spin_low_active_) {
        spin_low_active_ = true;
        spin_low_since_ = now;
      }
      const double held = std::chrono::duration<double>(
        now - spin_low_since_).count();
      if (held >= context_->spin_down_hold_s) {
        waiting_spin_down_ = false;
        spin_low_active_ = false;
        RCLCPP_INFO(
          decisionLogger(),
          "[%s] 小陀螺已减速到 %.2f rad/s (<= %.2f)，发送导航目标: (%.2f, %.2f)",
          name().c_str(), rate, threshold,
          goal_.pose.position.x, goal_.pose.position.y);
        sendCurrentGoal();
        return BT::NodeStatus::RUNNING;
      }
    } else {
      spin_low_active_ = false;
    }
    if (!spin_wait_logged_ &&
      std::chrono::duration<double>(now - spin_down_started_).count() > 2.0)
    {
      RCLCPP_WARN(
        decisionLogger(),
        "[%s] 等待小陀螺减速中... 当前%s %.2f rad/s (阈值 %.2f)",
        name().c_str(), fresh ? "转速" : "反馈未就绪", rate, threshold);
      spin_wait_logged_ = true;
    }
    return BT::NodeStatus::RUNNING;
  }

  if (arrived_) {
    return holdSatisfied() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }

  const auto now = std::chrono::steady_clock::now();
  const bool blocked = context_->goalBlocked();

  if (blocked) {
    // Do not count time spent waiting for a blocked goal against the timeout.
    started_at_ += now - last_tick_;
    if (!blocked_logged_) {
      RCLCPP_INFO(
        decisionLogger(), "[%s] 目标被占据/阻塞 (/goal_blocked=true)，保持等待",
        name().c_str());
      blocked_logged_ = true;
    }
  } else if (blocked_logged_) {
    RCLCPP_INFO(
      decisionLogger(), "[%s] 目标阻塞解除，恢复导航", name().c_str());
    blocked_logged_ = false;
  }
  last_tick_ = now;

  if (waiting_retry_) {
    if (blocked) {
      return BT::NodeStatus::RUNNING;
    }
    if (now - started_at_ > std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_s_)))
    {
      RCLCPP_ERROR(
        decisionLogger(), "[%s] 导航超时 %.1f s", name().c_str(), timeout_s_);
      cancelActiveGoal();
      return BT::NodeStatus::FAILURE;
    }
    if (now < retry_at_) {
      return BT::NodeStatus::RUNNING;
    }
    waiting_retry_ = false;
    sendCurrentGoal();
    return BT::NodeStatus::RUNNING;
  }

  if (response_pending_ && goal_response_future_.valid() &&
    goal_response_future_.wait_for(std::chrono::milliseconds(0)) ==
    std::future_status::ready)
  {
    auto handle = goal_response_future_.get();
    response_pending_ = false;
    if (!handle) {
      if (!handleFailure("导航目标被服务器拒绝")) {
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
    goal_handle_ = handle;
    try {
      result_future_ = client_->async_get_result(goal_handle_);
      result_pending_ = true;
    } catch (const std::exception & e) {
      if (!handleFailure(std::string("获取导航结果失败: ") + e.what())) {
        return BT::NodeStatus::FAILURE;
      }
      return BT::NodeStatus::RUNNING;
    }
  }

  if (result_pending_ && result_future_.valid() &&
    result_future_.wait_for(std::chrono::milliseconds(0)) ==
    std::future_status::ready)
  {
    const auto wrapped = result_future_.get();
    result_pending_ = false;
    goal_handle_.reset();
    if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
      arrived_ = true;
      RCLCPP_INFO(
        decisionLogger(), "[%s] 到达导航目标: (%.2f, %.2f)",
        name().c_str(), goal_.pose.position.x, goal_.pose.position.y);
      if (!context_->spin_region.empty() &&
        context_->regions.regionAt(
          goal_.pose.position.x, goal_.pose.position.y) == context_->spin_region)
      {
        context_->setSpinModeRequest(context_->spin_high_mode);
        RCLCPP_INFO(
          decisionLogger(),
          "[%s] 到达 '%s'，请求小陀螺高速模式 (mode=%u)",
          name().c_str(), context_->spin_region.c_str(),
          static_cast<unsigned>(context_->spin_high_mode));
      }
      return holdSatisfied() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
    }
    std::ostringstream reason;
    reason << "导航动作结束但未成功 (code=" << static_cast<int>(wrapped.code) << ")";
    if (!handleFailure(reason.str())) {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  if (!blocked && now - started_at_ >
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeout_s_)))
  {
    RCLCPP_ERROR(
      decisionLogger(), "[%s] 导航超时 %.1f s，取消目标", name().c_str(), timeout_s_);
    cancelActiveGoal();
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::RUNNING;
}

void NavigateGoalNode::onHalted()
{
  RCLCPP_INFO(
    decisionLogger(), "[%s] 行为树分支切换，取消当前导航目标: (%.2f, %.2f)",
    name().c_str(), goal_.pose.position.x, goal_.pose.position.y);
  waiting_spin_down_ = false;
  spin_low_active_ = false;
  cancelActiveGoal();
  blocked_logged_ = false;
}

// ---------------------------------------------------------------------------
// GoToWaypoint
// ---------------------------------------------------------------------------
GoToWaypoint::GoToWaypoint(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context,
  rclcpp_action::Client<NavigateToPose>::SharedPtr client)
: NavigateGoalNode(name, config, std::move(context), std::move(client))
{
}

BT::PortsList GoToWaypoint::providedPorts()
{
  auto ports = basePorts();
  ports.insert(BT::InputPort<int>("waypoint_index", 0, "waypoint CSV 索引"));
  return ports;
}

bool GoToWaypoint::resolveGoal(geometry_msgs::msg::PoseStamped & goal)
{
  const auto index_res = getInput<int>("waypoint_index");
  if (!index_res) {
    RCLCPP_ERROR(decisionLogger(), "[%s] 读取 waypoint_index 失败", name().c_str());
    return false;
  }
  const int index = index_res.value();
  if (index < 0 || index >= static_cast<int>(context_->waypoints.size())) {
    RCLCPP_ERROR(
      decisionLogger(), "[%s] waypoint_index=%d 越界 (size=%zu)",
      name().c_str(), index, context_->waypoints.size());
    return false;
  }
  goal = poseFromWaypoint(context_->waypoints[static_cast<std::size_t>(index)]);
  return true;
}

// ---------------------------------------------------------------------------
// GoToRegion
// ---------------------------------------------------------------------------
GoToRegion::GoToRegion(
  const std::string & name, const BT::NodeConfig & config,
  std::shared_ptr<DecisionContext> context,
  rclcpp_action::Client<NavigateToPose>::SharedPtr client)
: NavigateGoalNode(name, config, std::move(context), std::move(client))
{
}

BT::PortsList GoToRegion::providedPorts()
{
  auto ports = basePorts();
  ports.insert(BT::InputPort<std::string>("region", "目标区域 id"));
  ports.insert(BT::InputPort<std::string>(
    "hold_until", "none", "到达后保持条件: none/zone_captured/defence_ended/hp_recovered"));
  ports.insert(BT::InputPort<double>("recover_hp", 350.0, "hp_recovered 条件阈值"));
  return ports;
}

bool GoToRegion::resolveGoal(geometry_msgs::msg::PoseStamped & goal)
{
  const auto region_res = getInput<std::string>("region");
  if (!region_res || region_res.value().empty()) {
    RCLCPP_ERROR(decisionLogger(), "[%s] 读取 region 端口失败", name().c_str());
    return false;
  }
  const std::string & region_id = region_res.value();
  if (context_->regions.find(region_id) == nullptr) {
    RCLCPP_ERROR(
      decisionLogger(), "[%s] region.yaml 中不存在区域 '%s'",
      name().c_str(), region_id.c_str());
    return false;
  }
  for (std::size_t i = 0; i < context_->waypoints.size(); ++i) {
    const auto & waypoint = context_->waypoints[i];
    if (context_->regions.regionAt(waypoint.x, waypoint.y) == region_id) {
      goal = poseFromWaypoint(waypoint);
      RCLCPP_INFO(
        decisionLogger(), "[%s] 区域 '%s' 选中航点[%zu]: (%.2f, %.2f)",
        name().c_str(), region_id.c_str(), i, waypoint.x, waypoint.y);
      return true;
    }
  }
  RCLCPP_ERROR(
    decisionLogger(), "[%s] 没有航点落在区域 '%s' 内",
    name().c_str(), region_id.c_str());
  return false;
}

bool GoToRegion::holdSatisfied()
{
  const auto hold = getInput<std::string>("hold_until");
  if (!hold || hold.value().empty() || hold.value() == "none") {
    return true;
  }
  if (hold.value() == "zone_captured") {
    return context_->zoneCaptured();
  }
  if (hold.value() == "defence_ended") {
    return context_->defenceEnded();
  }
  if (hold.value() == "hp_recovered") {
    const auto recover = getInput<double>("recover_hp");
    return context_->hpAtLeast(recover ? recover.value() : 350.0);
  }
  RCLCPP_WARN(
    decisionLogger(), "[%s] 未知 hold_until='%s'，按 none 处理",
    name().c_str(), hold.value().c_str());
  return true;
}

void registerDecisionNodes(
  BT::BehaviorTreeFactory & factory,
  std::shared_ptr<DecisionContext> context,
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client)
{
  factory.registerNodeType<RefereeGuard>("RefereeGuard", context);
  factory.registerNodeType<EngageTarget>("EngageTarget", context);
  factory.registerNodeType<HpBelow>("HpBelow", context);
  factory.registerNodeType<ZoneMissing>("ZoneMissing", context);
  factory.registerNodeType<DefenceActive>("DefenceActive", context);
  factory.registerNodeType<WaitDuration>("WaitDuration");
  factory.registerNodeType<GetCurrentWaypoint>("GetCurrentWaypoint", context);
  factory.registerNodeType<NextWaypoint>("NextWaypoint", context);

  factory.registerBuilder<GoToWaypoint>(
    "GoToWaypoint",
    [context, nav_client](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<GoToWaypoint>(name, config, context, nav_client);
    });
  factory.registerBuilder<GoToRegion>(
    "GoToRegion",
    [context, nav_client](const std::string & name, const BT::NodeConfig & config) {
      return std::make_unique<GoToRegion>(name, config, context, nav_client);
    });
}

}  // namespace sentry_decision
