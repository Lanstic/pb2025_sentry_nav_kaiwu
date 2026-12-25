#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/condition_node.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "sentry_decision/decision_context.hpp"

namespace sentry_decision
{

/// Returns RUNNING while referee data is stale (and sets WAIT_REFEREE),
/// FAILURE as soon as fresh data is available so lower-priority branches run.
class RefereeGuard : public BT::ConditionNode
{
public:
  RefereeGuard(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<DecisionContext> context_;
};

class HpBelow : public BT::ConditionNode
{
public:
  HpBelow(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<DecisionContext> context_;
};

class ZoneMissing : public BT::ConditionNode
{
public:
  ZoneMissing(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<DecisionContext> context_;
};

class DefenceActive : public BT::ConditionNode
{
public:
  DefenceActive(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<DecisionContext> context_;
};

/// Auto-aim target override: while autoaim reports a fresh engaged target,
/// holds this branch RUNNING so ReactiveFallback halts/cancels navigation.
/// Spin mode is deliberately left unchanged (small-spin keeps running).
class EngageTarget : public BT::ConditionNode
{
public:
  EngageTarget(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<DecisionContext> context_;
};

class WaitDuration : public BT::StatefulActionNode
{
public:
  WaitDuration(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::chrono::steady_clock::time_point deadline_{};
};

class GetCurrentWaypoint : public BT::SyncActionNode
{
public:
  GetCurrentWaypoint(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<DecisionContext> context_;
};

class NextWaypoint : public BT::SyncActionNode
{
public:
  NextWaypoint(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  std::shared_ptr<DecisionContext> context_;
};

class NavigateGoalNode : public BT::StatefulActionNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::Client<NavigateToPose>::GoalHandle;

  NavigateGoalNode(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context,
    rclcpp_action::Client<NavigateToPose>::SharedPtr client);
  ~NavigateGoalNode() override = default;

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

  static BT::PortsList basePorts();

protected:
  virtual bool resolveGoal(geometry_msgs::msg::PoseStamped & goal) = 0;
  /// Called after navigation succeeds; false means stay RUNNING (hold state).
  virtual bool holdSatisfied() {return true;}

  std::shared_ptr<DecisionContext> context_;

private:
  void sendCurrentGoal();
  void scheduleRetry();
  void cancelActiveGoal();
  void resetActive();
  bool handleFailure(const std::string & reason);

  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  geometry_msgs::msg::PoseStamped goal_;
  GoalHandle::SharedPtr goal_handle_;
  std::shared_future<GoalHandle::SharedPtr> goal_response_future_;
  std::shared_future<GoalHandle::WrappedResult> result_future_;
  bool response_pending_{false};
  bool result_pending_{false};
  bool waiting_retry_{false};
  bool blocked_logged_{false};
  bool arrived_{false};
  bool waiting_spin_down_{false};
  bool spin_low_active_{false};
  bool spin_wait_logged_{false};
  std::chrono::steady_clock::time_point spin_down_started_{};
  std::chrono::steady_clock::time_point spin_low_since_{};
  int retry_count_{0};
  int max_retries_{2};
  double retry_wait_s_{1.0};
  double timeout_s_{60.0};
  std::chrono::steady_clock::time_point started_at_{};
  std::chrono::steady_clock::time_point last_tick_{};
  std::chrono::steady_clock::time_point retry_at_{};
};

class GoToWaypoint : public NavigateGoalNode
{
public:
  GoToWaypoint(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context,
    rclcpp_action::Client<NavigateToPose>::SharedPtr client);
  static BT::PortsList providedPorts();

protected:
  bool resolveGoal(geometry_msgs::msg::PoseStamped & goal) override;
};

class GoToRegion : public NavigateGoalNode
{
public:
  GoToRegion(
    const std::string & name, const BT::NodeConfig & config,
    std::shared_ptr<DecisionContext> context,
    rclcpp_action::Client<NavigateToPose>::SharedPtr client);
  static BT::PortsList providedPorts();

protected:
  bool resolveGoal(geometry_msgs::msg::PoseStamped & goal) override;
  bool holdSatisfied() override;
};

void registerDecisionNodes(
  BT::BehaviorTreeFactory & factory,
  std::shared_ptr<DecisionContext> context,
  rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr nav_client);

}  // namespace sentry_decision
