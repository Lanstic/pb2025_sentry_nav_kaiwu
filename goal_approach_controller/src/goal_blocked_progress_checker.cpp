#include "goal_approach_controller/goal_blocked_progress_checker.hpp"

#include <cmath>
#include <stdexcept>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace goal_approach_controller
{
void GoalBlockedProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("GoalBlockedProgressChecker parent node expired");
  }
  plugin_name_ = plugin_name;
  clock_ = node->get_clock();

  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".required_movement_radius", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".movement_time_allowance", rclcpp::ParameterValue(4.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".goal_blocked_topic", rclcpp::ParameterValue("/goal_blocked"));
  node->get_parameter(plugin_name + ".required_movement_radius", radius_);
  double movement_time_allowance = 4.0;
  node->get_parameter(plugin_name + ".movement_time_allowance", movement_time_allowance);
  std::string goal_blocked_topic;
  node->get_parameter(plugin_name + ".goal_blocked_topic", goal_blocked_topic);

  if (!std::isfinite(radius_) || radius_ <= 0.0 ||
    !std::isfinite(movement_time_allowance) || movement_time_allowance < 0.0)
  {
    throw std::runtime_error("GoalBlockedProgressChecker invalid parameters");
  }
  time_allowance_ = rclcpp::Duration::from_seconds(movement_time_allowance);
  baseline_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
  baseline_pose_set_ = false;
  goal_blocked_.store(false);

  goal_blocked_sub_ = node->create_subscription<std_msgs::msg::Bool>(
    goal_blocked_topic, rclcpp::QoS(10),
    [this](std_msgs::msg::Bool::SharedPtr msg) {
      if (msg) {
        goal_blocked_.store(msg->data);
      }
    });
}

void GoalBlockedProgressChecker::reset()
{
  baseline_pose_set_ = false;
}

double GoalBlockedProgressChecker::poseDistance(
  const geometry_msgs::msg::Pose2D & a,
  const geometry_msgs::msg::Pose2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool GoalBlockedProgressChecker::isRobotMovedEnough(
  const geometry_msgs::msg::Pose2D & pose) const
{
  return poseDistance(baseline_pose_, pose) > radius_;
}

void GoalBlockedProgressChecker::resetBaselinePose(
  const geometry_msgs::msg::Pose2D & pose)
{
  baseline_pose_ = pose;
  baseline_time_ = clock_->now();
  baseline_pose_set_ = true;
}

bool GoalBlockedProgressChecker::check(geometry_msgs::msg::PoseStamped & current_pose)
{
  geometry_msgs::msg::Pose2D current;
  current.x = current_pose.pose.position.x;
  current.y = current_pose.pose.position.y;
  const auto & q = current_pose.pose.orientation;
  current.theta = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  // While the controller is holding still because the goal is occupied, restart
  // the progress window every cycle so waiting never triggers recovery.
  if (goal_blocked_.load()) {
    resetBaselinePose(current);
    return true;
  }

  if (!baseline_pose_set_) {
    resetBaselinePose(current);
    return true;
  }
  if (isRobotMovedEnough(current)) {
    resetBaselinePose(current);
    return true;
  }
  return (clock_->now() - baseline_time_) <= time_allowance_;
}
}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(
  goal_approach_controller::GoalBlockedProgressChecker, nav2_core::ProgressChecker)
