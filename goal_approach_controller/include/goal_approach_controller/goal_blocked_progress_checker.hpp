#ifndef GOAL_APPROACH_CONTROLLER__GOAL_BLOCKED_PROGRESS_CHECKER_HPP_
#define GOAL_APPROACH_CONTROLLER__GOAL_BLOCKED_PROGRESS_CHECKER_HPP_

#include <atomic>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav2_core/progress_checker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/bool.hpp"

namespace goal_approach_controller
{
// Progress checker that pauses its stall timer while the controller reports
// that the goal cell is occupied and the robot is intentionally holding still.
class GoalBlockedProgressChecker : public nav2_core::ProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;
  void reset() override;

private:
  bool isRobotMovedEnough(const geometry_msgs::msg::Pose2D & pose) const;
  void resetBaselinePose(const geometry_msgs::msg::Pose2D & pose);
  static double poseDistance(
    const geometry_msgs::msg::Pose2D & a,
    const geometry_msgs::msg::Pose2D & b);

  rclcpp::Clock::SharedPtr clock_;
  double radius_{0.25};
  rclcpp::Duration time_allowance_{4, 0};
  geometry_msgs::msg::Pose2D baseline_pose_;
  rclcpp::Time baseline_time_{0, 0, RCL_ROS_TIME};
  bool baseline_pose_set_{false};
  std::atomic<bool> goal_blocked_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr goal_blocked_sub_;
  std::string plugin_name_;
};
}  // namespace goal_approach_controller

#endif  // GOAL_APPROACH_CONTROLLER__GOAL_BLOCKED_PROGRESS_CHECKER_HPP_
