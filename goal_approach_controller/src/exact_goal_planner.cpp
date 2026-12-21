#include "goal_approach_controller/exact_endpoint.hpp"
#include "goal_approach_controller/goal_occupancy.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_theta_star_planner/theta_star_planner.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace goal_approach_controller
{
class ExactGoalPlanner : public nav2_theta_star_planner::ThetaStarPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    ThetaStarPlanner::configure(parent, name, tf, costmap_ros);
    auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("ExactGoalPlanner parent node expired");
    }
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".goal_occupied_cost", rclcpp::ParameterValue(250.0));
    node->get_parameter(name + ".goal_occupied_cost", goal_occupied_cost_);
    if (!std::isfinite(goal_occupied_cost_) || goal_occupied_cost_ < 0.0) {
      throw std::runtime_error("ExactGoalPlanner invalid goal_occupied_cost");
    }
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    unsigned int goal_cost = 0;
    if (isGoalOccupied(goal, goal_cost)) {
      if (clock_) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 2000,
          "Goal (%.2f, %.2f) is occupied (cost=%u); returning a waiting path and holding still",
          goal.pose.position.x, goal.pose.position.y, goal_cost);
      }
      return makeWaitingPath(start, goal);
    }
    try {
      auto path = ThetaStarPlanner::createPlan(start, goal);
      if (path.poses.empty()) {
        if (startCellAllowsWaiting(start)) {
          logWaitingForUnreachableGoal(start, goal, "empty path");
          return makeWaitingPath(start, goal);
        }
        throw nav2_core::PlannerException("Empty path from unsafe start");
      }
      if (planner_ && planner_->costmap_) {
        alignEndpoint(*planner_->costmap_, path, goal);
      }
      return path;
    } catch (const nav2_core::PlannerException & error) {
      // If the robot itself is occupying/inside an unsafe (lethal or inscribed)
      // costmap cell, keep the failure so recovery/proactive escape can free it.
      // Otherwise the requested goal/path is unreachable: hold still and wait
      // for the environment to clear instead of running an escape behavior.
      if (!startCellAllowsWaiting(start)) {
        throw;
      }
      logWaitingForUnreachableGoal(start, goal, error.what());
      return makeWaitingPath(start, goal);
    }
  }

private:
  bool startCellAllowsWaiting(const geometry_msgs::msg::PoseStamped & start) const
  {
    if (!planner_ || !planner_->costmap_) {
      return false;
    }
    const double x = start.pose.position.x;
    const double y = start.pose.position.y;
    if (!std::isfinite(x) || !std::isfinite(y)) {
      return false;
    }
    auto * costmap = planner_->costmap_;
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap->worldToMap(x, y, mx, my)) {
      return false;
    }
    const unsigned int cost = static_cast<unsigned int>(costmap->getCost(mx, my));
    // Theta* treats cost < 252 as traversable. When the robot is already in a
    // lethal/inscribed cell (>= 252), recovery or proactive escape is allowed.
    return !isBlockedCellCost(cost, 252.0);
  }

  void logWaitingForUnreachableGoal(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::string & reason) const
  {
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "Goal (%.2f, %.2f) is unreachable from (%.2f, %.2f) (%s); "
        "waiting in place until a path is available",
        goal.pose.position.x, goal.pose.position.y,
        start.pose.position.x, start.pose.position.y, reason.c_str());
    }
  }

  bool isGoalOccupied(
    const geometry_msgs::msg::PoseStamped & goal, unsigned int & goal_cost) const
  {
    goal_cost = 0;
    if (!planner_ || !planner_->costmap_) {
      return false;
    }
    const double x = goal.pose.position.x;
    const double y = goal.pose.position.y;
    if (!std::isfinite(x) || !std::isfinite(y)) {
      return false;
    }
    auto * costmap = planner_->costmap_;
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap->worldToMap(x, y, mx, my)) {
      return false;
    }
    goal_cost = static_cast<unsigned int>(costmap->getCost(mx, my));
    return isBlockedCellCost(goal_cost, goal_occupied_cost_);
  }

  nav_msgs::msg::Path makeWaitingPath(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = goal.header.frame_id.empty() ?
      start.header.frame_id : goal.header.frame_id;
    if (clock_) {
      path.header.stamp = clock_->now();
    } else {
      path.header.stamp = goal.header.stamp;
    }
    auto start_pose = start;
    auto goal_pose = goal;
    start_pose.header.frame_id = path.header.frame_id;
    goal_pose.header.frame_id = path.header.frame_id;
    start_pose.header.stamp = path.header.stamp;
    goal_pose.header.stamp = path.header.stamp;
    start_pose.pose.position.z = kWaitingPathMarkerZ;
    path.poses.push_back(start_pose);
    path.poses.push_back(goal_pose);
    return path;
  }

  double goal_occupied_cost_{250.0};
};
}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(goal_approach_controller::ExactGoalPlanner, nav2_core::GlobalPlanner)
