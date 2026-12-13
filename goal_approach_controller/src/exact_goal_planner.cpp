#include "goal_approach_controller/exact_endpoint.hpp"
#include "nav2_theta_star_planner/theta_star_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace goal_approach_controller
{
class ExactGoalPlanner : public nav2_theta_star_planner::ThetaStarPlanner
{
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    auto path = ThetaStarPlanner::createPlan(start, goal);
    if (planner_ && planner_->costmap_) {
      alignEndpoint(*planner_->costmap_, path, goal);
    }
    return path;
  }
};
}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(goal_approach_controller::ExactGoalPlanner, nav2_core::GlobalPlanner)
