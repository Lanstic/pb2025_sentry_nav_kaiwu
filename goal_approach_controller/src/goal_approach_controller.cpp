#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "goal_approach_controller/approach_speed.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"

namespace goal_approach_controller
{

// Port of the COD navigation controller wrapper. Keep the inner controller's
// direction and collision-checked path throughout the terminal approach.
class GoalApproachController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    auto node = parent.lock();
    if (!node) {
      throw nav2_core::PlannerException("GoalApproachController parent expired");
    }
    tf_ = tf;

    const std::string default_plugin = "nav2_mppi_controller::MPPIController";
    std::string inner_plugin;
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".inner_plugin", rclcpp::ParameterValue(default_plugin));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_distance", rclcpp::ParameterValue(1.5));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_velocity", rclcpp::ParameterValue(0.2));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_transition_distance", rclcpp::ParameterValue(0.0));
    node->get_parameter(name + ".inner_plugin", inner_plugin);
    node->get_parameter(name + ".approach_distance", approach_distance_);
    node->get_parameter(name + ".approach_velocity", approach_velocity_);
    node->get_parameter(name + ".approach_transition_distance", approach_transition_distance_);
    if (!std::isfinite(approach_distance_) || approach_distance_ < 0.0 ||
      !std::isfinite(approach_velocity_) || approach_velocity_ <= 0.0 ||
      !std::isfinite(approach_transition_distance_) || approach_transition_distance_ < 0.0 ||
      approach_transition_distance_ > approach_distance_ ||
      inner_plugin == "goal_approach_controller::GoalApproachController")
    {
      throw nav2_core::PlannerException("Invalid GoalApproachController configuration");
    }

    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");
    inner_ = loader_->createUniqueInstance(inner_plugin);
    inner_->configure(parent, name, tf, costmap);
    RCLCPP_INFO(
      node->get_logger(),
      "GoalApproachController wrapping %s; approach %.2f m/s within %.2f m (transition %.2f m)",
      inner_plugin.c_str(), approach_velocity_, approach_distance_, approach_transition_distance_);
  }

  void cleanup() override
  {
    inner_->cleanup();
    inner_.reset();
    loader_.reset();
    tf_.reset();
    goal_.reset();
  }

  void activate() override {inner_->activate();}
  void deactivate() override {inner_->deactivate();}

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    goal_.reset();
    if (!path.poses.empty()) {
      goal_ = path.poses.back();
      if (goal_->header.frame_id.empty()) {
        goal_->header.frame_id = path.header.frame_id;
      }
    }
    inner_->setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    auto cmd = inner_->computeVelocityCommands(pose, velocity, goal_checker);
    if (!goal_ || approach_distance_ == 0.0) {
      return cmd;
    }

    auto goal = *goal_;
    goal.header.stamp = pose.header.stamp;
    geometry_msgs::msg::PoseStamped goal_in_pose_frame;
    if (!nav2_util::transformPoseInTargetFrame(
        goal, goal_in_pose_frame, *tf_, pose.header.frame_id))
    {
      throw nav2_core::PlannerException("GoalApproachController could not transform the goal");
    }
    const double distance = std::hypot(
      goal_in_pose_frame.pose.position.x - pose.pose.position.x,
      goal_in_pose_frame.pose.position.y - pose.pose.position.y);
    if (distance < approach_distance_) {
      double transition_fraction = 0.0;
      if (approach_transition_distance_ > 0.0) {
        const double full_limit_distance = approach_distance_ - approach_transition_distance_;
        transition_fraction = std::clamp(
          (distance - full_limit_distance) / approach_transition_distance_, 0.0, 1.0);
      }
      limitApproachSpeed(cmd.twist, approach_velocity_, transition_fraction);
    }
    return cmd;
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    inner_->setSpeedLimit(speed_limit, percentage);
  }

private:
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  pluginlib::UniquePtr<nav2_core::Controller> inner_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::optional<geometry_msgs::msg::PoseStamped> goal_;
  double approach_distance_{1.5};
  double approach_velocity_{0.2};
  double approach_transition_distance_{0.0};
};

}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(goal_approach_controller::GoalApproachController, nav2_core::Controller)
