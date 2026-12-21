#pragma once

#include <nav2_core/smoother.hpp>
#include <nav2_costmap_2d/costmap_subscriber.hpp>
#include <nav2_costmap_2d/footprint_subscriber.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <memory>
#include <string>

namespace pb_minimum_snap_smoother
{

class MinimumSnapSmoother : public nav2_core::Smoother
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub) override;
  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}
  bool smooth(nav_msgs::msg::Path & path, const rclcpp::Duration & max_time) override;

private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  double obstacle_cost_threshold_{200.0};
  double simplify_tolerance_{0.05};
  double control_spacing_{0.6};
  int max_control_points_{30};
  double max_speed_{1.2};
  double max_acc_{4.5};
  double corridor_range_{2.5};
  int collision_iterations_{4};
  double time_limit_{1.0};
  bool strict_collision_{true};
  bool norm_time_{false};
  bool constrain_init_velocity_{false};
};

}  // namespace pb_minimum_snap_smoother
