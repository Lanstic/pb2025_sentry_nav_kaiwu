#ifndef GOAL_APPROACH_CONTROLLER__APPROACH_SPEED_HPP_
#define GOAL_APPROACH_CONTROLLER__APPROACH_SPEED_HPP_

#include <cmath>

#include "geometry_msgs/msg/twist.hpp"

namespace goal_approach_controller
{

inline void limitApproachSpeed(
  geometry_msgs::msg::Twist & twist, double max_speed, double transition_fraction = 0.0)
{
  const double speed = std::hypot(twist.linear.x, twist.linear.y);
  if (speed > max_speed) {
    const double capped_scale = max_speed / speed;
    const double scale = capped_scale + (1.0 - capped_scale) * transition_fraction;
    twist.linear.x *= scale;
    twist.linear.y *= scale;
    twist.angular.z *= scale;
  }
}

}  // namespace goal_approach_controller

#endif  // GOAL_APPROACH_CONTROLLER__APPROACH_SPEED_HPP_
