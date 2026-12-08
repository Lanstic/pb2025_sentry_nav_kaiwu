#ifndef GOAL_APPROACH_CONTROLLER__APPROACH_SPEED_HPP_
#define GOAL_APPROACH_CONTROLLER__APPROACH_SPEED_HPP_

#include <cmath>

#include "geometry_msgs/msg/twist.hpp"

namespace goal_approach_controller
{

inline void limitApproachSpeed(geometry_msgs::msg::Twist & twist, double max_speed)
{
  const double speed = std::hypot(twist.linear.x, twist.linear.y);
  if (speed > max_speed) {
    const double scale = max_speed / speed;
    twist.linear.x *= scale;
    twist.linear.y *= scale;
    twist.angular.z *= scale;
  }
}

}  // namespace goal_approach_controller

#endif  // GOAL_APPROACH_CONTROLLER__APPROACH_SPEED_HPP_
