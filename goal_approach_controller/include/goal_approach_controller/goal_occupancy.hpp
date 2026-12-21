#ifndef GOAL_APPROACH_CONTROLLER__GOAL_OCCUPANCY_HPP_
#define GOAL_APPROACH_CONTROLLER__GOAL_OCCUPANCY_HPP_

#include <cmath>
#include <limits>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav_msgs/msg/path.hpp"

namespace goal_approach_controller
{
// Marker stored in the first pose z coordinate of the placeholder path returned
// while the requested goal cell is occupied. The controller recognizes this
// path, holds a zero velocity command and waits for a fresh free plan.
inline constexpr double kWaitingPathMarkerZ = -999.0;

inline bool isWaitingPath(const nav_msgs::msg::Path & path)
{
  return !path.poses.empty() &&
         std::isfinite(path.poses.front().pose.position.z) &&
         std::abs(path.poses.front().pose.position.z - kWaitingPathMarkerZ) < 1e-6;
}

inline bool isBlockedCellCost(double cost, double threshold = 250.0)
{
  return std::isfinite(cost) &&
         std::abs(cost - static_cast<double>(nav2_costmap_2d::NO_INFORMATION)) > 0.5 &&
         cost >= threshold;
}

inline bool isBlockedCellCost(unsigned int cost, double threshold = 250.0)
{
  return cost != static_cast<unsigned int>(nav2_costmap_2d::NO_INFORMATION) &&
         static_cast<double>(cost) >= threshold;
}
}  // namespace goal_approach_controller

#endif  // GOAL_APPROACH_CONTROLLER__GOAL_OCCUPANCY_HPP_
