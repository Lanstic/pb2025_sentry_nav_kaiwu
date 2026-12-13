#ifndef GOAL_APPROACH_CONTROLLER__EXACT_ENDPOINT_HPP_
#define GOAL_APPROACH_CONTROLLER__EXACT_ENDPOINT_HPP_

#include <algorithm>
#include <cmath>
#include <mutex>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav_msgs/msg/path.hpp"

namespace goal_approach_controller
{
// Preserve the route, orientation and goal cell. Reject even a diagonal shortcut
// through an inscribed, unknown or lethal cell in the last segment's bounding box.
inline bool alignEndpoint(
  nav2_costmap_2d::Costmap2D & grid, nav_msgs::msg::Path & path,
  const geometry_msgs::msg::PoseStamped & goal)
{
  if (path.poses.size() < 2 || goal.header.frame_id.empty() ||
    path.header.frame_id != goal.header.frame_id)
  {
    return false;
  }
  auto & end = path.poses.back().pose.position;
  const auto & prev = path.poses[path.poses.size() - 2].pose.position;
  const auto & target = goal.pose.position;
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid.getMutex());
  auto locate = [&grid](const auto & p, unsigned int & x, unsigned int & y) {
      return std::isfinite(p.x) && std::isfinite(p.y) && grid.worldToMap(p.x, p.y, x, y);
    };
  unsigned int x0, y0, x1, y1, gx, gy;
  if (!locate(prev, x0, y0) || !locate(end, x1, y1) || !locate(target, gx, gy) ||
    gx != x1 || gy != y1)
  {
    return false;
  }
  for (auto y = std::min(y0, gy); y <= std::max(y0, gy); ++y) {
    for (auto x = std::min(x0, gx); x <= std::max(x0, gx); ++x) {
      if (grid.getCost(x, y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        return false;
      }
    }
  }
  end.x = target.x;
  end.y = target.y;
  return true;
}
}  // namespace goal_approach_controller
#endif  // GOAL_APPROACH_CONTROLLER__EXACT_ENDPOINT_HPP_
