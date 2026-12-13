#include <gtest/gtest.h>
#include "goal_approach_controller/exact_endpoint.hpp"

namespace
{
using goal_approach_controller::alignEndpoint;
using nav2_costmap_2d::Costmap2D;

TEST(ExactEndpoint, OnlyChangesAnInCellSafeTerminalPoint)
{
  Costmap2D grid(8, 8, 0.05, 0., 0., 0);
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  geometry_msgs::msg::PoseStamped target;
  target.header = path.header;
  target.pose.position.x = .101;
  target.pose.position.y = .149;
  EXPECT_FALSE(alignEndpoint(grid, path, target));
  path.poses.resize(2, target);
  path.poses[0].pose.position.x = .075;
  path.poses[0].pose.position.y = .075;
  auto & end = path.poses.back().pose;
  end.position.x = .125;
  end.position.y = .125;
  end.orientation.w = .75;
  grid.setCost(1, 2, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(alignEndpoint(grid, path, target));
  EXPECT_DOUBLE_EQ(end.position.x, .125);
  grid.setCost(1, 2, 0);
  EXPECT_TRUE(alignEndpoint(grid, path, target));
  EXPECT_DOUBLE_EQ(end.position.x, .101);
  EXPECT_DOUBLE_EQ(end.position.y, .149);
  EXPECT_DOUBLE_EQ(end.orientation.w, .75);
  target.pose.position.x = .21;
  EXPECT_FALSE(alignEndpoint(grid, path, target));
  target.pose.position.x = .12;
  target.header.frame_id = "odom";
  EXPECT_FALSE(alignEndpoint(grid, path, target));
  target.header.frame_id = "map";
  grid.setCost(2, 2, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(alignEndpoint(grid, path, target));
}
}  // namespace
