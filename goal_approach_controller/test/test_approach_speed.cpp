#include <gtest/gtest.h>
#include <geometry_msgs/msg/twist.hpp>

#include "goal_approach_controller/approach_speed.hpp"

using goal_approach_controller::limitApproachSpeed;

TEST(ApproachSpeed, capsTranslationWithoutChangingItsDirection)
{
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = -0.3;
  cmd.linear.y = 0.4;
  cmd.angular.z = 0.5;

  limitApproachSpeed(cmd, 0.2);

  EXPECT_NEAR(cmd.linear.x, -0.12, 1e-9);
  EXPECT_NEAR(cmd.linear.y, 0.16, 1e-9);
  EXPECT_NEAR(cmd.angular.z, 0.2, 1e-9);
}

TEST(ApproachSpeed, keepsSlowAndZeroTranslationCommands)
{
  geometry_msgs::msg::Twist cmd;
  cmd.angular.z = 0.4;
  limitApproachSpeed(cmd, 0.2);
  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(cmd.angular.z, 0.4);

  cmd.linear.y = 0.1;
  limitApproachSpeed(cmd, 0.2);
  EXPECT_DOUBLE_EQ(cmd.linear.y, 0.1);
  EXPECT_DOUBLE_EQ(cmd.angular.z, 0.4);
}
