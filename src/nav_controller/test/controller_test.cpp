#include "nav_controller/controller_core.hpp"

#include <cmath>

#include <gtest/gtest.h>

namespace warehouse::controller {
namespace {

const auto clear = [](const Pose &) { return false; };

TEST(Controller, ProjectsAndInterpolatesAcrossSegments) {
  const auto target = selectLookahead({{0, 0}, {1, 0}, {1, 2}}, {0.6, 0.1}, 0, 0.9, 3);
  EXPECT_NEAR(target.point.x, 1.0, 1e-9);
  EXPECT_NEAR(target.point.y, 0.5, 1e-9);
  EXPECT_NEAR(target.remaining_m, 2.4, 1e-9);
  EXPECT_EQ(target.segment, 0U);
}

TEST(Controller, PurePursuitCurvatureMatchesRobotFrameGeometry) {
  Options o;
  o.min_lookahead_m = o.max_lookahead_m = std::hypot(1, 0.5);
  const auto result = compute({{0, 0}, {1, 0.5}}, 0, {{0, 0}, 0}, {}, 0, 2, o, clear);
  ASSERT_GT(result.velocity.linear_m_s, 0);
  EXPECT_NEAR(result.velocity.angular_rad_s / result.velocity.linear_m_s, 0.8, 1e-9);
}

TEST(Controller, EnforcesAccelerationAndLimitsOnAHeadingTurn) {
  const Options options;
  const auto result = compute({{0, 0}, {0, 4}}, 0, {{0, 0}, 0}, {}, 0, 0.1, options, clear);
  EXPECT_DOUBLE_EQ(result.velocity.linear_m_s, 0.0);
  EXPECT_NEAR(result.velocity.angular_rad_s, options.max_angular_accel_rad_s2 * 0.1, 1e-9);
  const auto straight = compute({{0, 0}, {4, 0}}, 0, {{0, 0}, 0}, {}, 0, 0.1, options, clear);
  EXPECT_NEAR(straight.velocity.linear_m_s, options.max_linear_accel_m_s2 * 0.1, 1e-9);
  const auto saturated = compute({{0, 0}, {4, 0}}, 0, {{0, 0}, 0}, {}, 0, 10, options, clear);
  EXPECT_DOUBLE_EQ(saturated.velocity.linear_m_s, options.max_linear_m_s);
}

TEST(Controller, SlowsOnGoalApproachAndTurnsToFinalHeading) {
  const std::vector<Point> path{{0, 0}, {1, 0}};
  const Options options;
  const auto far = compute(path, 0, {{0, 0}, 0}, {}, 0, 1, options, clear);
  const auto near = compute(path, 0, {{0.8, 0}, 0}, {}, 0, 1, options, clear);
  const auto turn = compute(path, 1, {{0.98, 0}, 0}, {}, 0, 1, options, clear);
  EXPECT_LT(near.velocity.linear_m_s, far.velocity.linear_m_s);
  EXPECT_GT(near.velocity.linear_m_s, 0);
  EXPECT_DOUBLE_EQ(turn.velocity.linear_m_s, 0);
  EXPECT_GT(turn.velocity.angular_rad_s, 0);
}

TEST(Controller, RejectsACollisionOnTheProjectedCommandArc) {
  Options o;
  o.min_lookahead_m = o.max_lookahead_m = std::hypot(1, 0.5);
  o.collision_horizon_s = 1.0;
  const auto blocked =
      compute({{0, 0}, {1, 0.5}}, 0, {{0, 0}, 0}, {0.22, 0.176}, 0, 0.05, o,
              [](const Pose &pose) { return pose.position.x >= 0.10 && pose.position.y > 0; });
  EXPECT_TRUE(blocked.blocked);
  EXPECT_EQ(blocked.velocity.linear_m_s, 0);
  EXPECT_EQ(blocked.velocity.angular_rad_s, 0);
}

TEST(Controller, FollowsTheNearLegWhenThePursuitArcCutsACorner) {
  Options options;
  options.min_lookahead_m = options.max_lookahead_m = 0.32;
  options.collision_horizon_s = 1.5;
  const auto result =
      compute({{0, 0}, {0.16, 0}, {0.16, 0.5}}, 0, {{0, 0}, 0}, {}, 0, 1, options,
              [](const Pose &pose) { return pose.position.x < 0.13 && pose.position.y > 0.02; });
  EXPECT_FALSE(result.blocked);
  EXPECT_GT(result.velocity.linear_m_s, 0);
  EXPECT_DOUBLE_EQ(result.velocity.angular_rad_s, 0);
}

TEST(Controller, TurnsTowardThePathWhenForwardArcsAreBlocked) {
  const Options options;
  const auto result = compute({{0, 0}, {1, 0.5}}, 0, {{0, 0}, 0}, {}, 0, 1, options,
                              [](const Pose &pose) { return pose.position.x > 0.04; });
  EXPECT_FALSE(result.blocked);
  EXPECT_DOUBLE_EQ(result.velocity.linear_m_s, 0.0);
  EXPECT_GT(result.velocity.angular_rad_s, 0.0);
}

TEST(Controller, IntegratesUnicycleArc) {
  const double half_turn = std::acos(-1.0) / 2;
  const auto pose = advance({{0, 0}, 0}, {1, 1}, half_turn);
  EXPECT_NEAR(pose.position.x, 1.0, 1e-9);
  EXPECT_NEAR(pose.position.y, 1.0, 1e-9);
  EXPECT_NEAR(pose.yaw_rad, half_turn, 1e-9);
}

} // namespace
} // namespace warehouse::controller
