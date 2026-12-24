#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "finenav_rotate_shim/rotate_shim.hpp"

namespace {
class TestWorldView final : public finenav::RotateShim::IWorldView {
public:
  std::function<bool(double)> collision = [](double) { return false; };
  mutable std::vector<double> checked_yaws;
  bool isCollision(double, double, double yaw) const override {
    checked_yaws.push_back(yaw);
    return collision(yaw);
  }
};

finenav::core::RobotState robotState(double yaw = 0.0) {
  finenav::core::RobotState state{};
  state.pose.orientation.w = std::cos(yaw / 2.0);
  state.pose.orientation.z = std::sin(yaw / 2.0);
  return state;
}

finenav::core::InputTrajectoryT<finenav::RotateShim> pathToNorth() {
  finenav::core::InputTrajectoryT<finenav::RotateShim> path;
  geometry_msgs::msg::Pose pose;
  pose.position.y = 1.0;
  path.poses.push_back(pose);
  return path;
}

finenav::RotateShim::Context context(const finenav::core::RobotState& state,
                                     const finenav::core::InputTrajectoryT<finenav::RotateShim>& path) {
  return {state, path};
}

TEST(RotateShim, EmptyPathWaitsAtCurrentPose) {
  finenav::RotateShim shim;
  shim.configure(finenav::RotateShim::ConfigType{});
  TestWorldView world;
  const finenav::core::InputTrajectoryT<finenav::RotateShim> path;
  const auto result = shim.plan(context(robotState(), path), world);
  ASSERT_TRUE(result);
  ASSERT_EQ(result->poses.size(), 1u);
  ASSERT_EQ(result->twists.size(), 1u);
  EXPECT_DOUBLE_EQ(result->poses.front().position.x, 0.0);
  EXPECT_DOUBLE_EQ(result->twists.front().linear.x, 0.0);
  EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.0);
  EXPECT_TRUE(world.checked_yaws.empty());
}

TEST(RotateShim, ClearArcRotatesAndChecksTarget) {
  finenav::RotateShim shim;
  shim.configure(finenav::RotateShim::ConfigType{});
  TestWorldView world;
  const auto path = pathToNorth();
  const auto result = shim.plan(context(robotState(), path), world);
  ASSERT_TRUE(result);
  ASSERT_EQ(result->twists.size(), 1u);
  EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.8);
  ASSERT_FALSE(world.checked_yaws.empty());
  EXPECT_DOUBLE_EQ(world.checked_yaws.front(), 0.0);
  EXPECT_DOUBLE_EQ(world.checked_yaws.back(), M_PI_2);
}

TEST(RotateShim, AlreadyAlignedReturnsNullopt) {
  finenav::RotateShim shim;
  shim.configure(finenav::RotateShim::ConfigType{});
  TestWorldView world;
  const auto path = pathToNorth();
  EXPECT_FALSE(shim.plan(context(robotState(M_PI_2), path), world));
  EXPECT_TRUE(world.checked_yaws.empty());
}

TEST(RotateShim, BlockedSamplesWaitAndResumeWhenClear) {
  for (const double blocked_yaw : {0.0, 0.75, M_PI_2}) {
    finenav::RotateShim shim;
    shim.configure(finenav::RotateShim::ConfigType{});
    TestWorldView world;
    world.collision = [blocked_yaw](double yaw) { return std::abs(yaw - blocked_yaw) < 1e-9; };
    const auto path = pathToNorth();
    auto result = shim.plan(context(robotState(), path), world);
    ASSERT_TRUE(result) << blocked_yaw;
    ASSERT_EQ(result->twists.size(), 1u);
    EXPECT_DOUBLE_EQ(result->twists.front().linear.x, 0.0) << blocked_yaw;
    EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.0) << blocked_yaw;
    world.collision = [](double) { return false; };
    result = shim.plan(context(robotState(), path), world);
    ASSERT_TRUE(result) << blocked_yaw;
    EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.8) << blocked_yaw;
  }
}

TEST(RotateShim, WrapAroundPiChecksShortestArcAndBlocksAtBoundary) {
  finenav::RotateShim shim;
  shim.configure(finenav::RotateShim::ConfigType{});
  TestWorldView world;
  finenav::core::InputTrajectoryT<finenav::RotateShim> path;
  geometry_msgs::msg::Pose target;
  const double target_yaw = -170.0 * M_PI / 180.0;
  target.position.x = std::cos(target_yaw);
  target.position.y = std::sin(target_yaw);
  path.poses.push_back(target);
  const auto ctx = context(robotState(170.0 * M_PI / 180.0), path);

  world.collision = [](double yaw) { return std::abs(yaw) > 3.10; };
  auto result = shim.plan(ctx, world);
  ASSERT_TRUE(result);
  ASSERT_EQ(result->twists.size(), 1u);
  EXPECT_DOUBLE_EQ(result->twists.front().linear.x, 0.0);
  EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.0);

  world.checked_yaws.clear();
  world.collision = [](double yaw) { return std::abs(yaw) < 0.5; };
  result = shim.plan(ctx, world);
  ASSERT_TRUE(result);
  ASSERT_EQ(result->twists.size(), 1u);
  EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.8);
  ASSERT_FALSE(world.checked_yaws.empty());
  EXPECT_TRUE(std::all_of(world.checked_yaws.begin(), world.checked_yaws.end(),
                          [](double yaw) { return std::abs(yaw) > 2.5; }));
}

TEST(RotateShim, CollisionOnOppositeArcDoesNotBlock) {
  finenav::RotateShim shim;
  shim.configure(finenav::RotateShim::ConfigType{});
  TestWorldView world;
  world.collision = [](double yaw) { return yaw < 0.0; };
  const auto path = pathToNorth();
  const auto result = shim.plan(context(robotState(), path), world);
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result->twists.front().angular.z, 0.8);
  EXPECT_TRUE(std::all_of(world.checked_yaws.begin(), world.checked_yaws.end(),
                          [](double yaw) { return yaw >= 0.0; }));
}
}
