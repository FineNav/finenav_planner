// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

#include "finenav_detour_planner/detour_planner.hpp"

namespace {

using finenav::common::Position3D;
using finenav_detour_planner::DetourPlanner;
using finenav_detour_planner::IWorldView;

class TestMapView : public IWorldView {
public:
    TestMapView(int width, int height) : width_(width), height_(height), costs_(width * height) {}

    double getStepSize() const override { return 1.0; }
    bool isWalkable(const Position3D& p) const override { return getCost(p) < 1.0; }
    double getCost(const Position3D& p) const override {
        const int x = static_cast<int>(std::floor(p.x));
        const int y = static_cast<int>(std::floor(p.y));
        if (x < 0 || x >= width_ || y < 0 || y >= height_) return 1.0;
        return costs_[y * width_ + x];
    }
    void setCost(int x, int y, double cost) { costs_.at(y * width_ + x) = cost; }
    void setObstacle(int x, int y, bool blocked) { setCost(x, y, blocked ? 1.0 : 0.0); }

private:
    int width_, height_;
    std::vector<double> costs_;
};

DetourPlanner makePlanner(int release_frames = 5)
{
    DetourPlanner planner;
    DetourPlanner::ConfigType p;
    p.scan_distance_m      = 10.0;
    p.blockage_threshold   = 0.8;
    p.reconnect_offset_m   = 1.0;
    p.obstacle_cost_weight = 1.0;
    p.max_planning_time    = 1.0;
    p.blockage_release_frames = release_frames;
    planner.configure(p);
    return planner;
}

// Straight reference path along y = `y`, x from x0 to x1 at `spacing`.
std::vector<geometry_msgs::msg::Pose> makeRefPath(
    double x0, double x1, double y, double spacing = 0.5)
{
    std::vector<geometry_msgs::msg::Pose> poses;
    for (double x = x0; x <= x1 + 1e-9; x += spacing) {
        geometry_msgs::msg::Pose p;
        p.position.x    = x;
        p.position.y    = y;
        p.orientation.w = 1.0;
        poses.push_back(p);
    }
    return poses;
}

// PlanningContext stores const references into owned storage, so the owned
// RobotState / ref_traj must outlive every plan() call.  Bundle them so a
// temporary can convert to `const PlanningContext&` at each call site.
struct DetourTestCtx {
    finenav::core::RobotState robot_state;
    finenav::core::InputTrajectoryT<DetourPlanner> ref_traj;
    DetourPlanner::Context ctx{robot_state, ref_traj};

    DetourTestCtx(double rx, double ry, std::vector<geometry_msgs::msg::Pose> ref)
    {
        robot_state.pose.position.x = rx;
        robot_state.pose.position.y = ry;
        robot_state.pose.position.z = 0.0;
        robot_state.pose.orientation.w = 1.0;
        ref_traj.poses = std::move(ref);
    }

    operator const DetourPlanner::Context&() const
    {
        return ctx;
    }
};

inline DetourTestCtx makeCtx(
    double rx, double ry, std::vector<geometry_msgs::msg::Pose> ref)
{
    return DetourTestCtx{rx, ry, std::move(ref)};
}

void expectSamePath(const std::vector<geometry_msgs::msg::Pose>& a,
                    const std::vector<geometry_msgs::msg::Pose>& b)
{
    ASSERT_EQ(a.size(), b.size());
    for (size_t i = 0; i < a.size(); ++i) {
        EXPECT_NEAR(a[i].position.x, b[i].position.x, 1e-9);
        EXPECT_NEAR(a[i].position.y, b[i].position.y, 1e-9);
    }
}

}  // namespace

// =========================================================================
// Output contract
// =========================================================================

TEST(DetourPlanner, EmptyReference_ReturnsEmptyOutput)
{
    auto planner = makePlanner();
    TestMapView view(20, 10);

    auto result = planner.plan(makeCtx(0.5, 0.5, {}), view);
    ASSERT_TRUE(result.has_value());
    EXPECT_TRUE(result->poses.empty());
}

TEST(DetourPlanner, ClearPath_RobotAtStart_OutputIdentical)
{
    // Robot standing exactly on the first reference waypoint: re-anchoring
    // degenerates to the identity — output equals the reference.
    auto planner = makePlanner();
    TestMapView view(20, 10);

    const auto ref = makeRefPath(0.5, 15.5, 0.5);
    auto result = planner.plan(makeCtx(0.5, 0.5, ref), view);
    ASSERT_TRUE(result.has_value());
    expectSamePath(result->poses, ref);
}

TEST(DetourPlanner, ClearPath_RobotMidPath_DropsWaypointsBehind)
{
    // Robot on the path but halfway along it: output starts at the robot
    // and the reference prefix behind the robot is dropped.
    auto planner = makePlanner();
    TestMapView view(20, 10);

    const auto ref = makeRefPath(0.5, 15.5, 0.5);
    auto result = planner.plan(makeCtx(8.5, 0.5, ref), view);
    ASSERT_TRUE(result.has_value());
    ASSERT_GE(result->poses.size(), 2u);

    EXPECT_NEAR(result->poses.front().position.x, 8.5, 1e-6);
    EXPECT_NEAR(result->poses.front().position.y, 0.5, 1e-6);
    EXPECT_NEAR(result->poses.back().position.x, 15.5, 1e-6);

    for (const auto& p : result->poses)
        EXPECT_GE(p.position.x, 8.5 - 1e-6)
            << "Kept waypoint behind robot: x=" << p.position.x;
}

// =========================================================================
// Lethal blockage
// =========================================================================

TEST(DetourPlanner, HijackedRobot_ReanchorsFromRobot)
{
    // Robot displaced off the reference (manual override), with a wall
    // between it and the path.  The output must start at the robot and
    // reconnect to the reference around the wall.
    auto planner = makePlanner();
    TestMapView view(20, 10);
    // Wall row y=2, x=0..4: blocks the straight line from robot to path.
    for (int x = 0; x <= 4; ++x) view.setObstacle(x, 2, true);

    const auto ref = makeRefPath(0.5, 15.5, 0.5);
    auto result = planner.plan(makeCtx(2.5, 4.5, ref), view);
    ASSERT_TRUE(result.has_value());
    ASSERT_GE(result->poses.size(), 2u);

    // Starts at the (displaced) robot pose.
    EXPECT_NEAR(result->poses.front().position.x, 2.5, 1e-6);
    EXPECT_NEAR(result->poses.front().position.y, 4.5, 1e-6);

    // Never crosses the wall.
    for (const auto& p : result->poses)
        EXPECT_FALSE(p.position.x < 5.0 && p.position.y >= 2.0 && p.position.y < 3.0)
            << "Crossed wall at (" << p.position.x << ", " << p.position.y << ")";

    // Rejoins the reference and reaches its end.
    EXPECT_NEAR(result->poses.back().position.x, 15.5, 1e-6);
    EXPECT_NEAR(result->poses.back().position.y, 0.5, 1e-6);
}

TEST(DetourPlanner, LethalBlockage_DetoursAroundAndRejoins)
{
    auto planner = makePlanner();
    TestMapView view(20, 10);
    // Wall at x=8, rows y=0..2 — blocks the path, forces a detour over y=3.
    for (int y = 0; y <= 2; ++y) view.setObstacle(8, y, true);

    const auto ref = makeRefPath(0.5, 15.5, 0.5);
    auto result = planner.plan(makeCtx(2.5, 0.5, ref), view);
    ASSERT_TRUE(result.has_value());
    ASSERT_GE(result->poses.size(), 2u);

    // Output starts at the robot.
    EXPECT_NEAR(result->poses.front().position.x, 2.5, 1e-6);
    EXPECT_NEAR(result->poses.front().position.y, 0.5, 1e-6);

    // Ends at the reference end.
    EXPECT_NEAR(result->poses.back().position.x, 15.5, 1e-6);
    EXPECT_NEAR(result->poses.back().position.y, 0.5, 1e-6);

    // Never enters the wall column below the gap.
    for (const auto& p : result->poses)
        EXPECT_FALSE(p.position.x > 8.0 && p.position.x < 9.0 && p.position.y < 3.0)
            << "Entered wall at (" << p.position.x << ", " << p.position.y << ")";

    // The detour climbs over the wall (some point at y >= 3).
    bool climbed = false;
    for (const auto& p : result->poses)
        if (p.position.y >= 3.0) climbed = true;
    EXPECT_TRUE(climbed);
}

// =========================================================================
// Soft blockage (cost threshold)
// =========================================================================

TEST(DetourPlanner, SoftBlockage_TriggersOnCostThreshold)
{
    auto planner = makePlanner();
    TestMapView view(20, 10);
    // High cost (still walkable) on the path cell at x=8.
    view.setCost(8, 0, 0.95);

    const auto ref = makeRefPath(0.5, 15.5, 0.5);
    auto result = planner.plan(makeCtx(2.5, 0.5, ref), view);
    ASSERT_TRUE(result.has_value());

    // A detour happened: the output bulges away from the straight line
    // (the cost-weighted search sidesteps the expensive cell).
    bool bulged = false;
    for (const auto& p : result->poses)
        if (p.position.y > 1.0) bulged = true;
    EXPECT_TRUE(bulged);

    EXPECT_NEAR(result->poses.back().position.x, 15.5, 1e-6);
    EXPECT_NEAR(result->poses.back().position.y, 0.5, 1e-6);
}

// =========================================================================
// Long obstacle / fully blocked
// =========================================================================

TEST(DetourPlanner, LongObstacle_SkipsUnreachableCandidates_RejoinsBeyond)
{
    auto planner = makePlanner();
    TestMapView view(20, 10);
    // Wall covering x=6..10, rows y=0..2: candidates within
    // reconnect_offset_m of the blockage are unreachable (inside the wall)
    // and must be skipped automatically.
    for (int x = 6; x <= 10; ++x)
        for (int y = 0; y <= 2; ++y)
            view.setObstacle(x, y, true);

    const auto ref = makeRefPath(0.5, 15.5, 0.5);
    auto result = planner.plan(makeCtx(2.5, 0.5, ref), view);
    ASSERT_TRUE(result.has_value());

    // While crossing the wall span, the path must stay above it.
    for (const auto& p : result->poses)
        EXPECT_FALSE(p.position.x > 6.0 && p.position.x < 11.0 && p.position.y < 3.0)
            << "Entered wall at (" << p.position.x << ", " << p.position.y << ")";

    // Rejoins the reference beyond the wall and reaches its end.
    bool rejoined = false;
    for (const auto& p : result->poses)
        if (std::abs(p.position.y - 0.5) < 1e-6 && p.position.x >= 11.0) rejoined = true;
    EXPECT_TRUE(rejoined);
    EXPECT_NEAR(result->poses.back().position.x, 15.5, 1e-6);
}

TEST(DetourPlanner, FullyBlocked_PassesThrough)
{
    auto planner = makePlanner();
    TestMapView view(20, 10);
    // Wall across the full grid height at x=8 — no reconnect candidate is
    // reachable; the planner must warn and pass the reference through.
    for (int y = 0; y < 10; ++y) view.setObstacle(8, y, true);

    const auto ref = makeRefPath(0.5, 15.5, 0.5);
    auto result = planner.plan(makeCtx(2.5, 0.5, ref), view);
    ASSERT_TRUE(result.has_value());
    expectSamePath(result->poses, ref);
}

namespace {

// A long nose projects two cells ahead of the base, with no rear overhang.
// Only the view knows the dimensions. A point can follow the tight elbow.
class LongBodyView : public TestMapView {
public:
    LongBodyView() : TestMapView(16, 12) {
        for (int x = 6; x <= 8; ++x) {
            for (int y : {0, 1, 3}) setObstacle(x, y, true);
        }
        setObstacle(10, 2, true);
    }
    bool supportsPoseCheck() const override { return true; }
    bool isPoseWalkable(double x, double y, double yaw) const override {
        for (double d = 0.0; d <= 2.0; d += 0.5) {
            if (!isWalkable({x + d * std::cos(yaw), y + d * std::sin(yaw), 0.0}))
                return false;
        }
        return true;
    }
};

TEST(DetourPlanner, LongBodyBypassesNarrowElbow)
{
    LongBodyView view;
    auto ref = makeRefPath(2.5, 9.5, 2.5, 1.0);
    for (double y = 3.5; y <= 7.5; ++y) {
        auto pose = ref.back();
        pose.position.y = y;
        ref.push_back(pose);
    }
    for (const auto& p : ref) ASSERT_TRUE(view.isWalkable({p.position.x, p.position.y, 0.0}));
    ASSERT_FALSE(view.isPoseWalkable(8.5, 2.5, 0.0));
    ASSERT_TRUE(view.isPoseWalkable(8.5, 2.5, std::numbers::pi));
    auto planner = makePlanner();
    auto result = planner.plan(makeCtx(2.5, 2.5, ref), view);
    ASSERT_TRUE(result);
    ASSERT_GE(result->poses.size(), 3u);
    EXPECT_EQ(result->poses.front(), ref.front());
    EXPECT_EQ(result->poses.back(), ref.back());
    bool bypassed = false;
    for (std::size_t i = 1; i < result->poses.size(); ++i) {
        const auto& prev = result->poses[i - 1].position;
        const auto& p = result->poses[i].position;
        const double yaw = std::atan2(p.y - prev.y, p.x - prev.x);
        EXPECT_TRUE(view.isPoseWalkable(p.x, p.y, yaw)) << p.x << ", " << p.y;
        if (p.x == 7.5 && p.y >= 4.5) bypassed = true;
    }
    EXPECT_TRUE(bypassed);
}

TEST(DetourPlanner, ScanUsesOutgoingTangentLastSegmentAndSinglePointRobotYaw)
{
    struct YawView : TestMapView {
        YawView() : TestMapView(12, 12) {}
        bool supportsPoseCheck() const override { return true; }
        bool isPoseWalkable(double, double, double yaw) const override {
            queries.push_back(yaw);
            return true;
        }
        mutable std::vector<double> queries;
    } view;
    auto planner = makePlanner();
    auto ref = makeRefPath(2.5, 3.5, 2.5, 1.0);
    auto last = ref.back();
    last.position.y += 1.0;
    ref.push_back(last);
    ASSERT_TRUE(planner.plan(makeCtx(2.5, 2.5, ref), view));
    ASSERT_GE(view.queries.size(), 3u);
    EXPECT_DOUBLE_EQ(view.queries[0], 0.0);
    EXPECT_DOUBLE_EQ(view.queries[1], std::numbers::pi / 2);
    EXPECT_DOUBLE_EQ(view.queries[2], std::numbers::pi / 2);

    view.queries.clear();
    const auto duplicates = makeCtx(2.5, 2.5, {ref.front(), ref[1], ref[1], last, last});
    ASSERT_TRUE(planner.plan(duplicates, view));
    ASSERT_GE(view.queries.size(), 5u);
    for (int i = 1; i < 5; ++i) EXPECT_DOUBLE_EQ(view.queries[i], std::numbers::pi / 2);

    view.queries.clear();
    auto ctx = makeCtx(2.5, 2.5, {ref.front()});
    ctx.robot_state.pose.orientation.z = std::sin(-0.3);
    ctx.robot_state.pose.orientation.w = std::cos(-0.3);
    ASSERT_TRUE(planner.plan(ctx, view));
    ASSERT_FALSE(view.queries.empty());
    EXPECT_NEAR(view.queries.front(), -0.6, 1e-9);

    view.queries.clear();
    ctx.ref_traj.poses.assign(3, ref.front());
    ASSERT_TRUE(planner.plan(ctx, view));
    ASSERT_GE(view.queries.size(), 3u);
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(view.queries[i], -0.6, 1e-9);
}

TEST(DetourPlanner, HoldsDetourUntilConsecutiveClearFramesOrReset)
{
    constexpr int frames = 5;
    auto planner = makePlanner(frames);
    TestMapView view(16, 6);
    const auto ctx = makeCtx(1.5, 2.5, makeRefPath(1.5, 12.5, 2.5, 1.0));
    // A single cell at 0.79 costs less than two diagonal moves. Two adjacent
    // costly cells make the bypass cheaper even just below the scan threshold.
    view.setCost(5, 2, 0.79);
    auto expectDetour = [&] {
        auto result = planner.plan(ctx, view);
        ASSERT_TRUE(result);
        EXPECT_TRUE(std::any_of(result->poses.begin(), result->poses.end(),
            [](const auto& p) { return p.position.y != 2.5; }));
        EXPECT_EQ(result->poses.back(), ctx.ref_traj.poses.back());
    };
    auto expectDirect = [&] {
        auto result = planner.plan(ctx, view);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->poses, ctx.ref_traj.poses);
    };
    view.setCost(6, 2, 0.81);
    expectDetour();
    view.setCost(6, 2, 0.79);
    expectDetour();
    view.setCost(6, 2, 0.81);  // A new detection restarts the clear count.
    expectDetour();
    view.setCost(6, 2, 0.79);
    for (int i = 1; i < frames; ++i) expectDetour();
    expectDirect();

    view.setCost(6, 2, 0.81);
    expectDetour();
    view.setCost(6, 2, 0.79);
    expectDetour();
    planner.reset();
    expectDirect();
}

TEST(DetourPlanner, PassedOrDisabledBlockageReleasesImmediately)
{
    for (int frames : {-1, 0, 1, 5}) {
        auto planner = makePlanner(frames);
        TestMapView view(16, 6);
        auto ref = makeRefPath(1.5, 12.5, 2.5, 0.5);
        view.setObstacle(6, 2, true);
        ASSERT_TRUE(planner.plan(makeCtx(1.5, 2.5, ref), view));
        view.setObstacle(6, 2, false);
        const double x = frames == 5 ? 8.5 : 1.5;
        auto result = planner.plan(makeCtx(x, 2.5, ref), view);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->poses, makeRefPath(x, 12.5, 2.5, 0.5));
    }
}

class WallMarginView : public TestMapView {
public:
    WallMarginView() : TestMapView(12, 8) {
        for (int x = 0; x < 12; ++x) {
            setCost(x, 0, 0.9);
            setCost(x, 1, 0.6);
            setCost(x, 2, 0.3);
        }
    }
    bool supportsPoseCheck() const override { return true; }
    bool isPoseWalkable(double x, double y, double yaw) const override {
        return y >= 3.0 && !isPoseLethal(x, y, yaw);
    }
    bool isPoseLethal(double x, double y, double) const override {
        return y < 0.25 || !isWalkable({x, y, 0.0});
    }
};

TEST(DetourPlanner, EscapesWallMarginDownhillAndRejoins)
{
    WallMarginView view;
    auto planner = makePlanner();
    const auto ref = makeRefPath(6.5, 10.5, 3.5);
    ASSERT_FALSE(view.isPoseWalkable(1.5, 0.5, 0));
    ASSERT_FALSE(view.isPoseLethal(1.5, 0.5, 0));
    auto result = planner.plan(makeCtx(1.5, 0.5, ref), view);
    ASSERT_TRUE(result);
    ASSERT_GE(result->poses.size(), 5u);
    EXPECT_DOUBLE_EQ(result->poses.front().position.x, 1.5);
    EXPECT_DOUBLE_EQ(result->poses.front().position.y, 0.5);
    for (std::size_t i = 1; i < result->poses.size(); ++i) {
        const auto& p = result->poses[i].position;
        if (i < 3) EXPECT_DOUBLE_EQ(p.y, i + 0.5);
        else EXPECT_GE(p.y, 3.0);
    }
    EXPECT_EQ(result->poses.back(), ref.back());
}

TEST(DetourPlanner, ExactLethalStartPassesThroughEvenWhenCellCentreIsSafe)
{
    WallMarginView view;
    auto planner = makePlanner();
    const auto ref = makeRefPath(6.5, 10.5, 3.5);
    ASSERT_TRUE(view.isPoseLethal(1.5, 0.1, 0));
    ASSERT_FALSE(view.isPoseLethal(1.5, 0.5, 0));
    auto result = planner.plan(makeCtx(1.5, 0.1, ref), view);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->poses, ref);
}

TEST(DetourPlanner, EscapeRejectsPlateauLethalCellsAndMarginReentry)
{
    const auto ref = makeRefPath(9.5, 10.5, 3.5);
    for (int scenario : {0, 1, 2}) {
        WallMarginView view;
        auto planner = makePlanner();
        if (scenario == 0) {
            for (int x = 0; x < 12; ++x) view.setCost(x, 1, 0.9);
        } else if (scenario == 1) {
            for (int x = 0; x < 12; ++x) view.setObstacle(x, 1, true);
        } else {
            // Reaching the far side would require entering the margin again.
            for (int y = 3; y < 8; ++y) view.setObstacle(6, y, true);
        }
        auto result = planner.plan(makeCtx(1.5, 0.5, ref), view);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->poses, ref) << scenario;
    }
}

TEST(DetourPlanner, ZeroTimeBudgetPassesThrough)
{
    DetourPlanner planner;
    DetourPlanner::ConfigType params;
    params.max_planning_time = 0.0;
    planner.configure(params);
    TestMapView view(16, 8);
    const auto ref = makeRefPath(1.5, 12.5, 2.5);
    auto result = planner.plan(makeCtx(4.5, 6.5, ref), view);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->poses, ref);
}

}  // namespace

TEST(DetourPlanner, RejoinsAtFirstSafeWaypointInSameCell)
{
    struct TurnView : TestMapView {
        TurnView() : TestMapView(8, 6) {}
        bool supportsPoseCheck() const override { return true; }
        bool isPoseWalkable(double x, double y, double yaw) const override {
            return isWalkable({x, y, 0.0}) && !(x == 4.25 && std::cos(yaw) > 0.9);
        }
    } view;
    DetourPlanner::ConfigType params;
    params.reconnect_offset_m = 0.0;
    DetourPlanner planner;
    planner.configure(params);
    const auto ref = makeRefPath(4.25, 4.75, 2.5);
    auto result = planner.plan(makeCtx(1.5, 2.5, ref), view);
    ASSERT_TRUE(result);
    ASSERT_EQ(result->poses.size(), 4u);
    EXPECT_DOUBLE_EQ(result->poses.front().position.x, 1.5);
    EXPECT_DOUBLE_EQ(result->poses[2].position.x, 3.5);
    EXPECT_EQ(result->poses.back(), ref.back());
}

TEST(DetourPlanner, PointStartUsesWalkabilityAndAllowsHighSoftCost)
{
    TestMapView view(12, 5);
    auto planner = makePlanner();
    const auto ref = makeRefPath(0.5, 10.5, 2.5);
    view.setCost(3, 2, 0.95);
    auto soft = planner.plan(makeCtx(3.5, 2.5, ref), view);
    ASSERT_TRUE(soft);
    ASSERT_FALSE(soft->poses.empty());
    EXPECT_DOUBLE_EQ(soft->poses.front().position.x, 3.5);
    view.setObstacle(3, 2, true);
    auto blocked = planner.plan(makeCtx(3.5, 2.5, ref), view);
    ASSERT_TRUE(blocked);
    EXPECT_EQ(blocked->poses, ref);
}

namespace {

TEST(DetourPlanner, ClearMapKeepsLateRejoinWithoutArtificialObstacle)
{
    auto planner = makePlanner(3);
    TestMapView view(16, 6);
    const auto ctx = makeCtx(1.5, 2.5, makeRefPath(1.5, 12.5, 2.5));
    view.setObstacle(6, 2, true);
    ASSERT_TRUE(planner.plan(ctx, view));
    view.setObstacle(6, 2, false);
    // Grid-centre spacing up to the held rejoin, then the original half steps.
    auto expected = makeRefPath(1.5, 6.5, 2.5, 1.0);
    const auto suffix = makeRefPath(7.0, 12.5, 2.5);
    expected.insert(expected.end(), suffix.begin(), suffix.end());
    for (int frame = 1; frame <= 3; ++frame) {
        auto result = planner.plan(ctx, view);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->poses, frame == 3 ? ctx.ref_traj.poses : expected) << frame;
    }
}

TEST(DetourPlanner, ChangedReferenceClearsHeldBlockage)
{
    const auto ref = makeRefPath(1.5, 12.5, 2.5);
    for (int change = 0; change < 6; ++change) {
        auto planner = makePlanner();
        TestMapView view(16, 6);
        view.setObstacle(6, 2, true);
        ASSERT_TRUE(planner.plan(makeCtx(1.5, 2.5, ref), view));
        view.setObstacle(6, 2, false);
        auto next = ref;
        switch (change) {
            case 0: next.erase(next.end() - 2); break;
            case 1: next.front().position.x += 0.1; break;
            case 2: next.front().position.y += 0.1; break;
            case 3: next.back().position.x += 0.1; break;
            case 4: next.back().position.y += 0.1; break;
            case 5: ASSERT_TRUE(planner.plan(makeCtx(1.5, 2.5, {}), view)); break;
        }
        const auto& start = next.front().position;
        auto result = planner.plan(makeCtx(start.x, start.y, next), view);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->poses, next) << change;
    }
}

// A wall at x=6 is close to the nose, but the base cost is zero. Steering
// north clears the nose first, then leaves the wall's clearance zone.
class NoseMarginView : public TestMapView {
public:
    explicit NoseMarginView(double clearance_end) : TestMapView(12, 16), end_(clearance_end) {}
    bool supportsPoseCheck() const override { return true; }
    bool isPoseLethal(double x, double y, double yaw) const override {
        return !isWalkable({x, y, 0.0}) || (y < end_ && x + 2.0 * std::cos(yaw) >= 6.0);
    }
    bool isPoseWalkable(double x, double y, double yaw) const override {
        return !isPoseLethal(x, y, yaw) && (y >= end_ || x + 2.0 * std::cos(yaw) < 3.0);
    }
private:
    double end_;
};

TEST(DetourPlanner, ZeroCostNoseMarginEscapesAndRejoins)
{
    NoseMarginView view(7.0);
    // A narrow lane forces six intermediate steps at zero cost, facing north.
    for (int y = 0; y < 7; ++y) {
        view.setObstacle(2, y, true);
        view.setObstacle(4, y, true);
    }
    ASSERT_DOUBLE_EQ(view.getCost({3.5, 0.5, 0.0}), 0.0);
    ASSERT_FALSE(view.isPoseWalkable(3.5, 0.5, 0.0));
    ASSERT_FALSE(view.isPoseLethal(3.5, 0.5, 0.0));
    auto planner = makePlanner();
    const auto ref = makeRefPath(6.5, 10.5, 9.5);
    auto result = planner.plan(makeCtx(3.5, 0.5, ref), view);
    ASSERT_TRUE(result);
    ASSERT_GT(result->poses.size(), 8u);
    for (int i = 0; i <= 6; ++i) {
        EXPECT_DOUBLE_EQ(result->poses[i].position.x, 3.5);
        EXPECT_DOUBLE_EQ(result->poses[i].position.y, i + 0.5);
    }
    EXPECT_DOUBLE_EQ(result->poses[7].position.y, 7.5);
    EXPECT_EQ(result->poses.back(), ref.back());
}

TEST(DetourPlanner, ZeroCostEscapeStopsAtBudgetOrLethalWall)
{
    for (bool enclosed : {false, true}) {
        NoseMarginView view(enclosed ? 3.0 : 8.0);
        for (int y = 0; y < 8; ++y) {
            view.setObstacle(2, y, true);
            view.setObstacle(4, y, true);
        }
        if (enclosed) view.setObstacle(3, 1, true);
        auto planner = makePlanner();
        const auto ref = makeRefPath(6.5, 10.5, 9.5);
        auto result = planner.plan(makeCtx(3.5, 0.5, ref), view);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->poses, ref) << enclosed;
    }
}

TEST(DetourPlanner, WalkableExitDoesNotRequireLowerCost)
{
    WallMarginView view;
    for (int x = 0; x < 12; ++x) view.setCost(x, 3, 0.5);
    auto planner = makePlanner();
    const auto ref = makeRefPath(6.5, 10.5, 4.5);
    auto result = planner.plan(makeCtx(1.5, 2.5, ref), view);
    ASSERT_TRUE(result);
    ASSERT_GE(result->poses.size(), 3u);
    EXPECT_DOUBLE_EQ(result->poses[0].position.y, 2.5);
    EXPECT_DOUBLE_EQ(result->poses[1].position.y, 3.5);
    EXPECT_EQ(result->poses.back(), ref.back());
}

TEST(DetourPlanner, ConnectorInterpolatesHeightToExactRejoin)
{
    TestMapView view(12, 8);
    view.setObstacle(4, 2, true);
    for (double end_z : {1.5, 3.0}) {
        auto planner = makePlanner();
        auto ref = makeRefPath(7.5, 8.5, 2.5, 1.0);
        ref.front().position.z = end_z;
        ref.back().position.z = end_z + 0.25;
        auto ctx = makeCtx(1.5, 2.5, ref);
        ctx.robot_state.pose.position.z = 1.5;
        auto result = planner.plan(ctx, view);
        ASSERT_TRUE(result);
        ASSERT_GE(result->poses.size(), 4u);
        const auto rejoin = result->poses.size() - 2;
        ASSERT_EQ(result->poses[rejoin], ref.front());
        EXPECT_EQ(result->poses.back(), ref.back());
        for (std::size_t i = 0; i < rejoin; ++i)
            EXPECT_NEAR(result->poses[i].position.z, 1.5 + (end_z - 1.5) * i / rejoin, 1e-9);
    }
}

TEST(DetourPlanner, WideObstacleNearGoalNeedsExtraLateralSpace)
{
    TestMapView view(10, 12);
    for (int y = 1; y <= 9; ++y) view.setObstacle(4, y, true);
    const auto ref = makeRefPath(3.5, 5.5, 5.5, 1.0);
    auto planner = makePlanner();
    auto result = planner.plan(makeCtx(3.5, 5.5, ref), view);
    ASSERT_TRUE(result);
    ASSERT_FALSE(result->poses.empty());
    EXPECT_EQ(result->poses.front(), ref.front());
    EXPECT_EQ(result->poses.back(), ref.back());
    EXPECT_TRUE(std::any_of(result->poses.begin(), result->poses.end(), [](const auto& p) {
        return p.position.x == 4.5 && std::abs(p.position.y - 5.5) >= 5.0;
    }));
}

}  // namespace

TEST(DetourPlanner, CannotReverseHeadingInSingleCellCorridor)
{
    struct CorridorView : TestMapView {
        CorridorView() : TestMapView(9, 1) {}
        bool supportsPoseCheck() const override { return true; }
    } view;
    auto planner = makePlanner();
    auto ref = makeRefPath(0.5, 2.5, 0.5);
    std::reverse(ref.begin(), ref.end());
    // Heading east, the only way to reach the reference is a forbidden
    // reversal at the start or after taking one or more forward steps.
    auto ctx = makeCtx(4.5, 0.5, ref);
    auto result = planner.plan(ctx, view);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->poses, ref);
    // The same corridor is traversable when initially facing west.
    ctx.robot_state.pose.orientation.w = 0.0;
    ctx.robot_state.pose.orientation.z = 1.0;
    result = planner.plan(ctx, view);
    ASSERT_TRUE(result);
    ASSERT_FALSE(result->poses.empty());
    EXPECT_EQ(result->poses.front(), ctx.robot_state.pose);
    EXPECT_EQ(result->poses.back(), ref.back());
}

TEST(DetourPlanner, HeadingWrapsBetweenSouthEastAndEast)
{
    struct LaneView : TestMapView {
        LaneView() : TestMapView(7, 4) {}
        bool supportsPoseCheck() const override { return true; }
        bool isPoseWalkable(double x, double y, double) const override {
            return (x == 1.5 && y == 2.5) || (x >= 2.5 && x <= 5.5 && y == 1.5);
        }
    } view;
    auto planner = makePlanner();
    auto result = planner.plan(makeCtx(1.5, 2.5, makeRefPath(4.5, 5.5, 1.5)), view);
    ASSERT_TRUE(result);
    ASSERT_GE(result->poses.size(), 4u);
    EXPECT_DOUBLE_EQ(result->poses[0].position.x, 1.5);
    EXPECT_DOUBLE_EQ(result->poses[1].position.y, 1.5);
    EXPECT_DOUBLE_EQ(result->poses[2].position.x, 3.5);
}
