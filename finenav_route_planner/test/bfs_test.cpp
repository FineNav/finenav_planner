// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

// Dijkstra-mode algorithm tests and BfsPathSearch integration tests.

#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "finenav_route_planner/astar/astar_algorithm.hpp"
#include "finenav_route_planner/bfs_path_search.hpp"
#include "grid_map.hpp"

// helpers
// Build a Dijkstra-mode (h=0) AStarAlgorithm over a GridMap.
inline astar::AStarAlgorithm makeDijkstra(const astar::GridMap& g)
{
    auto is_walkable = [g](const astar::Vec3& c) {
        return g.isWalkableCell(c.x, c.y);
    };
    auto get_cost = [g](const astar::Vec3& c) {
        return g.getCostCell(c.x, c.y);
    };
    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setHeuristic(astar::Heuristic::Zero);
    return algo;
}

// Algorithm tests (via AStarAlgorithm + Heuristic::Zero)
TEST(BfsAlgorithm2D, FindsPath_OpenSpace)
{
    auto algo = makeDijkstra(astar::GridMap(20, 20));
    algo.setConnectivity(astar::Connectivity::N4);

    auto path = algo.findPath({0, 0, 0}, {5, 5, 0});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->front(), (astar::Vec3{0, 0, 0}));
    EXPECT_EQ(path->back(),  (astar::Vec3{5, 5, 0}));
}

TEST(BfsAlgorithm2D, PathLength_Orthogonal)
{
    auto algo = makeDijkstra(astar::GridMap(20, 20));
    algo.setConnectivity(astar::Connectivity::N4);

    auto path = algo.findPath({0, 0, 0}, {5, 0, 0});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->size(), 6u);
}

TEST(BfsAlgorithm2D, Diagonal_AllowedReducesPathLength)
{
    astar::GridMap grid(20, 20);
    auto ortho = makeDijkstra(grid);
    ortho.setConnectivity(astar::Connectivity::N4);
    auto path_ortho = ortho.findPath({0, 0, 0}, {5, 5, 0});
    ASSERT_TRUE(path_ortho.has_value());

    auto diag = makeDijkstra(grid);
    diag.setConnectivity(astar::Connectivity::N8);
    auto path_diag = diag.findPath({0, 0, 0}, {5, 5, 0});
    ASSERT_TRUE(path_diag.has_value());

    EXPECT_LT(path_diag->size(), path_ortho->size());
}

TEST(BfsAlgorithm2D, PathAvoidsObstacles)
{
    astar::GridMap grid(10, 10);
    for (int y = 0; y <= 8; ++y) grid.setObstacle(3, y, true);

    auto algo = makeDijkstra(grid);
    algo.setConnectivity(astar::Connectivity::N4);

    auto path = algo.findPath({0, 5, 0}, {6, 5, 0});
    ASSERT_TRUE(path.has_value());
    for (const auto& c : *path) {
        EXPECT_FALSE(c.x == 3 && c.y <= 8)
            << "Path passes through obstacle at (" << c.x << "," << c.y << ")";
    }
}

TEST(BfsAlgorithm2D, StartEqualsGoal)
{
    auto algo = makeDijkstra(astar::GridMap(10, 10));
    auto path = algo.findPath({3, 3, 0}, {3, 3, 0});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->size(), 1u);
    EXPECT_EQ(path->front(), (astar::Vec3{3, 3, 0}));
}

TEST(BfsAlgorithm2D, GoalBlocked_ReturnsNullopt)
{
    astar::GridMap grid(10, 10);
    grid.setObstacle(5, 5, true);
    auto algo = makeDijkstra(grid);
    EXPECT_FALSE(algo.findPath({0, 0, 0}, {5, 5, 0}).has_value());
}

TEST(BfsAlgorithm2D, MaxIterations_TerminatesEarly)
{
    auto algo = makeDijkstra(astar::GridMap(1000, 1000));
    algo.setMaxIterations(10);
    algo.setGoalTolerance(0.0);
    (void)algo.findPath({0, 0, 0}, {999, 999, 0});
    SUCCEED();
}

TEST(BfsAlgorithm2D, MaxIterationsZero_ReturnsNulloptForDifferentGoal)
{
    auto algo = makeDijkstra(astar::GridMap(10, 10));
    algo.setMaxIterations(0);
    algo.setGoalTolerance(0.0);
    EXPECT_FALSE(algo.findPath({0, 0, 0}, {1, 0, 0}).has_value());
}

// findPathToAny uses a zero heuristic.
TEST(BfsAlgorithm2D, FindPathToAny_ReturnsStartWhenStartIsGoal)
{
    auto algo = makeDijkstra(astar::GridMap(10, 10));
    auto path = algo.findPathToAny({3, 3, 0}, [](const astar::Vec3& c) {
        return c == astar::Vec3{3, 3, 0};
    });
    ASSERT_TRUE(path.has_value());
    ASSERT_EQ(path->size(), 1u);
    EXPECT_EQ(path->front(), (astar::Vec3{3, 3, 0}));
}

TEST(BfsAlgorithm2D, FindPathToAny_StopsAtFirstReachableGoal)
{
    auto algo = makeDijkstra(astar::GridMap(20, 20));
    algo.setConnectivity(astar::Connectivity::N8);

    auto path = algo.findPathToAny({0, 0, 0}, [](const astar::Vec3& c) {
        return c == astar::Vec3{3, 0, 0} || c == astar::Vec3{8, 0, 0};
    });
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->back(), (astar::Vec3{3, 0, 0}));
    EXPECT_EQ(path->size(), 4u);
}

TEST(BfsAlgorithmGraph, FindPathToAnyTraversesExtraEdgesAndEdgeCosts)
{
    astar::AStarAlgorithm algo([](const astar::Vec3&) { return true; },
                               [](const astar::Vec3&) { return 0.0; });
    algo.setConnectivity(astar::Connectivity::N4);
    algo.setHeuristic(astar::Heuristic::Zero);
    algo.setEdgeCost([](const astar::Vec3&, const astar::Vec3&, double) {
        return std::optional<double>{1.0};
    });
    algo.setExtraEdges([](const astar::Vec3& from, double, std::vector<astar::GraphEdge>& out) {
        if (from == astar::Vec3{0, 0, 0}) out.push_back({{1, 0, 1}, 0.25});
    });

    const auto path = algo.findPathToAny({0, 0, 0}, [](const astar::Vec3& cell) {
        return cell == astar::Vec3{2, 0, 1};
    });
    ASSERT_TRUE(path.has_value());
    ASSERT_EQ(path->size(), 3u);
    EXPECT_EQ(path->at(1), (astar::Vec3{1, 0, 1}));
    EXPECT_EQ(path->back(), (astar::Vec3{2, 0, 1}));
}

TEST(BfsAlgorithm3D, FindsPath_OpenVolume)
{
    auto is_walkable = [](const astar::Vec3&) { return true; };
    auto get_cost    = [](const astar::Vec3&) { return 0.0; };
    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setHeuristic(astar::Heuristic::Zero);
    algo.setConnectivity(astar::Connectivity::N26);

    auto path = algo.findPath({0, 0, 0}, {3, 3, 3});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->front(), (astar::Vec3{0, 0, 0}));
    EXPECT_EQ(path->back(),  (astar::Vec3{3, 3, 3}));
}

// Dijkstra prefers a lower-cost detour to the direct route.
TEST(BfsAlgorithm2D, PrefersLowerCostPath_WeightedGrid)
{
    // The direct route crosses high-cost cells in column x = 2.
    astar::GridMap grid(5, 6);
    grid.setCost(2, 1, 100.0);
    grid.setCost(2, 2, 100.0);
    grid.setCost(2, 3, 100.0);

    auto algo = makeDijkstra(grid);
    algo.setConnectivity(astar::Connectivity::N4);
    algo.setGoalTolerance(0.0);

    auto path = algo.findPath({2, 0, 0}, {2, 5, 0});
    ASSERT_TRUE(path.has_value());

    // The path should avoid x=2, y=1..3 (high-cost cells)
    for (const auto& c : *path) {
        EXPECT_FALSE(c.x == 2 && c.y >= 1 && c.y <= 3)
            << "Dijkstra took high-cost shortcut at (" << c.x << "," << c.y << ")";
    }
}

// BfsPathSearch integration tests
class TestWorldView : public finenav::BfsPathSearch::IWorldView {
public:
    TestWorldView(const astar::GridMap& g, double step_size)
        : grid_(g), step_(step_size) {}

    bool isWalkable(const finenav::Position3D& p) const override {
        return grid_.isWalkableCell(
            static_cast<int>(std::floor(p.x / step_)),
            static_cast<int>(std::floor(p.y / step_)));
    }
    double getCost(const finenav::Position3D& p) const override {
        return grid_.getCostCell(
            static_cast<int>(std::floor(p.x / step_)),
            static_cast<int>(std::floor(p.y / step_)));
    }
    double getStepSize() const override { return step_; }

private:
    const astar::GridMap& grid_;
    double step_;
};

class GraphWorldView : public finenav::BfsPathSearch::IWorldView {
public:
    explicit GraphWorldView(std::vector<astar::Vec3> cells)
        : cells_(cells.begin(), cells.end()) {}
    bool isWalkable(const finenav::Position3D& p) const override {
        const auto cell = worldToCell(p);
        return cell && isCellWalkable(*cell);
    }
    double getCost(const finenav::Position3D&) const override { return 0.0; }
    double getStepSize() const override { return 1.0; }
    bool isCellWalkable(const astar::Vec3& cell) const override { return cells_.contains(cell); }
    finenav::Position3D cellToWorld(const astar::Vec3& cell) const override {
        return {cell.x + 0.5, cell.y + 0.5, static_cast<double>(cell.z)};
    }
    std::optional<double> computeEdgeCost(const astar::Vec3& from, const astar::Vec3& to,
                                          double) const override {
        if (!isCellWalkable(to)) return std::nullopt;
        if (block_direct_ && from == astar::Vec3{0, 0, 0} && to == astar::Vec3{1, 0, 0})
            return std::nullopt;
        if (reweight_direct_)
            return to == astar::Vec3{1, 0, 0} ? 50.0 : 1.0;
        return 1.0;
    }
    bool hasExtraEdges() const override { return extra_edges_; }
    void getExtraEdges(const astar::Vec3& from, double, std::vector<astar::GraphEdge>& out) const override {
        if (extra_edges_ && from == astar::Vec3{0, 0, 0})
            out.push_back({{1, 0, 1}, 0.25});
    }
    bool isGoalCell(const astar::Vec3& current, const astar::Vec3& goal) const override {
        return (equivalent_goal_ && current.x == goal.x && current.y == goal.y &&
                current.z == 1 && goal.z == 0) || current == goal;
    }
    void blockDirectEdge() { block_direct_ = true; }
    void reweightDirectRoute() { reweight_direct_ = true; }
    void enableExtraEdges() { extra_edges_ = true; }
    void enableEquivalentGoal() { equivalent_goal_ = true; }

private:
    std::unordered_set<astar::Vec3, astar::Vec3Hash> cells_;
    bool block_direct_ = false;
    bool reweight_direct_ = false;
    bool extra_edges_ = false;
    bool equivalent_goal_ = false;
};

inline finenav::BfsPathSearch makePlanner()
{
    finenav::BfsPathSearch planner;
    bfs_planner::Params p;
    p.connectivity      = "4";
    p.goal_tolerance    = 0.6;
    p.max_iterations    = 1000000;
    p.max_planning_time = 5.0;
    p.movement_weight   = 1.0;
    planner.configure(p);
    return planner;
}

// Owns the state and trajectory referenced by ctx throughout plan().
struct BfsTestCtx {
    finenav::core::RobotState robot_state;
    finenav::core::InputTrajectoryT<finenav::BfsPathSearch> ref_traj;
    finenav::PlanningContext<finenav::BfsPathSearch> ctx{robot_state, ref_traj};

    BfsTestCtx(double sx, double sy, double gx, double gy)
    {
        robot_state.pose.position.x = sx;
        robot_state.pose.position.y = sy;
        ref_traj.poses.resize(1);
        ref_traj.poses[0].position.x    = gx;
        ref_traj.poses[0].position.y    = gy;
        ref_traj.poses[0].orientation.w = 1.0;
    }

    operator const finenav::PlanningContext<finenav::BfsPathSearch>&() const
    {
        return ctx;
    }
};

inline BfsTestCtx makeCtx(double sx, double sy, double gx, double gy)
{
    return BfsTestCtx{sx, sy, gx, gy};
}

struct BfsLayerTestCtx {
    finenav::core::RobotState robot_state;
    finenav::core::InputTrajectoryT<finenav::BfsPathSearch> ref_traj;
    finenav::PlanningContext<finenav::BfsPathSearch> ctx{robot_state, ref_traj};
    BfsLayerTestCtx(double sx, double sy, double sz, double gx, double gy, double gz) {
        robot_state.pose.position.x = sx;
        robot_state.pose.position.y = sy;
        robot_state.pose.position.z = sz;
        geometry_msgs::msg::Pose goal;
        goal.position.x = gx;
        goal.position.y = gy;
        goal.position.z = gz;
        goal.orientation.w = 1.0;
        ref_traj.poses.push_back(goal);
    }
    operator const finenav::PlanningContext<finenav::BfsPathSearch>&() const { return ctx; }
};

TEST(BfsPathSearch, PlanSucceeds_OpenGrid)
{
    astar::GridMap grid(10, 10);
    TestWorldView view(grid, 1.0);
    auto planner = makePlanner();
    auto result = planner.plan(makeCtx(0.5, 0.5, 5.5, 5.5), view);
    ASSERT_TRUE(result.has_value());
    EXPECT_GE(result->poses.size(), 1u);
}

TEST(BfsPathSearch, PlanFails_GoalBlocked)
{
    astar::GridMap grid(10, 10);
    grid.setObstacle(5, 5, true);
    TestWorldView view(grid, 1.0);
    auto planner = makePlanner();
    EXPECT_FALSE(planner.plan(makeCtx(0.5, 0.5, 5.5, 5.5), view).has_value());
}

TEST(BfsPathSearch, PlanFails_InvalidStepSize)
{
    astar::GridMap grid(10, 10);
    TestWorldView view(grid, 0.0);
    auto planner = makePlanner();
    EXPECT_FALSE(planner.plan(makeCtx(0.5, 0.5, 5.5, 5.5), view).has_value());
}

TEST(BfsPathSearch, OutputPoses_AreWorldCoordinates)
{
    astar::GridMap grid(10, 10);
    TestWorldView view(grid, 1.0);
    auto planner = makePlanner();
    auto result = planner.plan(makeCtx(0.5, 0.5, 3.5, 0.5), view);
    ASSERT_TRUE(result.has_value());
    for (const auto& pose : result->poses) {
        EXPECT_GE(pose.position.x, 0.0);
        EXPECT_LT(pose.position.x, 10.0);
        EXPECT_GE(pose.position.y, 0.0);
        EXPECT_LT(pose.position.y, 10.0);
    }
}

TEST(BfsPathSearchGraph, EdgeBlockingAndReweightingAffectPlan)
{
    std::vector<astar::Vec3> cells;
    for (int y = 0; y <= 1; ++y)
        for (int x = 0; x <= 2; ++x)
            cells.push_back({x, y, 0});
    auto planner = makePlanner();

    GraphWorldView blocked_view(cells);
    blocked_view.blockDirectEdge();
    const auto blocked = planner.plan(makeCtx(0.5, 0.5, 2.5, 0.5), blocked_view);
    ASSERT_TRUE(blocked.has_value());
    EXPECT_TRUE(std::any_of(blocked->poses.begin(), blocked->poses.end(),
                            [](const auto& pose) { return pose.position.y > 1.0; }));

    GraphWorldView weighted_view(cells);
    weighted_view.reweightDirectRoute();
    const auto weighted = planner.plan(makeCtx(0.5, 0.5, 2.5, 0.5), weighted_view);
    ASSERT_TRUE(weighted.has_value());
    EXPECT_TRUE(std::any_of(weighted->poses.begin(), weighted->poses.end(),
                            [](const auto& pose) { return pose.position.y > 1.0; }));
}

TEST(BfsPathSearchGraph, ExtraEdgesConnectLayersAndEquivalentGoalCompletes)
{
    GraphWorldView extra_view({{0, 0, 0}, {1, 0, 1}, {2, 0, 1}});
    extra_view.enableExtraEdges();
    auto planner = makePlanner();
    const auto connected = planner.plan(
        BfsLayerTestCtx(0.5, 0.5, 0.0, 2.5, 0.5, 1.0), extra_view);
    ASSERT_TRUE(connected.has_value());
    ASSERT_EQ(connected->poses.size(), 3u);
    EXPECT_DOUBLE_EQ(connected->poses[1].position.z, 1.0);

    GraphWorldView equivalent_view({{0, 0, 1}, {1, 0, 1}, {2, 0, 1}, {2, 0, 0}});
    equivalent_view.enableEquivalentGoal();
    const auto equivalent = planner.plan(
        BfsLayerTestCtx(0.5, 0.5, 1.0, 2.5, 0.5, 0.0), equivalent_view);
    ASSERT_TRUE(equivalent.has_value());
    ASSERT_EQ(equivalent->poses.size(), 3u);
    EXPECT_DOUBLE_EQ(equivalent->poses.back().position.z, 1.0);
}
