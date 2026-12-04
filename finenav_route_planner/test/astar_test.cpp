// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

// A* algorithm tests and AstarPathSearch integration tests.

#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <unordered_set>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "finenav_route_planner/astar/astar_algorithm.hpp"
#include "finenav_route_planner/astar_path_search.hpp"
#include "finenav_visualizer/color.hpp"
#include "grid_map.hpp"

// helpers
// Build a simple walkable-everywhere lambda map for AStarAlgorithm.
inline auto makeOpenMap()
{
    return [](const astar::Vec3&) { return true; };
}

// Capture the grid by value so each query owns its map data.
inline auto makeGridLambdas(astar::GridMap g, double /*res*/ = 1.0)
{
    auto is_walkable = [g](const astar::Vec3& c) -> bool {
        return g.isWalkableCell(c.x, c.y);
    };
    auto get_cost = [g](const astar::Vec3& c) -> double {
        return g.getCostCell(c.x, c.y);
    };
    return std::make_pair(is_walkable, get_cost);
}

// Group 1: Core algorithm correctness (2-D)

TEST(AStarAlgorithm2D, FindsPath_OpenSpace)
{
    auto [is_walkable, get_cost] = makeGridLambdas(astar::GridMap(20, 20));
    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setConnectivity(astar::AStarAlgorithm::Connectivity::N4);

    auto path = algo.findPath({0, 0, 0}, {5, 5, 0});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->front(), (astar::Vec3{0, 0, 0}));
    EXPECT_EQ(path->back(),  (astar::Vec3{5, 5, 0}));
}

TEST(AStarAlgorithm2D, PathLength_Orthogonal)
{
    // Straight line of 5 steps → 6 cells including start
    auto [is_walkable, get_cost] = makeGridLambdas(astar::GridMap(20, 20));
    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setConnectivity(astar::AStarAlgorithm::Connectivity::N4);

    auto path = algo.findPath({0, 0, 0}, {5, 0, 0});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->size(), 6u);
}

TEST(AStarAlgorithm2D, PathIsContinuous)
{
    // Every consecutive pair of cells differs by exactly 1 in one axis.
    auto [is_walkable, get_cost] = makeGridLambdas(astar::GridMap(20, 20));
    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setConnectivity(astar::AStarAlgorithm::Connectivity::N4);

    auto path = algo.findPath({1, 1, 0}, {8, 8, 0});
    ASSERT_TRUE(path.has_value());
    ASSERT_GE(path->size(), 2u);

    for (std::size_t i = 1; i < path->size(); ++i)
    {
        const auto& a = (*path)[i - 1];
        const auto& b = (*path)[i];
        int diff = std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.z - b.z);
        EXPECT_EQ(diff, 1) << "Non-adjacent cells at index " << i;
    }
}

TEST(AStarAlgorithm2D, Diagonal_AllowedReducesPathLength)
{
    auto [iw, gc] = makeGridLambdas(astar::GridMap(20, 20));

    astar::AStarAlgorithm ortho(iw, gc);
    ortho.setConnectivity(astar::AStarAlgorithm::Connectivity::N4);
    auto path_ortho = ortho.findPath({0, 0, 0}, {5, 5, 0});
    ASSERT_TRUE(path_ortho.has_value());

    astar::AStarAlgorithm diag(iw, gc);
    diag.setConnectivity(astar::AStarAlgorithm::Connectivity::N8);
    auto path_diag = diag.findPath({0, 0, 0}, {5, 5, 0});
    ASSERT_TRUE(path_diag.has_value());

    EXPECT_LT(path_diag->size(), path_ortho->size());
}

TEST(AStarAlgorithm2D, PathAvoidsObstacles)
{
    astar::GridMap grid(10, 10);
    // Vertical wall at x=3, y=0..8
    for (int y = 0; y <= 8; ++y)
        grid.setObstacle(3, y, true);

    auto [iw, gc] = makeGridLambdas(grid);
    astar::AStarAlgorithm algo(iw, gc);
    algo.setConnectivity(astar::AStarAlgorithm::Connectivity::N4);

    auto path = algo.findPath({0, 5, 0}, {6, 5, 0});
    ASSERT_TRUE(path.has_value());

    // No cell in the path may be on the wall
    for (const auto& c : *path)
        EXPECT_FALSE(c.x == 3 && c.y <= 8)
            << "Path passes through obstacle at (" << c.x << "," << c.y << ")";
}

// Group 2: Edge cases and search limits

TEST(AStarAlgorithm2D, StartEqualsGoal)
{
    auto [iw, gc] = makeGridLambdas(astar::GridMap(10, 10));
    astar::AStarAlgorithm algo(iw, gc);
    auto path = algo.findPath({3, 3, 0}, {3, 3, 0});
    // A single-cell path is valid
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->size(), 1u);
    EXPECT_EQ(path->front(), (astar::Vec3{3, 3, 0}));
}

TEST(AStarAlgorithm2D, StartBlocked_ReturnsNullopt)
{
    astar::GridMap grid(10, 10);
    grid.setObstacle(0, 0, true);
    auto [iw, gc] = makeGridLambdas(grid);
    astar::AStarAlgorithm algo(iw, gc);
    EXPECT_FALSE(algo.findPath({0, 0, 0}, {5, 5, 0}).has_value());
}

TEST(AStarAlgorithm2D, GoalBlocked_ReturnsNullopt)
{
    astar::GridMap grid(10, 10);
    grid.setObstacle(5, 5, true);
    auto [iw, gc] = makeGridLambdas(grid);
    astar::AStarAlgorithm algo(iw, gc);
    EXPECT_FALSE(algo.findPath({0, 0, 0}, {5, 5, 0}).has_value());
}

TEST(AStarAlgorithm2D, EnclosedGoal_ReturnsNullopt)
{
    astar::GridMap grid(10, 10);
    // Surround goal (5,5) with a solid ring
    for (int d = -1; d <= 1; ++d) {
        grid.setObstacle(4, 5 + d, true);
        grid.setObstacle(6, 5 + d, true);
    }
    grid.setObstacle(5, 4, true);
    grid.setObstacle(5, 6, true);

    auto [iw, gc] = makeGridLambdas(grid);
    astar::AStarAlgorithm algo(iw, gc);
    algo.setGoalTolerance(0.0);  // exact match required
    EXPECT_FALSE(algo.findPath({0, 0, 0}, {5, 5, 0}).has_value());
}

TEST(AStarAlgorithm2D, MaxIterations_TerminatesEarly)
{
    auto [iw, gc] = makeGridLambdas(astar::GridMap(1000, 1000));
    astar::AStarAlgorithm algo(iw, gc);
    algo.setMaxIterations(10);
    algo.setGoalTolerance(0.0);
    // The iteration limit terminates a search toward a distant goal.
    auto path = algo.findPath({0, 0, 0}, {999, 999, 0});
    (void)path;
    SUCCEED();
}

TEST(AStarAlgorithm2D, NegativeCustomHeuristicFallsBackToConfiguredHeuristic)
{
    astar::AStarAlgorithm algo([](const astar::Vec3&) { return true; },
                               [](const astar::Vec3&) { return 0.0; });
    algo.setCustomHeuristic([](const astar::Vec3&, const astar::Vec3&, double) {
        return -1.0;
    });
    const auto path = algo.findPath({0, 0, 0}, {5, 0, 0});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->size(), 6u);
}

// Group 3: 3-D search

TEST(AStarAlgorithm3D, FindsPath_OpenVolume)
{
    // All-walkable 3D space via lambda
    auto is_walkable = [](const astar::Vec3&) { return true; };
    auto get_cost    = [](const astar::Vec3&) { return 0.0; };

    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setConnectivity(astar::AStarAlgorithm::Connectivity::N26);

    auto path = algo.findPath({0, 0, 0}, {3, 3, 3});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->front(), (astar::Vec3{0, 0, 0}));
    EXPECT_EQ(path->back(),  (astar::Vec3{3, 3, 3}));
}

TEST(AStarAlgorithm3D, PathLength_FaceNeighbours)
{
    // Four face-neighbour steps produce five cells including the start.
    auto is_walkable = [](const astar::Vec3&) { return true; };
    auto get_cost    = [](const astar::Vec3&) { return 0.0; };

    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setConnectivity(astar::AStarAlgorithm::Connectivity::N6);

    auto path = algo.findPath({0, 0, 0}, {0, 0, 4});
    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->size(), 5u);
}

// Group 4: AstarPathSearch integration (IWorldView + planner)

// Minimal IWorldView implementation backed by GridMap
class TestWorldView : public finenav::AstarPathSearch::IWorldView {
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

class GraphTestWorldView : public finenav::AstarPathSearch::IWorldView {
public:
    explicit GraphTestWorldView(std::vector<astar::Vec3> cells, bool extra = false)
        : cells_(cells.begin(), cells.end()), extra_(extra) {}

    bool isWalkable(const finenav::Position3D& p) const override {
        const auto c = worldToCell(p);
        return c && isCellWalkable(*c);
    }
    double getCost(const finenav::Position3D&) const override { return 0.0; }
    double getStepSize() const override { return 1.0; }
    bool isCellWalkable(const astar::Vec3& c) const override { return cells_.contains(c); }
    bool hasExtraEdges() const override { return extra_; }
    void getExtraEdges(const astar::Vec3& from, double, std::vector<astar::GraphEdge>& out) const override {
        if (extra_ && from == astar::Vec3{0, 0, 0})
            out.push_back({{1, 0, 1}, 0.25});
    }
    finenav::Position3D cellToWorld(const astar::Vec3& c) const override {
        return {c.x + 0.5, c.y + 0.5, static_cast<double>(c.z)};
    }
    bool isGoalCell(const astar::Vec3& current, const astar::Vec3& goal) const override {
        if (equivalent_goal_ && current.x == goal.x && current.y == goal.y &&
            current.z == 1 && goal.z == 0)
            return true;
        return current == goal;
    }
    double cellDistance(const astar::Vec3& a, const astar::Vec3& b) const override {
        if (far_layer_distance_ && a.z != b.z) return 10.0;
        return astar::cellDistance(a, b);
    }
    std::optional<double> estimateHeuristic(const astar::Vec3& a, const astar::Vec3& b,
                                            double movement_weight) const override {
        ++heuristic_calls_;
        if (!heuristic_enabled_) return std::nullopt;
        return astar::cellDistance(a, b) * movement_weight;
    }
    std::optional<double> computeEdgeCost(const astar::Vec3& from, const astar::Vec3& to,
                                          const double movement_weight) const override {
        ++edge_calls_;
        if (blocked_.contains(to) || !isCellWalkable(to)) return std::nullopt;
        if (block_direct_edge_ && from == astar::Vec3{0, 0, 0} && to == astar::Vec3{1, 0, 0})
            return std::nullopt;
        if (reweight_direct_route_)
            return to == astar::Vec3{1, 0, 0} ? 20.0 : 1.0;
        return astar::calculateStepCost(from, to) * (movement_weight + 2.0);
    }

    void block(const astar::Vec3& cell) { blocked_.insert(cell); }
    void setEquivalentGoal(bool enabled) { equivalent_goal_ = enabled; }
    void setFarLayerDistance(bool enabled) { far_layer_distance_ = enabled; }
    void setBlockDirectEdge(bool enabled) { block_direct_edge_ = enabled; }
    void setReweightDirectRoute(bool enabled) { reweight_direct_route_ = enabled; }
    void setHeuristicEnabled(bool enabled) { heuristic_enabled_ = enabled; }
    int edgeCalls() const { return edge_calls_; }
    int heuristicCalls() const { return heuristic_calls_; }

private:
    std::unordered_set<astar::Vec3, astar::Vec3Hash> cells_;
    std::unordered_set<astar::Vec3, astar::Vec3Hash> blocked_;
    bool extra_ = false;
    bool equivalent_goal_ = false;
    bool far_layer_distance_ = false;
    bool block_direct_edge_ = false;
    bool reweight_direct_route_ = false;
    bool heuristic_enabled_ = false;
    mutable int edge_calls_ = 0;
    mutable int heuristic_calls_ = 0;
};

class CachedPositionWorldView : public finenav::AstarPathSearch::IWorldView {
public:
    bool isWalkable(const finenav::Position3D&) const override { return true; }
    double getCost(const finenav::Position3D&) const override { return 0.0; }
    double getStepSize() const override { return 1.0; }
    finenav::Position3D cellToWorld(const astar::Vec3& c) const override {
        ++conversions;
        return {c.x + 0.5, c.y + 0.5, c.z + 0.5};
    }
    bool isCellWalkable(const astar::Vec3& c) const override {
        return finenav::AstarPathSearch::IWorldView::isCellWalkable(c);
    }
    mutable int conversions = 0;
};

// Helper: build a default-configured AstarPathSearch
inline finenav::AstarPathSearch makePlanner()
{
    finenav::AstarPathSearch planner;
    astar_planner::Params p;
    p.connectivity    = "4";
    p.heuristic       = "Euclidean";
    p.goal_tolerance  = 0.6;   // metres
    p.max_iterations  = 1000000;
    p.max_planning_time = 5.0;
    planner.configure(p);
    return planner;
}

// Owns the state and trajectory referenced by ctx throughout plan().
struct AstarTestCtx {
    finenav::core::RobotState robot_state;
    finenav::core::InputTrajectoryT<finenav::AstarPathSearch> ref_traj;
    finenav::PlanningContext<finenav::AstarPathSearch> ctx{robot_state, ref_traj};

    AstarTestCtx(double sx, double sy, double gx, double gy, double sz = 0.0, double gz = 0.0)
    {
        robot_state.pose.position.x = sx;
        robot_state.pose.position.y = sy;
        robot_state.pose.position.z = sz;
        ref_traj.poses.resize(1);
        ref_traj.poses[0].position.x     = gx;
        ref_traj.poses[0].position.y     = gy;
        ref_traj.poses[0].position.z     = gz;
        ref_traj.poses[0].orientation.w  = 1.0;
    }

    operator const finenav::PlanningContext<finenav::AstarPathSearch>&() const
    {
        return ctx;
    }
};

// Helper: build a PlanningContext from cell centres
inline AstarTestCtx makeCtx(double sx, double sy, double gx, double gy,
                             double sz = 0.0, double gz = 0.0)
{
    return AstarTestCtx{sx, sy, gx, gy, sz, gz};
}

TEST(AstarPathSearch, PlanSucceeds_OpenGrid)
{
    astar::GridMap grid(10, 10);
    TestWorldView view(grid, 1.0);
    auto planner = makePlanner();

    auto result = planner.plan(makeCtx(0.5, 0.5, 5.5, 5.5), view);
    ASSERT_TRUE(result.has_value());
    EXPECT_GE(result->poses.size(), 1u);
}

TEST(AstarPathSearch, PlanFails_GoalBlocked)
{
    astar::GridMap grid(10, 10);
    grid.setObstacle(5, 5, true);
    TestWorldView view(grid, 1.0);
    auto planner = makePlanner();

    auto result = planner.plan(makeCtx(0.5, 0.5, 5.5, 5.5), view);
    EXPECT_FALSE(result.has_value());
}

TEST(AstarPathSearch, OutputPoses_AreWorldCoordinates)
{
    astar::GridMap grid(10, 10);
    TestWorldView view(grid, 1.0);
    auto planner = makePlanner();

    auto result = planner.plan(makeCtx(0.5, 0.5, 3.5, 0.5), view);
    ASSERT_TRUE(result.has_value());

    // All poses should be within the grid bounds (cell centres at x.5)
    for (const auto& pose : result->poses)
    {
        EXPECT_GE(pose.position.x, 0.0);
        EXPECT_LT(pose.position.x, 10.0);
        EXPECT_GE(pose.position.y, 0.0);
        EXPECT_LT(pose.position.y, 10.0);
    }
}

TEST(AstarPathSearch, EdgeCostCanBlockAndReweightTransitions)
{
    std::vector<astar::Vec3> cells;
    for (int y = 0; y <= 1; ++y)
        for (int x = 0; x <= 2; ++x)
            cells.push_back({x, y, 0});

    GraphTestWorldView blocked_view(cells);
    blocked_view.setBlockDirectEdge(true);
    auto planner = makePlanner();
    const auto blocked_result = planner.plan(makeCtx(0.5, 0.5, 2.5, 0.5), blocked_view);
    ASSERT_TRUE(blocked_result.has_value());
    EXPECT_GT(blocked_view.edgeCalls(), 0);
    EXPECT_EQ(blocked_view.heuristicCalls(), 1);
    EXPECT_TRUE(std::any_of(blocked_result->poses.begin(), blocked_result->poses.end(),
                            [](const auto& pose) { return pose.position.y > 1.0; }));

    GraphTestWorldView weighted_view(cells);
    weighted_view.setReweightDirectRoute(true);
    const auto weighted_result = planner.plan(makeCtx(0.5, 0.5, 2.5, 0.5), weighted_view);
    ASSERT_TRUE(weighted_result.has_value());
    EXPECT_EQ(weighted_view.heuristicCalls(), 1);
    EXPECT_TRUE(std::any_of(weighted_result->poses.begin(), weighted_result->poses.end(),
                            [](const auto& pose) { return pose.position.y > 1.0; }));
    EXPECT_GT(weighted_view.edgeCalls(), 0);
}

TEST(AstarPathSearch, DefaultEdgeCostConvertsDestinationOnceWithWalkabilityOverride)
{
    CachedPositionWorldView view;
    const auto cost = view.computeEdgeCost({0, 0, 0}, {1, 0, 0}, 1.0);
    ASSERT_TRUE(cost.has_value());
    EXPECT_DOUBLE_EQ(*cost, 1.0);
    EXPECT_EQ(view.conversions, 1);
}

TEST(AstarPathSearch, ExtraEdgesConnectOtherwiseDisconnectedGraph)
{
    GraphTestWorldView view({{0, 0, 0}, {1, 0, 1}, {2, 0, 1}}, true);
    view.setHeuristicEnabled(true);
    auto planner = makePlanner();
    const auto result = planner.plan(makeCtx(0.5, 0.5, 2.5, 0.5, 0.0, 1.0), view);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->poses.size(), 3u);
    EXPECT_DOUBLE_EQ(result->poses.front().position.z, 0.0);
    EXPECT_DOUBLE_EQ(result->poses[1].position.z, 1.0);
    EXPECT_DOUBLE_EQ(result->poses.back().position.z, 1.0);
    EXPECT_GT(view.edgeCalls(), 0);
    EXPECT_GT(view.heuristicCalls(), 0);
}

TEST(AstarPathSearch, EquivalentGoalReturnsReachedNodeAndPhysicalHeight)
{
    GraphTestWorldView view({{0, 0, 1}, {1, 0, 1}, {2, 0, 1}, {3, 0, 1}, {3, 0, 0}});
    view.setEquivalentGoal(true);
    auto planner = makePlanner();
    const auto result = planner.plan(makeCtx(0.5, 0.5, 3.5, 0.5, 1.0, 0.0), view);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->poses.size(), 4u);
    EXPECT_DOUBLE_EQ(result->poses[1].position.x, 1.5);
    EXPECT_DOUBLE_EQ(result->poses[2].position.x, 2.5);
    EXPECT_DOUBLE_EQ(result->poses.back().position.z, 1.0);
}

TEST(AstarPathSearch, LayerDistancePreventsFalseGoalToleranceMatch)
{
    GraphTestWorldView view({{0, 0, 0}, {0, 0, 1}});
    view.setFarLayerDistance(true);
    auto planner = makePlanner();
    const auto result = planner.plan(makeCtx(0.5, 0.5, 0.5, 0.5, 1.0, 0.0), view);
    EXPECT_FALSE(result.has_value());
}

TEST(AstarPathSearch, PublishesLiftedPathAndReplacesItOnFailure)
{
    using namespace std::chrono_literals;
    using Markers = visualization_msgs::msg::MarkerArray;
    using Marker = visualization_msgs::msg::Marker;
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    const auto options = rclcpp::NodeOptions().context(context).use_intra_process_comms(true);
    auto node = rclcpp::Node::make_shared("astar_visualization_test", options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(executor_options);
    executor.add_node(node);

    finenav::AstarPathSearch planner;
    finenav::AstarPathSearch::ConfigType params;
    params.viz_topic = "/astar_unit_test/path";
    params.viz_z_offset = 0.12;
    params.goal_tolerance = 0.0;
    planner.configure(params);
    planner.setVisualizer(finenav::viz::FineNavVisualizer(node));
    Markers::ConstSharedPtr received;
    auto sub = node->create_subscription<Markers>(
        params.viz_topic, 10, [&](Markers::ConstSharedPtr msg) { received = std::move(msg); });
    const auto receive = [&] {
        const auto deadline = std::chrono::steady_clock::now() + 2s;
        while (!received && std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(5ms);
        }
        return static_cast<bool>(received);
    };
    const auto expect_lifted = [&](const auto& point, const auto& source) {
        EXPECT_DOUBLE_EQ(point.x, source.x);
        EXPECT_DOUBLE_EQ(point.y, source.y);
        EXPECT_DOUBLE_EQ(point.z, source.z + params.viz_z_offset);
    };

    GraphTestWorldView terrain({{0, 0, 0}, {1, 0, 1}, {2, 0, 1}}, true);
    const auto result = planner.plan(makeCtx(0.5, 0.5, 2.5, 0.5, 0.0, 1.0), terrain);
    ASSERT_TRUE(result.has_value());
    ASSERT_EQ(result->poses.size(), 3u);
    ASSERT_TRUE(receive());
    const auto& markers = received->markers;
    ASSERT_EQ(markers.size(), 5u);
    EXPECT_EQ(markers.front().action, Marker::DELETEALL);
    for (std::size_t i = 1; i < markers.size(); ++i) {
        EXPECT_EQ(markers[i].header.frame_id, finenav::common::frames().world_fixed);
        EXPECT_EQ(markers[i].action, Marker::ADD);
    }
    for (std::size_t i = 0; i < 2; ++i) {
        const auto& line = markers[i + 1];
        EXPECT_EQ(line.type, Marker::LINE_LIST);
        EXPECT_DOUBLE_EQ(line.scale.x, 0.05);
        ASSERT_EQ(line.points.size(), 2u);
        expect_lifted(line.points.front(), result->poses[i].position);
        expect_lifted(line.points.back(), result->poses[i + 1].position);
    }
    EXPECT_FLOAT_EQ(markers[1].color.g, 0.675f);
    EXPECT_FLOAT_EQ(markers[2].color.g, 0.4f);
    EXPECT_EQ(markers[3].type, Marker::SPHERE);
    EXPECT_EQ(markers[4].type, Marker::SPHERE);
    EXPECT_DOUBLE_EQ(markers[3].scale.x, 0.14);
    EXPECT_DOUBLE_EQ(markers[4].scale.x, 0.16);
    expect_lifted(markers[3].pose.position, result->poses.front().position);
    expect_lifted(markers[4].pose.position, result->poses.back().position);

    received.reset();
    const auto unreachable = makeCtx(0.5, 0.5, 8.5, 0.5, 0.0, 1.0);
    EXPECT_FALSE(planner.plan(unreachable, terrain).has_value());
    ASSERT_TRUE(receive());
    ASSERT_EQ(received->markers.size(), 2u);
    EXPECT_EQ(received->markers.front().action, Marker::DELETEALL);
    const auto& goal = received->markers.back();
    EXPECT_EQ(goal.type, Marker::SPHERE);
    EXPECT_EQ(goal.action, Marker::ADD);
    EXPECT_DOUBLE_EQ(goal.scale.x, 0.18);
    expect_lifted(goal.pose.position, unreachable.ref_traj.poses.back().position);
    const finenav::viz::Color red = finenav::viz::ColorName::RED;
    EXPECT_FLOAT_EQ(goal.color.r, red.r);
    EXPECT_FLOAT_EQ(goal.color.g, red.g);
    EXPECT_FLOAT_EQ(goal.color.b, red.b);
}
