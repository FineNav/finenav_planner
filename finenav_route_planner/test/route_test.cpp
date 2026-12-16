#include <gtest/gtest.h>

#include <cmath>
#include <initializer_list>
#include <string>
#include <tuple>
#include <utility>

#include "finenav_route_planner/route/route_graph.hpp"
#include "finenav_route_planner/route/route_search.hpp"
#include "finenav_route_planner/route_path_search.hpp"

namespace {

class TestWorldView final : public finenav::IRouteWorldView {
public:
    route::Graph graph;
    bool null_graph = false;
    double step = 1.0;
    int vertical_wall_cell = -1;
    bool finite_wall = false;

    bool isWalkable(const finenav::common::Position3D& position) const override
    {
        const int x_cell = static_cast<int>(std::floor(position.x / step));
        if (vertical_wall_cell >= 0 && x_cell == vertical_wall_cell)
            return finite_wall ? std::abs(position.y) >= 1.5 : false;
        return true;
    }

    double getCost(const finenav::common::Position3D&) const override
    {
        return 0.0;
    }

    double getStepSize() const override
    {
        return step;
    }

    const route::Graph* getGraph() const override
    {
        return null_graph ? nullptr : &graph;
    }
};

route::Graph makeGraph(
    std::initializer_list<std::pair<double, double>> node_positions,
    std::initializer_list<std::tuple<int, int, double>> edges)
{
    route::Graph graph;
    unsigned int id = 0;
    for (const auto& [x, y] : node_positions) {
        graph.id_index[id] = graph.nodes.size();
        graph.nodes.push_back({id, x, y, {}});
        ++id;
    }

    graph.adj.resize(graph.nodes.size());
    for (const auto& [from, to, cost] : edges) {
        const auto& from_node = graph.nodes[static_cast<std::size_t>(from)];
        const auto& to_node = graph.nodes[static_cast<std::size_t>(to)];
        graph.adj[static_cast<std::size_t>(from)].push_back({
            static_cast<std::size_t>(to),
            cost,
            {{from_node.x, from_node.y}, {to_node.x, to_node.y}}});
    }
    return graph;
}

using Planner = finenav::RoutePathSearch;

struct TestContext {
    finenav::core::RobotState robot_state;
    finenav::core::InputTrajectoryT<Planner> reference_trajectory;
    Planner::Context context{robot_state, reference_trajectory};

    TestContext(double start_x, double goal_x)
    {
        robot_state.pose.position.x = start_x;
        robot_state.pose.orientation.w = 1.0;
        reference_trajectory.poses.resize(1);
        reference_trajectory.poses.front().position.x = goal_x;
        reference_trajectory.poses.front().orientation.w = 1.0;
    }
};

Planner makePlanner(bool include_connectors = true)
{
    Planner planner;
    Planner::ConfigType params;
    params.include_connectors = include_connectors;
    planner.configure(params);
    return planner;
}

}  // namespace

TEST(RouteGraph, RejectsMalformedEmptyAndMissingSchema)
{
    const auto valid_node = route::loadFromJson(R"json(
        {
          "type": "FeatureCollection",
          "features": [
            {
              "type": "Feature",
              "properties": {"id": 1},
              "geometry": {"type": "Point", "coordinates": [0, 0]}
            }
          ]
        }
    )json");
    ASSERT_TRUE(valid_node.has_value());
    ASSERT_EQ(valid_node->nodes.size(), 1U);

    EXPECT_FALSE(route::loadFromJson("{"));
    EXPECT_FALSE(route::loadFromJson(R"json({"features": []})json"));
    EXPECT_FALSE(route::loadFromJson(R"json(
        {"features": [
          {"geometry": {"type": "Point", "coordinates": [0, 0]},
           "properties": {}}
        ]}
    )json"));
    EXPECT_FALSE(route::loadFromJson(R"json(
        {"features": [
          {"geometry": {"type": "Point", "coordinates": [0, 0]},
           "properties": {"id": 1}},
          {"geometry": {"type": "LineString", "coordinates": [[0, 0], [1, 0]]},
           "properties": {"startid": 1}}
        ]}
    )json"));
}

TEST(RouteGraph, ParsesLineStringMultiLineStringFallbackAndCostModes)
{
    const auto graph = route::loadFromJson(R"json(
        {
          "type": "FeatureCollection",
          "features": [
            {"type": "Feature", "properties": {"id": 1},
             "geometry": {"type": "Point", "coordinates": [0, 0]}},
            {"type": "Feature", "properties": {"id": 2},
             "geometry": {"type": "Point", "coordinates": [3, 0]}},
            {"type": "Feature", "properties": {"id": 3},
             "geometry": {"type": "Point", "coordinates": [6, 0]}},
            {"type": "Feature", "properties": {"id": 4},
             "geometry": {"type": "Point", "coordinates": [8, 0]}},
            {"type": "Feature", "properties": {"id": 5},
             "geometry": {"type": "Point", "coordinates": [10, 0]}},
            {"type": "Feature", "properties": {"id": 6},
             "geometry": {"type": "Point", "coordinates": [12, 0]}},
            {"type": "Feature", "properties": {"startid": 1, "endid": 2},
             "geometry": {"type": "LineString", "coordinates": [[0, 0], [1, 0], [3, 0]]}},
            {"type": "Feature", "properties": {"startid": 2, "endid": 3},
             "geometry": {"type": "MultiLineString", "coordinates": [
               [[3, 0], [4, 0]], [[4, 0], [5, 0], [6, 0]]]}},
            {"type": "Feature", "properties": {"startid": 3, "endid": 4},
             "geometry": {"type": "LineString", "coordinates": []}},
            {"type": "Feature", "properties": {"startid": 4, "endid": 5,
                                                       "cost": 2.5, "overridable": false},
             "geometry": {"type": "LineString", "coordinates": [[8, 0], [9, 0], [10, 0]]}},
            {"type": "Feature", "properties": {"startid": 5, "endid": 6,
                                                       "cost": 2.5, "overridable": true},
             "geometry": {"type": "LineString", "coordinates": [[10, 0], [11, 0], [12, 0]]}}
          ]
        }
    )json");

    ASSERT_TRUE(graph.has_value());
    ASSERT_EQ(graph->nodes.size(), 6U);
    ASSERT_EQ(graph->adj[0].size(), 1U);
    ASSERT_EQ(graph->adj[1].size(), 1U);
    ASSERT_EQ(graph->adj[2].size(), 1U);
    ASSERT_EQ(graph->adj[3].size(), 1U);
    ASSERT_EQ(graph->adj[4].size(), 1U);

    EXPECT_EQ(graph->adj[0][0].polyline.size(), 3U);
    EXPECT_EQ(graph->adj[1][0].polyline.size(), 5U);
    EXPECT_EQ(graph->adj[2][0].polyline.size(), 2U);
    EXPECT_DOUBLE_EQ(graph->adj[2][0].polyline.front().first, 6.0);
    EXPECT_DOUBLE_EQ(graph->adj[2][0].polyline.back().first, 8.0);
    EXPECT_DOUBLE_EQ(graph->adj[3][0].cost, 2.5);
    EXPECT_DOUBLE_EQ(graph->adj[4][0].cost, 2.0);
}

TEST(RouteSearch, FindsWeightedShortestPathAndDensifiesIt)
{
    const auto graph = makeGraph(
        {{0, 0}, {2, 0}, {1, 1}, {3, 0}},
        {{0, 1, 20}, {0, 2, 1}, {2, 1, 1}, {1, 3, 1}});

    const auto path = route::findRoute(graph, 0, 3, 0.25);

    ASSERT_TRUE(path.has_value());
    ASSERT_GT(path->size(), 8U);
    EXPECT_NEAR(path->back().first, 3.0, 1e-9);
    EXPECT_NEAR(path->back().second, 0.0, 1e-9);
}

TEST(RoutePlanner, ResnapsAnIsolatedStartToTheMainComponent)
{
    TestWorldView world;
    world.graph = makeGraph(
        {{5, 0}, {8, 0}, {0, 0}},
        {{0, 1, 3}});
    TestContext context(0.2, 7.8);
    auto planner = makePlanner(false);

    const auto output = planner.plan(context.context, world);

    ASSERT_TRUE(output.has_value());
    ASSERT_FALSE(output->poses.empty());
    for (const auto& pose : output->poses) {
        EXPECT_GE(pose.position.x, 5.0);
        EXPECT_NE(pose.position.x, 0.0);
    }
}

TEST(RoutePlanner, ResnapsAnIsolatedGoalToTheMainComponent)
{
    TestWorldView world;
    world.graph = makeGraph(
        {{0, 0}, {5, 0}, {10, 0}},
        {{0, 1, 5}});
    TestContext context(0.2, 9.8);
    auto planner = makePlanner(false);

    const auto output = planner.plan(context.context, world);

    ASSERT_TRUE(output.has_value());
    ASSERT_FALSE(output->poses.empty());
    for (const auto& pose : output->poses) {
        EXPECT_LE(pose.position.x, 5.0);
        EXPECT_NE(pose.position.x, 10.0);
    }
}

TEST(RoutePlanner, TrimDoesNotReturnToThePassedStartNode)
{
    TestWorldView world;
    world.graph = makeGraph(
        {{2, 0}, {4, 0}, {8, 0}},
        {{0, 1, 2}, {1, 2, 4}});
    TestContext context(3.2, 7.2);
    auto planner = makePlanner();

    const auto output = planner.plan(context.context, world);

    ASSERT_TRUE(output.has_value());
    ASSERT_FALSE(output->poses.empty());
    for (const auto& pose : output->poses)
        EXPECT_GE(pose.position.x, 3.0);
}

TEST(RoutePlanner, RespectsDirectedEdgesAfterWeakConnectivityCheck)
{
    TestWorldView world;
    world.graph = makeGraph({{0, 0}, {4, 0}}, {{0, 1, 1}});
    TestContext context(3.8, 0.2);
    auto planner = makePlanner();

    EXPECT_FALSE(planner.plan(context.context, world).has_value());
}

TEST(RoutePlanner, ObstacleAwareConnectorGoesAroundAfiniteWall)
{
    TestWorldView world;
    world.graph = makeGraph({{4, 0}, {8, 0}}, {{0, 1, 4}});
    world.vertical_wall_cell = 2;
    world.finite_wall = true;
    TestContext context(1.5, 8.0);
    auto planner = makePlanner();

    const auto output = planner.plan(context.context, world);

    ASSERT_TRUE(output.has_value());
    bool went_around = false;
    for (const auto& pose : output->poses) {
        went_around = went_around || std::abs(pose.position.y) >= 1.5;
        if (std::floor(pose.position.x / world.step) == world.vertical_wall_cell) {
            EXPECT_TRUE(world.isWalkable({
                pose.position.x, pose.position.y, pose.position.z}));
        }
    }
    EXPECT_TRUE(went_around);
}

TEST(RoutePlanner, IncludeConnectorsChangesOutputAndWallCanBlockPlanning)
{
    TestWorldView world;
    world.graph = makeGraph(
        {{2, 0}, {8, 0}, {9, 0}},
        {{1, 2, 1}});
    TestContext context(2.2, 8.2);

    auto planner_with_connectors = makePlanner(true);
    auto planner_without_connectors = makePlanner(false);
    const auto with_connectors = planner_with_connectors.plan(context.context, world);
    const auto without_connectors = planner_without_connectors.plan(context.context, world);

    ASSERT_TRUE(with_connectors.has_value());
    ASSERT_TRUE(without_connectors.has_value());
    EXPECT_LT(without_connectors->poses.size(), with_connectors->poses.size());

    world.vertical_wall_cell = 2;
    EXPECT_FALSE(planner_with_connectors.plan(context.context, world).has_value());
}

TEST(RoutePlanner, HandlesEmptyGraphNullWorldGraphAndEmptyReference)
{
    TestWorldView world;
    world.graph = makeGraph({{0, 0}, {1, 0}}, {{0, 1, 1}});
    TestContext context(0.2, 0.8);
    auto planner = makePlanner();

    world.null_graph = true;
    EXPECT_FALSE(planner.plan(context.context, world).has_value());

    world.null_graph = false;
    world.graph = {};
    EXPECT_FALSE(planner.plan(context.context, world).has_value());

    world.graph = makeGraph({{0, 0}, {1, 0}}, {{0, 1, 1}});
    context.reference_trajectory.poses.clear();
    EXPECT_FALSE(planner.plan(context.context, world).has_value());
}

TEST(RoutePlanner, PlanningWithoutVisualizerIsSafe)
{
    TestWorldView world;
    world.graph = makeGraph({{0, 0}, {1, 0}}, {{0, 1, 1}});
    TestContext context(0.2, 0.8);
    auto planner = makePlanner();

    EXPECT_TRUE(planner.plan(context.context, world).has_value());
}
