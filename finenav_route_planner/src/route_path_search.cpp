// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_route_planner/route_path_search.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include "finenav_core/algo_register_macros.hpp"
#include "finenav_route_planner/common/snap_search_utils.hpp"
#include "finenav_route_planner/route/route_search.hpp"
#include "finenav_visualizer/color.hpp"
#include "finenav_visualizer/marker_viz.hpp"

namespace finenav {
namespace {
using Pose = geometry_msgs::msg::Pose;
using Mask = std::vector<bool>;
using Incoming = std::vector<std::vector<size_t>>;

Mask component(const route::Graph& graph, const Incoming& incoming, size_t root)
{
    Mask seen(graph.nodes.size());
    std::queue<size_t> pending;
    const auto visit = [&](size_t i) {
        if (seen[i]) return;
        seen[i] = true;
        pending.push(i);
    };
    visit(root);
    while (!pending.empty()) {
        const auto i = pending.front();
        pending.pop();
        for (const auto& edge : graph.adj[i]) visit(edge.to_index);
        for (auto from : incoming[i]) visit(from);
    }
    return seen;
}

struct RouteSnap {
    size_t index;
    std::vector<Position3D> connector;
};

// Node selection, component-restricted re-selection and curve projection use
// the same Dijkstra cost. Within one cell prefer the closest exact point.
template<class PointAt>
std::optional<RouteSnap> snapToPoints(const Pose& pose, const astar::IWorldView& view,
                                      const route_planner::Params& params, size_t begin,
                                      size_t end, PointAt point, const Mask* allowed = nullptr)
{
    const snap::CellGrid grid{view.getStepSize()};
    const auto& p = pose.position;
    // Leave room for signed Chebyshev differences and neighbour expansion.
    const auto inRange = [&](double value) {
        return std::abs(value / grid.step) < std::numeric_limits<int>::max() / 4;
    };
    if (!inRange(p.x) || !inRange(p.y)) return std::nullopt;
    const auto origin = grid.toCell(p.x, p.y);
    std::unordered_map<astar::Vec3, size_t, astar::Vec3Hash> targets;
    int depth = 0;
    for (size_t i = begin; i < end; ++i) {
        if (allowed && !(*allowed)[i]) continue;
        const auto q = point(i);
        if (!inRange(q.x) || !inRange(q.y)) return std::nullopt;
        const auto cell = grid.toCell(q.x, q.y);
        auto [it, inserted] = targets.emplace(cell, i);
        if (!inserted) {
            const auto prev = point(it->second);
            if (std::hypot(q.x - p.x, q.y - p.y) < std::hypot(prev.x - p.x, prev.y - p.y))
                it->second = i;
        }
        depth = std::max(depth, snap::chebyshev(cell, origin));
    }
    if (targets.empty()) return std::nullopt;
    auto search = snap::makeSnapSearch(view, grid, origin, depth, params.obstacle_cost_weight,
                                       params.max_planning_time);
    const auto cells = search.findPathToAny(origin, [&](const auto& c) { return targets.contains(c); });
    if (!cells || cells->empty()) return std::nullopt;
    const auto index = targets.at(cells->back());
    return RouteSnap{index, snap::buildConnector(pose, *cells, grid, point(index))};
}
} // namespace

void RoutePathSearch::configure(const ConfigType& params)
{
    params_ = params;
}

void RoutePathSearch::setVisualizer(const viz::FineNavVisualizer& visualizer)
{
    visualizer_ = visualizer;
}

bool RoutePathSearch::visualizationEnabled() const
{
    return visualizer_ && params_.viz_enabled && !params_.viz_topic.empty();
}

void RoutePathSearch::visualizePath(const OutputTrajectoryT<RoutePathSearch>& path)
{
    if (!visualizationEnabled() || path.poses.empty()) return;
    std::vector<Eigen::Vector3d> points;
    points.reserve(path.poses.size());
    for (const auto& pose : path.poses) {
        const auto& p = pose.position;
        points.emplace_back(p.x, p.y, p.z + params_.viz_z_offset);
    }
    auto& markers = visualizer_->markers(params_.viz_topic);
    if (points.size() > 1) markers.addLineStrip(points, 0.05, viz::Color{0.0f, 0.95f, 1.0f});
    markers.addSphere(points.front(), 0.07, viz::Color{0.1f, 0.55f, 1.0f});
    markers.addSphere(points.back(), 0.08, viz::Color{1.0f, 0.2f, 0.85f});
    visualizer_->publish(markers, common::Frame::World);
}

void RoutePathSearch::visualizeFailure(const Position3D& goal)
{
    if (!visualizationEnabled()) return;
    if (!std::isfinite(goal.x) || !std::isfinite(goal.y) || !std::isfinite(goal.z)) return;
    auto& markers = visualizer_->markers(params_.viz_topic);
    markers.addSphere({goal.x, goal.y, goal.z + params_.viz_z_offset}, 0.09, viz::ColorName::RED);
    visualizer_->publish(markers, common::Frame::World);
}

RoutePathSearch::Result RoutePathSearch::plan(const Context& ctx, const IWorldView& view)
{
    const auto& start = ctx.robot_state.pose;
    if (ctx.ref_traj.poses.empty()) {
        // No goal available: mark the robot's current position instead.
        visualizeFailure({start.position.x, start.position.y, start.position.z});
        return std::nullopt;
    }
    const auto& goal = ctx.ref_traj.poses.back();
    const auto fail = [&]() -> Result {
        visualizeFailure({goal.position.x, goal.position.y, goal.position.z});
        return std::nullopt;
    };
    const auto* graph = view.getGraph();
    const double step = view.getStepSize();
    if (!graph || graph->nodes.empty() || graph->adj.size() != graph->nodes.size() ||
        !(step > 0.0) || !std::isfinite(step)) return fail();

    const auto snapNode = [&](const Pose& pose, const Mask* allowed = nullptr) {
        return snapToPoints(pose, view, params_, 0, graph->nodes.size(), [&](size_t i) {
            const auto& node = graph->nodes[i];
            return Position3D{node.x, node.y, 0.0};
        }, allowed);
    };
    auto start_snap = snapNode(start);
    if (!start_snap) return fail();
    auto goal_snap = snapNode(goal);
    if (!goal_snap) return fail();

    // Weak connectivity only determines which endpoint needs correction.
    // The actual route must still respect the direction of every edge.
    Incoming incoming(graph->nodes.size());
    for (size_t i = 0; i < graph->adj.size(); ++i) {
        for (const auto& edge : graph->adj[i]) {
            if (edge.to_index >= incoming.size()) return fail();
            incoming[edge.to_index].push_back(i);
        }
    }
    const auto cc_start = component(*graph, incoming, start_snap->index);
    if (!cc_start[goal_snap->index]) {
        const auto cc_goal = component(*graph, incoming, goal_snap->index);
        const bool fix_start = std::count(cc_start.begin(), cc_start.end(), true) <
                               std::count(cc_goal.begin(), cc_goal.end(), true);
        auto& corrected = fix_start ? start_snap : goal_snap;
        corrected = snapNode(fix_start ? start : goal, fix_start ? &cc_goal : &cc_start);
        if (!corrected) {
            static rclcpp::Clock clock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("RoutePathSearch"), clock, 2000,
                "Cannot re-snap %s to the other route component", fix_start ? "start" : "goal");
            return fail();
        }
    }

    const auto path = route::findRoute(*graph, start_snap->index, goal_snap->index, params_.path_density);
    if (!path || path->empty()) return fail();
    const auto sample = [&](size_t i) {
        return Position3D{(*path)[i].first, (*path)[i].second, 0.0};
    };
    // Keep the validated node connectors if projection times out. Restrict
    // exit to the suffix so trimming cannot reverse the directed route.
    auto entry = snapToPoints(start, view, params_, 0, path->size(), sample);
    const size_t first = entry ? entry->index : 0;
    auto exit = snapToPoints(goal, view, params_, first, path->size(), sample);
    const size_t last = exit ? exit->index : path->size() - 1;
    const auto& prefix = entry ? entry->connector : start_snap->connector;
    const auto& suffix = exit ? exit->connector : goal_snap->connector;

    OutputTrajectoryT<RoutePathSearch> output;
    output.poses.reserve(last - first + 1 + (params_.include_connectors ? prefix.size() + suffix.size() : 0));
    const auto append = [&](const Position3D& p) {
        if (!output.poses.empty()) {
            const auto& prev = output.poses.back().position;
            if (std::hypot(prev.x - p.x, prev.y - p.y) < 1e-6) return;
        }
        auto& pose = output.poses.emplace_back();
        pose.position.x = p.x;
        pose.position.y = p.y;
        pose.orientation.w = 1.0;
    };
    if (params_.include_connectors) {
        for (const auto& p : prefix) append(p);
    }
    for (size_t i = first; i <= last; ++i) append(sample(i));
    if (params_.include_connectors) {
        for (auto it = suffix.rbegin(); it != suffix.rend(); ++it) append(*it);
    }
    visualizePath(output);
    return output;
}

} // namespace finenav

FINENAV_REGISTER_PLANNER(finenav::RoutePathSearch, route_planner)
