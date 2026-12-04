// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_route_planner/astar_path_search.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <geometry_msgs/msg/pose.hpp>

#include "finenav_core/algo_register_macros.hpp"
#include "finenav_visualizer/color.hpp"
#include "finenav_visualizer/marker_viz.hpp"

using finenav::common::Position3D;
using finenav::common::Region3D;
using finenav::core::IOProfile;
using finenav::core::PlanningContext;
using finenav::core::OutputTrajectoryT;
namespace finenav {

void AstarPathSearch::configure(const ConfigType& params)
{
    if      (params.connectivity == "4")  connectivity_ = astar::Connectivity::N4;
    else if (params.connectivity == "8")  connectivity_ = astar::Connectivity::N8;
    else if (params.connectivity == "6")  connectivity_ = astar::Connectivity::N6;
    else if (params.connectivity == "18") connectivity_ = astar::Connectivity::N18;
    else                                  connectivity_ = astar::Connectivity::N26;

    if      (params.heuristic == "Manhattan") heuristic_ = astar::Heuristic::Manhattan;
    else if (params.heuristic == "Chebyshev") heuristic_ = astar::Heuristic::Chebyshev;
    else                                       heuristic_ = astar::Heuristic::Euclidean;

    goal_tolerance_m_  = params.goal_tolerance;
    max_iterations_    = params.max_iterations;
    max_planning_time_ = params.max_planning_time;
    movement_weight_   = params.movement_weight;
    greedy_weight_     = params.greedy_weight;
    viz_enabled_      = params.viz_enabled;
    viz_topic_        = params.viz_topic;
    viz_z_offset_     = params.viz_z_offset;
}

void AstarPathSearch::setVisualizer(const finenav::viz::FineNavVisualizer& visualizer)
{
    visualizer_ = visualizer;
    have_visualizer_ = true;
}

bool AstarPathSearch::visualizationEnabled() const
{
    return have_visualizer_ && viz_enabled_ && !viz_topic_.empty();
}

void AstarPathSearch::visualizePath(const OutputTrajectoryT<AstarPathSearch>& path)
{
    if (!visualizationEnabled() || path.poses.empty()) return;

    const viz::Color low{0.0f, 0.95f, 1.0f};
    const viz::Color high{0.15f, 0.40f, 1.0f};
    std::vector<Eigen::Vector3d> points;
    points.reserve(path.poses.size());
    double z_min = path.poses.front().position.z;
    double z_max = z_min;
    for (const auto& pose : path.poses) {
        const auto& p = pose.position;
        z_min = std::min(z_min, p.z);
        z_max = std::max(z_max, p.z);
        points.emplace_back(p.x, p.y, p.z + viz_z_offset_);
    }

    auto& markers = visualizer_.markers(viz_topic_);
    if (z_max - z_min < 1e-3) {
        markers.addLineStrip(points, 0.05, low);
    } else {
        const viz::ColorScale scale(z_min, z_max, low, high);
        for (std::size_t i = 1; i < points.size(); ++i) {
            const double height = std::midpoint(path.poses[i - 1].position.z,
                                                path.poses[i].position.z);
            markers.addLine(points[i - 1], points[i], 0.05, scale.at(height));
        }
    }
    markers.addSphere(points.front(), 0.07, viz::Color{0.1f, 0.55f, 1.0f});
    markers.addSphere(points.back(), 0.08, viz::Color{1.0f, 0.2f, 0.85f});
    visualizer_.publish(markers, common::Frame::World);
}

void AstarPathSearch::visualizeFailure(const Position3D& goal)
{
    if (!visualizationEnabled()) return;
    if (!std::isfinite(goal.x) || !std::isfinite(goal.y) || !std::isfinite(goal.z)) return;
    auto& markers = visualizer_.markers(viz_topic_);
    markers.addSphere({goal.x, goal.y, goal.z + viz_z_offset_}, 0.09, viz::ColorName::RED);
    visualizer_.publish(markers, common::Frame::World);
}

AstarPathSearch::Result AstarPathSearch::plan(
    const Context&  ctx,
    const IWorldView& world_view)
{
    const double step = world_view.getStepSize();
    auto is_walkable = [&](const astar::Vec3& c) -> bool {
        return world_view.isCellWalkable(c);
    };
    auto get_cost = [&](const astar::Vec3& c) -> double {
        return world_view.getCost(world_view.cellToWorld(c));
    };

    if (!(step > 0.0) || !std::isfinite(step)) return std::nullopt;
    if (ctx.ref_traj.poses.empty()) return std::nullopt;

    const auto& sp = ctx.robot_state.pose.position;
    const auto& gp = ctx.ref_traj.poses.back().position;

    const auto start_cell = world_view.worldToCell({sp.x, sp.y, sp.z});
    const auto goal_cell = world_view.worldToCell({gp.x, gp.y, gp.z});
    if (!start_cell || !goal_cell) {
        visualizeFailure({gp.x, gp.y, gp.z});
        return std::nullopt;
    }
    const astar::Vec3 start = *start_cell;
    const astar::Vec3 goal = *goal_cell;

    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setConnectivity(connectivity_);
    algo.setHeuristic(heuristic_);
    algo.setGoalTolerance(goal_tolerance_m_ / step);
    algo.setMaxIterations(max_iterations_);
    algo.setMaxPlanningTime(max_planning_time_);
    algo.setMovementWeight(movement_weight_);
    algo.setGreedyWeight(greedy_weight_);
    algo.setEdgeCost([&](const astar::Vec3& from, const astar::Vec3& to, double weight) {
        return world_view.computeEdgeCost(from, to, weight);
    });
    algo.setGoalChecker([&](const astar::Vec3& current, const astar::Vec3& target) {
        return world_view.isGoalCell(current, target);
    });
    algo.setCellDistance([&](const astar::Vec3& a, const astar::Vec3& b) {
        return world_view.cellDistance(a, b);
    });
    if (world_view.estimateHeuristic(start, goal, movement_weight_).has_value()) {
        algo.setCustomHeuristic([&](const astar::Vec3& from, const astar::Vec3& to, double weight) {
            const auto estimate = world_view.estimateHeuristic(from, to, weight);
            return estimate.value_or(std::numeric_limits<double>::quiet_NaN());
        });
    }
    if (world_view.hasExtraEdges()) {
        algo.setExtraEdges([&](const astar::Vec3& from, double weight,
                               std::vector<astar::GraphEdge>& edges) {
            world_view.getExtraEdges(from, weight, edges);
        });
    }

    auto cell_path = algo.findPath(start, goal);
    if (!cell_path) {
        visualizeFailure({gp.x, gp.y, gp.z});
        return std::nullopt;
    }

    OutputTrajectoryT<AstarPathSearch> output;
    output.poses.reserve(cell_path->size());

    for (const auto& cell : *cell_path) {
        Position3D w = world_view.cellToWorld(cell);
        geometry_msgs::msg::Pose p;
        p.position.x    = w.x;
        p.position.y    = w.y;
        p.position.z    = w.z;
        p.orientation.w = 1.0;
        output.poses.push_back(p);
    }

    visualizePath(output);
    return output;
}

} // namespace finenav

FINENAV_REGISTER_PLANNER(finenav::AstarPathSearch, astar_planner)

