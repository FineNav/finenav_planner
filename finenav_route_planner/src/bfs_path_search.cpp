// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_route_planner/bfs_path_search.hpp"

#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <limits>

#include "finenav_core/algo_register_macros.hpp"

using finenav::common::Position3D;
using finenav::common::Region3D;
using finenav::core::IOProfile;
using finenav::core::PlanningContext;
using finenav::core::OutputTrajectoryT;
namespace finenav {

void BfsPathSearch::configure(const ConfigType& params)
{
    if      (params.connectivity == "4")  connectivity_ = astar::Connectivity::N4;
    else if (params.connectivity == "8")  connectivity_ = astar::Connectivity::N8;
    else if (params.connectivity == "6")  connectivity_ = astar::Connectivity::N6;
    else if (params.connectivity == "18") connectivity_ = astar::Connectivity::N18;
    else                                  connectivity_ = astar::Connectivity::N26;

    goal_tolerance_m_  = params.goal_tolerance;
    max_iterations_    = params.max_iterations;
    max_planning_time_ = params.max_planning_time;
    movement_weight_   = params.movement_weight;
}

BfsPathSearch::Result BfsPathSearch::plan(
    const Context&  ctx,
    const IWorldView& world_view)
{
    const double step = world_view.getStepSize();
    if (step <= 0.0 || !std::isfinite(step))
        return std::nullopt;

    auto is_walkable = [&](const astar::Vec3& c) -> bool {
        return world_view.isCellWalkable(c);
    };
    auto get_cost = [&](const astar::Vec3& c) -> double {
        return world_view.getCost(world_view.cellToWorld(c));
    };

    if (ctx.ref_traj.poses.empty()) return std::nullopt;

    const auto& sp = ctx.robot_state.pose.position;
    const auto& gp = ctx.ref_traj.poses.back().position;

    const auto start_cell = world_view.worldToCell({sp.x, sp.y, sp.z});
    const auto goal_cell = world_view.worldToCell({gp.x, gp.y, gp.z});
    if (!start_cell || !goal_cell) return std::nullopt;
    const astar::Vec3 start = *start_cell;
    const astar::Vec3 goal = *goal_cell;

    // Zero heuristic expands cells in accumulated-cost order (Dijkstra).
    astar::AStarAlgorithm algo(is_walkable, get_cost);
    algo.setConnectivity(connectivity_);
    algo.setHeuristic(astar::Heuristic::Zero);
    algo.setGoalTolerance(goal_tolerance_m_ / step);
    algo.setMaxIterations(max_iterations_);
    algo.setMaxPlanningTime(max_planning_time_);
    algo.setMovementWeight(movement_weight_);
    algo.setEdgeCost([&](const astar::Vec3& from, const astar::Vec3& to, double weight) {
        return world_view.computeEdgeCost(from, to, weight);
    });
    algo.setGoalChecker([&](const astar::Vec3& current, const astar::Vec3& target) {
        return world_view.isGoalCell(current, target);
    });
    algo.setCellDistance([&](const astar::Vec3& a, const astar::Vec3& b) {
        return world_view.cellDistance(a, b);
    });
    if (world_view.hasExtraEdges()) {
        algo.setExtraEdges([&](const astar::Vec3& from, double weight,
                               std::vector<astar::GraphEdge>& edges) {
            world_view.getExtraEdges(from, weight, edges);
        });
    }

    auto cell_path = algo.findPath(start, goal);
    if (!cell_path)
        return std::nullopt;

    OutputTrajectoryT<BfsPathSearch> output;
    output.poses.reserve(cell_path->size());

    for (const auto& cell : *cell_path) {
        const Position3D w = world_view.cellToWorld(cell);
        geometry_msgs::msg::Pose p;
        p.position.x    = w.x;
        p.position.y    = w.y;
        p.position.z    = w.z;
        p.orientation.w = 1.0;
        output.poses.push_back(p);
    }

    return output;
}

} // namespace finenav

FINENAV_REGISTER_PLANNER(finenav::BfsPathSearch, bfs_planner)

