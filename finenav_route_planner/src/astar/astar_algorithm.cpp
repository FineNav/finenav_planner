// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_route_planner/astar/astar_algorithm.hpp"

#include <algorithm>
#include <chrono>

namespace astar {

AStarAlgorithm::AStarAlgorithm(IsWalkableFn is_walkable, GetCostFn get_cost)
    : is_walkable_(std::move(is_walkable)), get_cost_(std::move(get_cost)) {}

AStarAlgorithm::~AStarAlgorithm() = default;

double AStarAlgorithm::heuristicValue(const Vec3& from, const Vec3& goal) const {
    if (heuristic_ == Heuristic::Zero) return 0.0;
    double value = std::numeric_limits<double>::quiet_NaN();
    if (custom_heur_fn_) value = custom_heur_fn_(from, goal, movement_weight_);
    if (!std::isfinite(value) || value < 0.0) value = calculateHeuristic(heuristic_, from, goal);
    return value * greedy_weight_;
}

void AStarAlgorithm::relaxEdge(const AstarNode& current, const Vec3& target,
                               const bool precomputed_cost, const double supplied_cost,
                               const Vec3* goal) {
    if (visited_.contains(target)) return;

    double edge_cost = supplied_cost;
    if (!precomputed_cost) {
        if (edge_cost_fn_) {
            const std::optional<double> evaluated =
                edge_cost_fn_(current.pos, target, movement_weight_);
            if (!evaluated || *evaluated < 0.0 || !std::isfinite(*evaluated)) return;
            edge_cost = *evaluated;
        } else {
            if (!is_walkable_(target)) return;
            const double map_cost = get_cost_(target);
            edge_cost = calculateStepCost(current.pos, target) *
                        (movement_weight_ + map_cost);
            if (edge_cost < 0.0 || !std::isfinite(edge_cost)) return;
        }
    }
    if (edge_cost < 0.0 || !std::isfinite(edge_cost)) return;

    const double tentative_g = current.g + edge_cost;
    if (!std::isfinite(tentative_g)) return;
    const auto found = came_from_.find(target);
    if (found != came_from_.end() && tentative_g >= found->second.g) return;

    AstarNode next(target);
    next.g = tentative_g;
    next.h = goal ? heuristicValue(target, *goal) : 0.0;
    next.updateF();
    next.parent = current.pos;
    came_from_[target] = next;
    open_set_.push(next);
}

std::optional<std::vector<Vec3>> AStarAlgorithm::findPath(
    const Vec3& start, const Vec3& goal) {
    if (!is_walkable_(start) || !is_walkable_(goal)) return std::nullopt;

    open_set_ = {};
    visited_.clear();
    came_from_.clear();

    int iterations = 0;
    const auto start_time = std::chrono::steady_clock::now();
    std::optional<AstarNode> best_goal_node;
    double best_goal_dist = std::numeric_limits<double>::infinity();

    AstarNode start_node(start);
    start_node.g = 0.0;
    start_node.h = heuristicValue(start, goal);
    start_node.updateF();
    start_node.parent = start;
    open_set_.push(start_node);
    came_from_[start] = start_node;

    while (!open_set_.empty()) {
        if (max_iterations_ >= 0 && iterations++ > max_iterations_) break;
        const double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start_time).count();
        if (elapsed > max_planning_time_) break;

        const AstarNode current = open_set_.top();
        open_set_.pop();
        if (visited_.contains(current.pos)) continue;
        visited_.insert(current.pos);

        if (goal_checker_ ? goal_checker_(current.pos, goal) : current.pos == goal)
            return reconstructPath(current.pos);

        const double goal_dist = cell_distance_fn_
            ? cell_distance_fn_(current.pos, goal)
            : cellDistance(current.pos, goal);
        if (std::isfinite(goal_dist) && goal_dist < best_goal_dist) {
            best_goal_dist = goal_dist;
            best_goal_node = current;
        }

        for (const Vec3& neighbor : getNeighbors(current.pos, connectivity_))
            relaxEdge(current, neighbor, false, 0.0, &goal);

        if (extra_edges_fn_) {
            extra_edges_buf_.clear();
            extra_edges_fn_(current.pos, movement_weight_, extra_edges_buf_);
            for (const GraphEdge& edge : extra_edges_buf_) {
                if (edge.target == current.pos || edge.cost < 0.0 ||
                    !std::isfinite(edge.cost) || visited_.contains(edge.target))
                    continue;
                relaxEdge(current, edge.target, true, edge.cost, &goal);
            }
        }
    }

    if (best_goal_node && best_goal_dist <= goal_tolerance_)
        return reconstructPath(best_goal_node->pos);
    return std::nullopt;
}

std::vector<Vec3> AStarAlgorithm::reconstructPath(const Vec3& goal) const {
    return reconstructPathImpl(goal, came_from_,
        [](const AstarNode& node) { return node.parent; });
}

std::optional<std::vector<Vec3>> AStarAlgorithm::findPathToAny(
    const Vec3& start, IsGoalFn is_goal, GoalFilterFn accept_goal) {
    if (!is_walkable_(start)) return std::nullopt;

    open_set_ = {};
    visited_.clear();
    came_from_.clear();

    int iterations = 0;
    const auto start_time = std::chrono::steady_clock::now();
    AstarNode start_node(start);
    start_node.g = 0.0;
    start_node.h = 0.0;
    start_node.updateF();
    start_node.parent = start;
    open_set_.push(start_node);
    came_from_[start] = start_node;
    std::optional<Vec3> best_fallback;

    while (!open_set_.empty()) {
        if (max_iterations_ >= 0 && iterations++ > max_iterations_) break;
        const double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start_time).count();
        if (elapsed > max_planning_time_) break;

        const AstarNode current = open_set_.top();
        open_set_.pop();
        if (visited_.contains(current.pos)) continue;
        visited_.insert(current.pos);

        if (is_goal(current.pos)) {
            if (!accept_goal || accept_goal(current.pos))
                return reconstructPath(current.pos);
            if (!best_fallback) best_fallback = current.pos;
        }

        for (const Vec3& neighbor : getNeighbors(current.pos, connectivity_))
            relaxEdge(current, neighbor, false, 0.0, nullptr);

        if (extra_edges_fn_) {
            extra_edges_buf_.clear();
            extra_edges_fn_(current.pos, movement_weight_, extra_edges_buf_);
            for (const GraphEdge& edge : extra_edges_buf_) {
                if (edge.target == current.pos || edge.cost < 0.0 ||
                    !std::isfinite(edge.cost) || visited_.contains(edge.target))
                    continue;
                relaxEdge(current, edge.target, true, edge.cost, nullptr);
            }
        }
    }

    if (best_fallback) return reconstructPath(*best_fallback);
    return std::nullopt;
}

} // namespace astar
