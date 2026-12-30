// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "search.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <queue>
#include <unordered_map>
#include <vector>

namespace finenav_detour_planner::detail {
namespace {

using finenav::common::Position3D;
using Output = finenav::core::OutputTrajectoryT<DetourPlanner>;
using Pose = geometry_msgs::msg::Pose;

struct Cell {
    int x, y;
    bool operator==(const Cell&) const = default;
};

struct Grid {
    double step;
    Cell cell(const Pose& p) const {
        return {static_cast<int>(std::floor(p.position.x / step)),
                static_cast<int>(std::floor(p.position.y / step))};
    }
    Position3D centre(Cell c) const {
        return {(c.x + 0.5) * step, (c.y + 0.5) * step, 0.0};
    }
};

int depth(Cell a, Cell b)
{
    return std::max(std::abs(a.x - b.x), std::abs(a.y - b.y));
}

constexpr std::array<Cell, 8> directions{{
    {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}
}};
constexpr int max_zero_cost_steps = 6;
constexpr double yaw_step = std::numbers::pi / 4.0;

struct State {
    Cell cell;
    int heading;  // Always zero for point search.
    bool operator==(const State&) const = default;
};

struct Hash {
    std::size_t operator()(Cell c) const noexcept {
        return static_cast<std::size_t>(c.x) * 73856093u ^ static_cast<std::size_t>(c.y) * 19349663u;
    }
    std::size_t operator()(State s) const noexcept {
        return (*this)(s.cell) * 8 + s.heading;
    }
};

struct Node {
    double cost;
    State parent;
    bool escaping;
    double map_cost;
    int escape_steps = 0;
};
using Nodes = std::unordered_map<State, Node, Hash>;

struct Entry {
    double f;
    double cost;
    State state;
    bool operator<(const Entry& other) const { return f > other.f; }
};

struct CellBox {
    int min_x, max_x, min_y, max_y;
};

double octileToBox(Cell c, const CellBox& b) noexcept
{
    const int dx = c.x < b.min_x ? b.min_x - c.x : (c.x > b.max_x ? c.x - b.max_x : 0);
    const int dy = c.y < b.min_y ? b.min_y - c.y : (c.y > b.max_y ? c.y - b.max_y : 0);
    const int lo = std::min(dx, dy);
    const int hi = std::max(dx, dy);
    return static_cast<double>(hi) + (std::numbers::sqrt2 - 1.0) * static_cast<double>(lo);
}

Output stitch(const DetourPlanner::Context& ctx, const Grid& grid, const Nodes& nodes,
              State start, State goal, std::size_t rejoin, bool check_pose)
{
    const auto& ref = ctx.ref_traj.poses;
    Output output;
    auto& path = output.poses;
    // The reference supplies the exact rejoin pose, including its orientation.
    for (State s = nodes.at(goal).parent; s != start; s = nodes.at(s).parent) {
        const auto p = grid.centre(s.cell);
        Pose pose;
        pose.position.x = p.x;
        pose.position.y = p.y;
        const double yaw = check_pose ? s.heading * yaw_step : 0.0;
        pose.orientation.z = std::sin(yaw / 2.0);
        pose.orientation.w = std::cos(yaw / 2.0);
        path.push_back(pose);
    }
    const auto& robot = ctx.robot_state.pose;
    if (goal != start || std::hypot(robot.position.x - ref[rejoin].position.x,
                                    robot.position.y - ref[rejoin].position.y) >= 1e-6)
        path.push_back(robot);
    std::reverse(path.begin(), path.end());
    for (std::size_t i = 1; i < path.size(); ++i) {
        const double fraction = static_cast<double>(i) / path.size();
        path[i].position.z = std::lerp(robot.position.z, ref[rejoin].position.z, fraction);
    }
    path.insert(path.end(), ref.begin() + rejoin, ref.end());
    return output;
}

}  // namespace

Output connect(const DetourPlanner::Context& ctx, const IWorldView& view, const Params& params,
               std::size_t first_candidate)
{
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    const auto logger = rclcpp::get_logger("finenav_detour_planner");
    const auto& ref = ctx.ref_traj.poses;
    const auto passThrough = [&] {
        Output output;
        output.poses = ref;
        return output;
    };
    const Grid grid{view.getStepSize()};
    if (!std::isfinite(grid.step) || grid.step <= 0.0) return passThrough();

    const bool check_pose = view.supportsPoseCheck();
    const auto& robot = ctx.robot_state.pose;
    const double rx = robot.position.x, ry = robot.position.y;
    const double yaw = check_pose ? robotYaw(ctx) : 0.0;
    const Cell origin = grid.cell(robot);
    const bool lethal = check_pose ? view.isPoseLethal(rx, ry, yaw)
                                   : !view.isWalkable(grid.centre(origin));
    if (lethal) {
        RCLCPP_WARN_THROTTLE(logger, clock, 2000,
            "[Detour] Blocked start (%.2f, %.2f), passing through reference.", rx, ry);
        return passThrough();
    }
    const bool escaping = check_pose && !view.isPoseWalkable(rx, ry, yaw);
    const State start{origin, (static_cast<int>(std::lround(yaw / yaw_step)) + 8) % 8};

    // Leave lateral room for detours even a few cells from the final waypoint.
    std::unordered_map<Cell, std::vector<std::size_t>, Hash> goals;
    std::vector<CellBox> goal_boxes;
    const int scan_cells = static_cast<int>(std::ceil(params.scan_distance_m / grid.step));
    int radius = std::max(0, scan_cells);
    constexpr std::size_t box_chunk = 32;
    for (std::size_t i = first_candidate; i < ref.size(); ++i) {
        const Cell c = grid.cell(ref[i]);
        goals[c].push_back(i);
        radius = std::max(radius, depth(c, origin));
        if ((i - first_candidate) % box_chunk == 0) {
            goal_boxes.push_back({c.x, c.x, c.y, c.y});
        } else {
            auto& b = goal_boxes.back();
            b.min_x = std::min(b.min_x, c.x);
            b.max_x = std::max(b.max_x, c.x);
            b.min_y = std::min(b.min_y, c.y);
            b.max_y = std::max(b.max_y, c.y);
        }
    }
    const auto heuristic = [&](Cell c) noexcept {
        if (goal_boxes.empty()) return 0.0;
        double best = std::numeric_limits<double>::infinity();
        for (const auto& b : goal_boxes) {
            const double d = octileToBox(c, b);
            if (d < best) {
                best = d;
                if (best == 0.0) break;
            }
        }
        return best;
    };

    Nodes nodes;
    std::priority_queue<Entry> open;
    nodes.emplace(start, Node{0.0, start, escaping, escaping ? view.getCost({rx, ry, 0.0}) : 0.0});
    open.push({heuristic(origin), 0.0, start});
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(params.max_planning_time);
    std::size_t iterations = 0;
    while (!open.empty()) {
        if (iterations++ % 64 == 0 && std::chrono::steady_clock::now() >= deadline) break;
        const auto [f_val, cost, current] = open.top();
        (void)f_val;
        open.pop();
        const Node node = nodes.at(current);
        if (cost > node.cost) continue;

        if (!node.escaping) {
            const auto hit = goals.find(current.cell);
            if (hit != goals.end()) {
                // The arrival heading can be safe while the outgoing tangent is blocked.
                for (const auto index : hit->second) {
                    const auto& p = ref[index].position;
                    if (check_pose && !view.isPoseWalkable(p.x, p.y, waypointYaw(ctx, index)))
                        continue;
                    return stitch(ctx, grid, nodes, start, current, index, check_pose);
                }
            }
        }

        for (int i = 0; i < 8; ++i) {
            if (check_pose) {
                const int delta = std::abs(i - current.heading);
                if (std::min(delta, 8 - delta) > (current == start ? 2 : 1)) continue;
            }
            const Cell c{current.cell.x + directions[i].x, current.cell.y + directions[i].y};
            if (depth(c, origin) > radius) continue;
            const State next{c, check_pose ? i : 0};
            const double step_cost = i % 2 ? std::numbers::sqrt2 : 1.0;
            const auto it = nodes.find(next);
            if (it != nodes.end() && it->second.cost <= cost + step_cost) continue;

            const auto p = grid.centre(c);
            const double heading = i * yaw_step;
            const bool walkable = check_pose ? view.isPoseWalkable(p.x, p.y, heading)
                                             : view.isWalkable(p);
            if (!walkable && !node.escaping) continue;
            const double map_cost = view.getCost(p);
            // An exit is always valid. Only intermediate margin poses need a
            // descent test or a bounded allowance when the base sees no cost.
            int escape_steps = 0;
            if (!walkable) {
                if (view.isPoseLethal(p.x, p.y, heading)) continue;
                escape_steps = node.escape_steps;
                if (node.map_cost > 0.0) {
                    if (map_cost >= node.map_cost) continue;
                } else if (++escape_steps > max_zero_cost_steps) {
                    continue;
                }
            }

            const double total = cost + step_cost * (1.0 + params.obstacle_cost_weight * map_cost);
            if (it != nodes.end() && it->second.cost <= total) continue;
            nodes.insert_or_assign(next, Node{total, current, !walkable, map_cost, escape_steps});
            open.push({total + heuristic(c), total, next});
        }
    }
    RCLCPP_WARN_THROTTLE(logger, clock, 2000,
        "[Detour] Search %s from (%.2f, %.2f), passing through reference.",
        open.empty() ? "exhausted" : "timed out", rx, ry);
    return passThrough();
}

}  // namespace finenav_detour_planner::detail
