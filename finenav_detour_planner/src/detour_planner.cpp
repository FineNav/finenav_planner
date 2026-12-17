// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include "finenav_detour_planner/detour_planner.hpp"

#include <cmath>
#include <limits>

#include "finenav_core/algo_register_macros.hpp"
#include "search.hpp"

namespace finenav_detour_planner {
namespace {

using Pose = geometry_msgs::msg::Pose;

double distance(const Pose& a, const Pose& b)
{
    return std::hypot(b.position.x - a.position.x, b.position.y - a.position.y);
}

std::size_t nearestWaypoint(const DetourPlanner::Context& ctx)
{
    const auto& robot = ctx.robot_state.pose.position;
    const auto& poses = ctx.ref_traj.poses;
    std::size_t nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < poses.size(); ++i) {
        const double dx = poses[i].position.x - robot.x;
        const double dy = poses[i].position.y - robot.y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best) {
            best = d2;
            nearest = i;
        }
    }
    return nearest;
}

}  // namespace

double detail::robotYaw(const DetourPlanner::Context& ctx)
{
    const auto& q = ctx.robot_state.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double detail::waypointYaw(const DetourPlanner::Context& ctx, std::size_t index)
{
    const auto& poses = ctx.ref_traj.poses;
    const auto& p = poses[index].position;
    // Prefer the outgoing tangent at a repeated corner, or the last incoming
    // segment when the route ends in a run of identical points.
    for (std::size_t i = index + 1; i < poses.size(); ++i) {
        const auto& next = poses[i].position;
        if (next.x != p.x || next.y != p.y)
            return std::atan2(next.y - p.y, next.x - p.x);
    }
    for (std::size_t i = index; i > 0; --i) {
        const auto& prev = poses[i - 1].position;
        if (prev.x != p.x || prev.y != p.y)
            return std::atan2(p.y - prev.y, p.x - prev.x);
    }
    return robotYaw(ctx);
}

void DetourPlanner::configure(const ConfigType& params)
{
    params_ = params;
    reset();
}

void DetourPlanner::reset()
{
    reference_.reset();
    held_blocked_idx_.reset();
    clear_frames_ = 0;
}

std::optional<std::size_t> DetourPlanner::findBlockage(
    const Context& ctx, const IWorldView& world_view, std::size_t scan_start) const
{
    const auto& poses = ctx.ref_traj.poses;
    const bool check_pose = world_view.supportsPoseCheck();
    double travelled = 0.0;
    for (std::size_t i = scan_start; i < poses.size(); ++i) {
        if (i > scan_start) {
            travelled += distance(poses[i - 1], poses[i]);
            if (travelled > params_.scan_distance_m) break;
        }
        const finenav::common::Position3D wp{poses[i].position.x, poses[i].position.y, 0.0};
        const bool walkable = check_pose
            ? world_view.isPoseWalkable(wp.x, wp.y, detail::waypointYaw(ctx, i))
            : world_view.isWalkable(wp);
        if (!walkable || world_view.getCost(wp) >= params_.blockage_threshold) return i;
    }
    return std::nullopt;
}

DetourPlanner::Result DetourPlanner::plan(const Context& ctx, const IWorldView& world_view)
{
    const auto& poses = ctx.ref_traj.poses;
    // An upstream layer may not have published yet. Keep the periodic layer alive.
    if (poses.empty()) {
        reset();
        return finenav::core::OutputTrajectoryT<DetourPlanner>{};
    }

    const auto& begin = poses.front().position;
    const auto& end = poses.back().position;
    const ReferenceFingerprint fingerprint{poses.size(), begin.x, begin.y, end.x, end.y};
    if (reference_ && *reference_ != fingerprint) reset();
    reference_ = fingerprint;

    const auto nearest = nearestWaypoint(ctx);
    const auto detected = findBlockage(ctx, world_view, nearest);
    if (params_.blockage_release_frames > 0) {
        if (detected) {
            held_blocked_idx_ = detected;
            clear_frames_ = 0;
        } else if (held_blocked_idx_ &&
                   (*held_blocked_idx_ < nearest || *held_blocked_idx_ >= poses.size() ||
                    ++clear_frames_ >= params_.blockage_release_frames)) {
            reset();
        }
    }

    const auto blockage = detected ? detected : held_blocked_idx_;
    std::size_t first = blockage.value_or(nearest);
    if (blockage) {
        double offset = 0.0;
        while (first + 1 < poses.size() && offset < params_.reconnect_offset_m) {
            offset += distance(poses[first], poses[first + 1]);
            ++first;
        }
    }
    // Hysteresis delays rejoining. The live map alone determines traversability.
    return detail::connect(ctx, world_view, params_, first);
}

}  // namespace finenav_detour_planner

FINENAV_REGISTER_PLANNER(finenav_detour_planner::DetourPlanner, finenav_detour_planner)
