// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include "finenav_detour_planner/detour_planner.hpp"

namespace finenav_detour_planner::detail {

double robotYaw(const DetourPlanner::Context& ctx);
double waypointYaw(const DetourPlanner::Context& ctx, std::size_t index);

/// Return the reference unchanged if no connector can be built.
finenav::core::OutputTrajectoryT<DetourPlanner> connect(
    const DetourPlanner::Context& ctx, const IWorldView& view, const Params& params,
    std::size_t first_candidate);

}  // namespace finenav_detour_planner::detail
