// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.
#pragma once

#include "finenav_route_planner/common/vec3.hpp"

namespace astar {

/// Directed graph connection with a complete, nonnegative transition cost.
struct GraphEdge {
    Vec3 target;
    double cost;
};

} // namespace astar
