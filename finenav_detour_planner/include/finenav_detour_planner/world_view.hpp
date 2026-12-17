// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include "finenav_core/plugin_planner.hpp"

namespace finenav_detour_planner {

/// World coordinates in metres, yaw in radians, normalized costs in [0, 1].
/// The view owns the collision geometry and any additional clearance margin.
class IWorldView {
public:
    virtual ~IWorldView() = default;
    virtual double getStepSize() const = 0;
    virtual bool isWalkable(const finenav::common::Position3D& p) const = 0;
    virtual double getCost(const finenav::common::Position3D& p) const = 0;

    virtual bool supportsPoseCheck() const { return false; }
    virtual bool isPoseWalkable(double x, double y, double /*yaw*/) const {
        return isWalkable({x, y, 0.0});
    }
    virtual bool isPoseLethal(double x, double y, double yaw) const {
        return !isPoseWalkable(x, y, yaw);
    }
};

}  // namespace finenav_detour_planner
