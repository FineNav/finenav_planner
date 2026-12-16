// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <optional>

#include "finenav_core/plugin_planner.hpp"
#include "finenav_route_planner/route_params.hpp"

#include "finenav_route_planner/common/route_world_view.hpp"
#include "finenav_visualizer/finenav_visualizer.hpp"

namespace finenav {
using finenav::common::Position3D;
using finenav::core::IOProfile;
using finenav::core::PlanningContext;
using finenav::core::InputTrajectoryT;
using finenav::core::OutputTrajectoryT;

/// Directed, planar route planner with obstacle-aware entry and exit.
class RoutePathSearch {
public:
    RoutePathSearch() = default;

    // FineNav framework metadata
    using ConfigType = route_planner::Params;

    static constexpr IOProfile InputProfile = {
        .pose  = true,   // goal = ref_traj.poses.back()
        .vel   = false,
        .accel = false,
        .time  = false
    };
    static constexpr IOProfile OutputProfile = {
        .pose  = true,
        .vel   = false,
        .accel = false,
        .time  = false
    };

    using IWorldView = finenav::IRouteWorldView;

    using Context = PlanningContext<RoutePathSearch>;
    using Result  = std::optional<OutputTrajectoryT<RoutePathSearch>>;

    void configure(const ConfigType& params);
    /// Attach the framework visualizer handle for path diagnostics.
    /// @param visualizer Value-semantic visualizer handle injected by the engine.
    void setVisualizer(const finenav::viz::FineNavVisualizer& visualizer);
    void reset() {}

    Result plan(const Context& ctx, const IWorldView& world_view);

private:
    bool visualizationEnabled() const;
    void visualizePath(const OutputTrajectoryT<RoutePathSearch>& path);
    void visualizeFailure(const Position3D& goal);

    ConfigType params_;
    std::optional<viz::FineNavVisualizer> visualizer_;
};

} // namespace finenav
