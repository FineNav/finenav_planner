// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>

#include "finenav_core/plugin_planner.hpp"
#include "finenav_detour_planner/finenav_detour_planner_params.hpp"
#include "finenav_detour_planner/world_view.hpp"

namespace finenav_detour_planner {

class DetourPlanner {
public:
    using ConfigType = Params;
    using IWorldView = finenav_detour_planner::IWorldView;
    static constexpr finenav::core::IOProfile InputProfile{.pose = true};
    static constexpr finenav::core::IOProfile OutputProfile{.pose = true};
    using Context = finenav::core::PlanningContext<DetourPlanner>;
    using Result = std::optional<finenav::core::OutputTrajectoryT<DetourPlanner>>;

    void configure(const ConfigType& params);
    void reset();
    Result plan(const Context& ctx, const IWorldView& world_view);

private:
    struct ReferenceFingerprint {
        std::size_t size;
        double first_x, first_y, last_x, last_y;
        bool operator==(const ReferenceFingerprint&) const = default;
    };

    std::optional<std::size_t> findBlockage(const Context& ctx, const IWorldView& world_view,
                                           std::size_t scan_start) const;

    ConfigType params_;
    std::optional<ReferenceFingerprint> reference_;
    std::optional<std::size_t> held_blocked_idx_;
    std::int64_t clear_frames_ = 0;
};

}  // namespace finenav_detour_planner
