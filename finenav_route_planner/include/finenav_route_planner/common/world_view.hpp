// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.
#pragma once
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "finenav_common/geometry_types.hpp"
#include "finenav_route_planner/common/graph_edge.hpp"
#include "finenav_route_planner/common/grid_search_utils.hpp"

namespace astar {
using finenav::common::Position3D;
using finenav::common::Region3D;

/// World-coordinate map queries for grid planners.
/// Positions use WORLD_FIXED_FRAME in metres; the grid is anchored at (0, 0, 0).
class IWorldView {
public:
    virtual ~IWorldView() = default;

    /// Whether the robot can traverse world point p.
    virtual bool isWalkable(const finenav::common::Position3D& p) const = 0;

    /// Nonnegative additional traversal cost at p.
    /// Edge weight = step_cost * (movement_weight + getCost(p)).
    virtual double getCost(const finenav::common::Position3D& p) const = 0;

    /// Grid spacing in metres; must be finite and positive.
    virtual double getStepSize() const = 0;

    /// Snap a world position to a graph node. The default grid is anchored at
    /// the world origin and uses the containing cell.
    virtual std::optional<Vec3> worldToCell(const Position3D& p) const {
        const double step = getStepSize();
        if (!(step > 0.0) || !std::isfinite(step) ||
            !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return std::nullopt;
        const auto index = [step](double value) -> std::optional<int> {
            const double cell = std::floor(value / step);
            if (!std::isfinite(cell) ||
                cell < static_cast<double>(std::numeric_limits<int>::min()) ||
                cell > static_cast<double>(std::numeric_limits<int>::max()))
                return std::nullopt;
            return static_cast<int>(cell);
        };
        const auto x = index(p.x), y = index(p.y), z = index(p.z);
        if (!x || !y || !z) return std::nullopt;
        return Vec3{*x, *y, *z};
    }

    /// Restore the world-space centre of a graph node.
    virtual Position3D cellToWorld(const Vec3& c) const {
        const double step = getStepSize();
        if (!(step > 0.0) || !std::isfinite(step)) return {0.0, 0.0, 0.0};
        const Position3D p{(static_cast<double>(c.x) + 0.5) * step,
                           (static_cast<double>(c.y) + 0.5) * step,
                           (static_cast<double>(c.z) + 0.5) * step};
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return {0.0, 0.0, 0.0};
        return p;
    }

    /// Validate a node in index space. Existing views retain their old
    /// point-based behavior through this default implementation.
    virtual bool isCellWalkable(const Vec3& c) const {
        // computeEdgeCost already converted this node. Keep virtual dispatch
        // through isCellWalkable so index-based overrides retain their veto.
        const auto* query = cell_query_;
        if (query && query->view == this && query->cell == c)
            return isWalkable(query->position);
        return isWalkable(cellToWorld(c));
    }

    /// Evaluate one ordinary neighbour transition.
    virtual std::optional<double> computeEdgeCost(
        const Vec3& from, const Vec3& to, double movement_weight) const {
        const Position3D pos = cellToWorld(to);
        const CellQuery query(this, to, pos);
        if (!isCellWalkable(to)) return std::nullopt;
        return calculateStepCost(from, to) *
               (movement_weight + getCost(pos));
    }

    /// Whether the graph has directed connections outside its regular grid.
    virtual bool hasExtraEdges() const { return false; }

    /// Append all valid outgoing graph connections to an empty output vector.
    virtual void getExtraEdges(const Vec3&, double, std::vector<GraphEdge>&) const {}

    /// Decide whether a node satisfies a requested goal node.
    virtual bool isGoalCell(const Vec3& current, const Vec3& goal) const {
        return current == goal;
    }

    /// Distance in grid units for goal-tolerance checks.
    virtual double cellDistance(const Vec3& a, const Vec3& b) const {
        return astar::cellDistance(a, b);
    }

    /// Optional admissible heuristic in the same units as graph edge costs.
    virtual std::optional<double> estimateHeuristic(
        const Vec3&, const Vec3&, double) const { return std::nullopt; }

private:
    // Per-call reuse, rather than mutable per-view caching: concurrent map
    // readers and nested edge evaluations cannot reuse one another's position.
    struct CellQuery {
        const IWorldView* view;
        Vec3 cell;
        Position3D position;
        const CellQuery* previous;

        CellQuery(const IWorldView* v, const Vec3& c, const Position3D& p)
            : view(v), cell(c), position(p), previous(cell_query_) { cell_query_ = this; }
        ~CellQuery() { cell_query_ = previous; }
        CellQuery(const CellQuery&) = delete;
        CellQuery& operator=(const CellQuery&) = delete;
    };
    inline static thread_local const CellQuery* cell_query_ = nullptr;
};

} // namespace astar
