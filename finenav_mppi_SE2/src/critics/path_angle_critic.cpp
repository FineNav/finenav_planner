/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * This file incorporates work covered by the following copyright and
 * permission notice:
 *
 *   Apache License 2.0
 *
 *   Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
 *   Copyright (c) 2023 Open Navigation LLC
 *
 *   Licensed under the Apache License, Version 2.0 (the "License");
 *   you may not use this file except in compliance with the License.
 *   You may obtain a copy of the License at
 *
 *       http://www.apache.org/licenses/LICENSE-2.0
 *
 *   Unless required by applicable law or agreed to in writing, software
 *   distributed under the License is distributed on an "AS IS" BASIS,
 *   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *   See the License for the specific language governing permissions and
 *   limitations under the License.
 *
 * Modifications Copyright (c) 2026 Chenyang Wang, IWIN-FINS Lab, Shanghai Jiao Tong University.
 * This file has been modified from the original Nav2 source.
 * Modifications: Migrated scoring to Eigen and adapted path-direction evaluation to FineNav interfaces.
 */

#include "finenav_mppi_SE2/critics/path_angle_critic.hpp"

#include <cmath>

namespace mppi::critics {
using namespace finenav_mppi_SE2;

void PathAngleCritic::initialize(const finenav_mppi_SE2::Params& p) {
    logger_ = rclcpp::get_logger("PathAngleCritic");
    const auto& c = p.PathAngleCritic;
    enabled_ = c.enabled;
    power_ = static_cast<unsigned int>(c.cost_power);
    weight_ = static_cast<float>(c.cost_weight);
    offset_from_furthest_ = static_cast<size_t>(c.offset_from_furthest);
    threshold_to_consider_ = static_cast<float>(p.threshold_to_consider);
    max_angle_to_furthest_ = static_cast<float>(c.max_angle_to_furthest);

    // Determine reversing capability from top-level vx_min
    const float vx_min = static_cast<float>(p.vx_min);
    reversing_allowed_ = (vx_min < 0.0f);
    forward_preference_ = !reversing_allowed_;
}

void PathAngleCritic::score(CriticData& data, const IWorldView& world_view) {
    if (!this->enabled_) {
        return;
    }

    if (data.state.local_path_length < threshold_to_consider_) {
        return;
    }

    utils::setPathFurthestPointIfNotSet(data);

    auto offseted_idx = std::min(*data.furthest_reached_path_point + offset_from_furthest_,
                                 static_cast<size_t>(data.path.x.size() - 1));

    const float goal_x = data.path.x(offseted_idx);
    const float goal_y = data.path.y(offseted_idx);

    if (utils::posePointAngle(data.state.pose.pose, goal_x, goal_y, forward_preference_) < max_angle_to_furthest_) {
        return;
    }

    const auto yaws_between_points =
        (goal_y - data.trajectories.y).binaryExpr(goal_x - data.trajectories.x, [](float y, float x) {
            return std::atan2(y, x);
        }).eval();

    const auto yaws = utils::shortest_angular_distance(data.trajectories.yaws, yaws_between_points).abs().eval();

    if (reversing_allowed_ && !forward_preference_) {
        const auto flipped_yaws = utils::normalize_angles(yaws_between_points.array() + static_cast<float>(M_PI));
        const auto yaws_between_points_corrected =
            (yaws < M_PI_2).select(yaws_between_points, flipped_yaws).eval();
        const auto corrected_yaws =
            utils::shortest_angular_distance(data.trajectories.yaws, yaws_between_points_corrected).abs().eval();
        data.costs += (corrected_yaws.rowwise().mean() * weight_).pow(power_);
        RCLCPP_DEBUG(logger_, "Scored");
    } else {
        data.costs += (yaws.rowwise().mean() * weight_).pow(power_);
        RCLCPP_DEBUG(logger_, "Scored");
    }
}

}  // namespace mppi::critics
