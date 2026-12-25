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
 * Modifications: Decoupled the controller implementation from Nav2 nodes and adapted planning, configuration,
 *   and reset behavior to FineNav.
 */

#include "finenav_mppi_SE2/mppi_se2.hpp"

#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <utility>

#include "finenav_core/algo_register_macros.hpp"
#include "finenav_mppi_SE2/optimizer.hpp"
#include "finenav_mppi_SE2/tools/trajectory_visualizer.hpp"

namespace finenav_mppi_SE2 {

namespace {
bool isPositiveFinite(double value) {
    // This translation unit is built with -ffast-math, which assumes finite floating-point values.
    constexpr std::uint64_t positive_infinity = 0x7FF0000000000000ULL;
    const auto bits = std::bit_cast<std::uint64_t>(value);
    return bits > 0 && bits < positive_infinity;
}

bool isNonNegativeFinite(double value) {
    // Unsigned IEEE-754 encodings below +Inf are non-negative and finite. Accept -0 as well.
    constexpr std::uint64_t positive_infinity = 0x7FF0000000000000ULL;
    constexpr std::uint64_t negative_zero = 0x8000000000000000ULL;
    const auto bits = std::bit_cast<std::uint64_t>(value);
    return bits < positive_infinity || bits == negative_zero;
}

template <typename DataPacketT>
nav_msgs::msg::Path toPath(const DataPacketT& data, const std::string& frame_id) {
    nav_msgs::msg::Path path;
    path.header.frame_id = frame_id;
    path.header.stamp = rclcpp::Clock().now();
    if constexpr (requires { data.poses; }) {
        path.poses.reserve(data.poses.size());
        for (const auto& pose : data.poses) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = path.header;
            ps.pose = pose;
            path.poses.push_back(ps);
        }
    }
    return path;
}
}  // namespace

MPPISE2::MPPISE2() = default;

MPPISE2::~MPPISE2() = default;

void MPPISE2::setLogger(const rclcpp::Logger& logger) {
    logger_ = logger;
    optimizer_.setLogger(logger);
}

void MPPISE2::setVisualizer(const finenav::viz::FineNavVisualizer& visualizer) {
    visualizer_.setVisualizer(visualizer);
    if (configured_ && visualizer_enabled_) {
        visualizer_.configure(visualizer_config_);
    }
}

void MPPISE2::configure(const ConfigType& params) {
    optimizer_.setLogger(logger_);
    if (params.min_time_steps <= 0) {
        throw std::invalid_argument("min_time_steps must be greater than zero");
    }
    if (!isPositiveFinite(params.adaptive_horizon_linear_vel) ||
        !isPositiveFinite(params.adaptive_horizon_angular_vel)) {
        throw std::invalid_argument("Adaptive horizon speeds must be finite and greater than zero");
    }
    if (!isNonNegativeFinite(params.vx_feedback_tolerance) ||
        !isNonNegativeFinite(params.vy_feedback_tolerance) ||
        !isNonNegativeFinite(params.wz_feedback_tolerance)) {
        throw std::invalid_argument("Velocity feedback tolerances must be finite and non-negative");
    }
    if (params.CostCritic.num_threads <= 0 || params.CostCritic.chunk_size <= 0) {
        throw std::invalid_argument("CostCritic.num_threads and CostCritic.chunk_size must be greater than zero");
    }
    if (params.visualize && (params.visualizer_trajectory_step <= 0 || params.visualizer_time_step <= 0 ||
                             params.visualizer_max_trajectories <= 0 || params.visualizer_publish_rate <= 0.0)) {
        throw std::invalid_argument("Visualizer sampling, maximum trajectories, and publish rate must be greater than zero");
    }
    if (!std::isfinite(params.ax_min) || !std::isfinite(params.ax_max) || !std::isfinite(params.ay_min) ||
        !std::isfinite(params.ay_max) || !std::isfinite(params.az_max) || params.ax_min > 0.0 ||
        params.ax_max < 0.0 || params.ay_min > 0.0 || params.ay_max < 0.0 || params.az_max < 0.0) {
        throw std::invalid_argument("Acceleration limits must satisfy ax_min <= 0 <= ax_max, ax_min <= 0 <= ay_max, and az_max >= 0");
    }

    critics_.clear();
    critics_.push_back(std::make_unique<mppi::critics::ConstraintCritic>());
    mppi::critics::CostCriticExecutionOptions options;
    options.num_threads = static_cast<std::size_t>(params.CostCritic.num_threads);
    options.chunk_size = static_cast<std::size_t>(params.CostCritic.chunk_size);
    critics_.push_back(std::make_unique<mppi::critics::CostCritic>(options));
    critics_.push_back(std::make_unique<mppi::critics::GoalAngleCritic>());
    critics_.push_back(std::make_unique<mppi::critics::GoalCritic>());
    critics_.push_back(std::make_unique<mppi::critics::PathAlignCritic>());
    critics_.push_back(std::make_unique<mppi::critics::PathAngleCritic>());
    critics_.push_back(std::make_unique<mppi::critics::PathFollowCritic>());
    critics_.push_back(std::make_unique<mppi::critics::PreferForwardCritic>());
    critics_.push_back(std::make_unique<mppi::critics::TwirlingCritic>());
    critics_.push_back(std::make_unique<mppi::critics::VelocityDeadbandCritic>());

    visualizer_enabled_ = params.visualize;
    visualizer_config_.trajectory_topic = params.visualizer_trajectory_topic;
    visualizer_config_.trajectory_step = static_cast<std::size_t>(params.visualizer_trajectory_step);
    visualizer_config_.time_step = static_cast<std::size_t>(params.visualizer_time_step);
    visualizer_config_.max_trajectories = static_cast<std::size_t>(params.visualizer_max_trajectories);
    visualizer_config_.publish_rate = params.visualizer_publish_rate;
    if (params.visualize && visualizer_.hasVisualizer()) {
        visualizer_.configure(visualizer_config_);
    } else {
        visualization_generation_.fetch_add(1, std::memory_order_relaxed);
        visualizer_.reset();
    }

    RCLCPP_INFO(logger_, "Initializing MPPI optimizer with %zu critics", critics_.size());
    optimizer_.initialize("MPPISE2", critics_, params);
    configured_ = true;
}

std::optional<finenav::core::Trajectory<MPPISE2::OutputProfile>>
MPPISE2::plan(const Context& ctx, const IWorldView& world_view) {
    if (ctx.ref_traj.poses.empty()) return std::nullopt;

    using Clock = std::chrono::steady_clock;
    using Ms = std::chrono::duration<double, std::milli>;
    const auto started = Clock::now();
    finenav::core::Trajectory<OutputProfile> output;
    const auto& robot_state = ctx.robot_state;
    auto path = toPath(ctx.ref_traj, "map");
    setPlan(path);

    geometry_msgs::msg::PoseStamped pose;
    pose.pose = robot_state.pose;
    pose.header.stamp = rclcpp::Clock().now();
    pose.header.frame_id = "map";

    const auto optimize_started = Clock::now();
    mppi::OptimizationResult result;
    try {
        result = optimizer_.evalControl(pose, robot_state.twist, path_, world_view);
    } catch (const std::exception& e) {
        RCLCPP_WARN(logger_, "[MPPISE2] evalControl failed: %s", e.what());
        return std::nullopt;
    }
    const double optimize_ms = Ms(Clock::now() - optimize_started).count();

    if (visualizer_enabled_) {
        visualizer_.submit(optimizer_.getGeneratedTrajectories(), optimizer_.getCriticCostBreakdown(), result.trajectory,
                           path, visualization_generation_.load(std::memory_order_relaxed));
    }

    const auto& trajectory = result.trajectory;
    const auto& controls = result.controls;
    const std::size_t count = static_cast<std::size_t>(trajectory.rows());
    output.poses.reserve(count);
    output.twists.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        geometry_msgs::msg::Pose pose_msg;
        pose_msg.position.x = trajectory(static_cast<Eigen::Index>(i), 0);
        pose_msg.position.y = trajectory(static_cast<Eigen::Index>(i), 1);
        const float yaw = trajectory(static_cast<Eigen::Index>(i), 2);
        pose_msg.orientation.z = std::sin(yaw * 0.5F);
        pose_msg.orientation.w = std::cos(yaw * 0.5F);
        output.poses.push_back(pose_msg);

        geometry_msgs::msg::Twist twist;
        twist.linear.x = controls(static_cast<Eigen::Index>(i), 0);
        twist.angular.z = controls(static_cast<Eigen::Index>(i), 1);
        twist.linear.y = controls(static_cast<Eigen::Index>(i), 2);
        output.twists.push_back(twist);
    }

    static rclcpp::Clock throttle_clock{RCL_STEADY_TIME};
    RCLCPP_INFO_THROTTLE(logger_, throttle_clock, 2000,
                         "[MPPISE2] evalControl: %.2f ms, total: %.2f ms",
                         optimize_ms, Ms(Clock::now() - started).count());
    return output;
}

void MPPISE2::setPlan(const nav_msgs::msg::Path& path) { path_ = path; }

void MPPISE2::setSpeedLimit(const double&, const bool&) {}

void MPPISE2::reset() {
    const auto generation = visualization_generation_.fetch_add(1, std::memory_order_relaxed) + 1;
    if (visualizer_enabled_) visualizer_.clear(generation);
    optimizer_.reset();
}

}  // namespace finenav_mppi_SE2

FINENAV_REGISTER_PLANNER(finenav_mppi_SE2::MPPISE2, finenav_mppi_SE2)
