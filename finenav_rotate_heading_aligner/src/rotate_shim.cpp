/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * This file incorporates work covered by the following copyright and
 * permission notice:
 *
 *   Copyright (c) 2021 Samsung Research America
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
 * Modifications Copyright (c) 2026 IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
 * This file has been modified from the original Nav2 source.
 * Modifications: Adapted rotation-before-tracking behavior to the FineNav
 *   Planner interface, parameter library, and planning context.
 */

#include "finenav_rotate_shim/rotate_shim.hpp"

#include <algorithm>
#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>
#include <cmath>

#include "finenav_core/algo_register_macros.hpp"

namespace finenav {

void RotateShim::configure(const ConfigType& params)
{
  forward_sampling_distance_ = params.forward_sampling_distance;
  angular_speed_             = params.angular_speed;
  angular_dist_threshold_    = params.angular_dist_threshold;
  collision_check_step_rad_  = params.collision_check_step_rad;
}

void RotateShim::reset()
{
}

std::optional<Trajectory<RotateShim::OutputProfile>> RotateShim::plan(
    const Context& ctx, const IWorldView& world_view)
{
  const auto& pose = ctx.robot_state.pose;
  const auto command = [&pose](double angular_speed) {
    Trajectory<OutputProfile> output;
    auto& p = output.poses.emplace_back();
    p.position.x = pose.position.x;
    p.position.y = pose.position.y;
    p.position.z = pose.position.z;
    p.orientation.w = pose.orientation.w;
    p.orientation.x = pose.orientation.x;
    p.orientation.y = pose.orientation.y;
    p.orientation.z = pose.orientation.z;
    output.twists.emplace_back().angular.z = angular_speed;
    return output;
  };

  if (ctx.ref_traj.poses.empty()) {
    return command(0.0);
  }

  const auto sampled_pt = getSampledPathPt(ctx.ref_traj.poses, forward_sampling_distance_);
  const double rx = pose.position.x;
  const double ry = pose.position.y;
  geometry_msgs::msg::Quaternion q;
  q.w = pose.orientation.w;
  q.x = pose.orientation.x;
  q.y = pose.orientation.y;
  q.z = pose.orientation.z;
  const double current_yaw = yawFromQuat(q);
  const double target_yaw = normalizeAngle(std::atan2(sampled_pt.y - ry, sampled_pt.x - rx));
  const double angular_distance = normalizeAngle(target_yaw - current_yaw);
  const double arc = std::abs(angular_distance);
  if (arc < angular_dist_threshold_) {
    return std::nullopt;
  }

  const double sign = angular_distance > 0.0 ? 1.0 : -1.0;
  double offset = 0.0;
  while (true) {
    const bool at_target = offset >= arc;
    const double sim_yaw = at_target ? target_yaw : normalizeAngle(current_yaw + sign * offset);
    if (world_view.isCollision(rx, ry, sim_yaw)) {
      static rclcpp::Clock clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("rotate_shim"), clock, 1000,
                           "Rotation blocked at yaw %.3f, waiting for clearance", sim_yaw);
      return command(0.0);
    }
    if (at_target) {
      return command(sign * angular_speed_);
    }
    const double next_offset = std::min(arc, offset + collision_check_step_rad_);
    offset = next_offset > offset ? next_offset : arc;
  }
}

geometry_msgs::msg::Point RotateShim::getSampledPathPt(
    const std::vector<geometry_msgs::msg::Pose>& ref_poses,
    double sampling_distance)
{
  if (ref_poses.size() < 2) {
    // 路径过短，直接返回唯一点的位置
    return ref_poses.front().position;
  }

  const auto& start = ref_poses.front().position;

  // 按路径顺序检查各点到起点的平面直线距离。
  for (size_t i = 1; i < ref_poses.size(); ++i) {
    const double dx = ref_poses[i].position.x - start.x;
    const double dy = ref_poses[i].position.y - start.y;
    if (std::hypot(dx, dy) >= sampling_distance) {
      return ref_poses[i].position;
    }
  }

  // 无点达到采样距离时返回路径终点。
  return ref_poses.back().position;
}

double RotateShim::yawFromQuat(const geometry_msgs::msg::Quaternion& q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double RotateShim::normalizeAngle(double angle)
{
  while (angle >  M_PI) { angle -= 2.0 * M_PI; }
  while (angle < -M_PI) { angle += 2.0 * M_PI; }
  return angle;
}

}  // namespace finenav

FINENAV_REGISTER_PLANNER(finenav::RotateShim, finenav_rotate_shim)
