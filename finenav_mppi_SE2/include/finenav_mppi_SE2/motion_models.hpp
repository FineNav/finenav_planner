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
 * Modifications: Migrated motion models to Eigen and added acceleration-aware DiffDrive, Omni, and Ackermann
 *   constraints.
 */

#ifndef NAV2_MPPI_CONTROLLER__MOTION_MODELS_HPP_
#define NAV2_MPPI_CONTROLLER__MOTION_MODELS_HPP_

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <string>

#include "finenav_mppi_SE2/models/constraints.hpp"
#include "finenav_mppi_SE2/models/control_sequence.hpp"
#include "finenav_mppi_SE2/models/state.hpp"


namespace mppi {

/**
 * @class mppi::MotionModel
 * @brief Abstract motion model for modeling a vehicle
 */
class MotionModel {
  public:
    MotionModel() = default;

    virtual ~MotionModel() = default;

    void setConstraints(const models::ControlConstraints& constraints, float model_dt) {
        constraints_ = constraints;
        model_dt_ = model_dt;
        constraints_configured_ = true;
    }

    /**
     * @brief Check whether raw velocity feedback is non-finite or exceeds configured tolerances.
     * @param vx Measured longitudinal velocity (m/s).
     * @param vy Measured lateral velocity (m/s), checked only for holonomic models.
     * @param wz Measured angular velocity (rad/s).
     * @return True if the controller should issue an emergency zero-velocity stop.
     */
    bool shouldStopForVelocityLimits(float vx, float vy, float wz) {
        return exceedsVelocityTolerance(vx, constraints_.vx_min, constraints_.vx_max,
                                        constraints_.vx_feedback_tolerance) ||
               (isHolonomic() && exceedsVelocityTolerance(vy, -constraints_.vy, constraints_.vy,
                                                          constraints_.vy_feedback_tolerance)) ||
               exceedsVelocityTolerance(wz, -constraints_.wz, constraints_.wz,
                                        constraints_.wz_feedback_tolerance);
    }

    /**
     * @brief Clamp validated velocity feedback to legal speed limits for acceleration projection.
     * @param vx Longitudinal velocity anchor to clamp in place (m/s).
     * @param vy Lateral velocity anchor to clamp in place (m/s); zeroed for nonholonomic models.
     * @param wz Angular velocity anchor to clamp in place (rad/s).
     */
    void clampFeedbackVelocity(float& vx, float& vy, float& wz) {
        if (!constraints_configured_) {
            if (!isHolonomic()) {
                vy = 0.0F;
            }
            return;
        }
        vx = std::clamp(vx, constraints_.vx_min, constraints_.vx_max);
        vy = isHolonomic() ? std::clamp(vy, -constraints_.vy, constraints_.vy) : 0.0F;
        wz = std::clamp(wz, -constraints_.wz, constraints_.wz);
    }

    /**
     * @brief Check whether a float value is finite without relying on -ffast-math semantics.
     * @param value IEEE-754 single-precision value to inspect.
     * @return True if value is neither NaN nor infinity.
     */
    static bool isFiniteFloat(float value) {
        // Inspect the IEEE-754 exponent because -ffast-math assumes finite values.
        const auto bits = std::bit_cast<std::uint32_t>(value);
        return (bits & 0x7F800000U) != 0x7F800000U;
    }

    /**
   * @brief With input velocities, find the vehicle's output velocities
   * @param state Contains control velocities to use to populate vehicle velocities
   */
    virtual void predict(models::State& state) {
        if (state.vx.cols() == 0) {
            return;
        }

        if (!constraints_configured_) {
            state.vx = state.cvx;
            state.wz = state.cwz;
            if (isHolonomic()) {
                state.vy = state.cvy;
            } else {
                state.vy.setZero();
            }
            return;
        }

        // state.v(:, 0) contains feedback only as the projection anchor. Every
        // output column represents the interval driven by the control at t.
        for (Eigen::Index row = 0; row < state.vx.rows(); ++row) {
            float previous_vx = state.vx(row, 0);
            float previous_vy = state.vy(row, 0);
            float previous_wz = state.wz(row, 0);

            for (Eigen::Index t = 0; t < state.vx.cols(); ++t) {
                const Eigen::Index control_index = t;
                const float vx =
                    projectVelocity(state.cvx(row, control_index), previous_vx, constraints_.vx_min,
                                    constraints_.vx_max, constraints_.ax_min, constraints_.ax_max, model_dt_);
                const float vy = isHolonomic() ? projectVelocity(state.cvy(row, control_index), previous_vy,
                                                                 -constraints_.vy, constraints_.vy, constraints_.ay_min,
                                                                 constraints_.ay_max, model_dt_)
                                               : 0.0F;
                const float wz = projectAngularVelocity(state.cwz(row, control_index), previous_wz, vx, model_dt_);

                state.vx(row, t) = vx;
                state.vy(row, t) = vy;
                state.wz(row, t) = wz;
                previous_vx = vx;
                previous_vy = vy;
                previous_wz = wz;
            }
        }
    }

    static float projectVelocity(float requested, float previous, float velocity_min, float velocity_max,
                                 float acceleration_min, float acceleration_max, float dt) {
        const bool reverse = std::abs(previous) > 1e-6F ? previous < 0.0F : requested < 0.0F;
        const float acceleration_lower = reverse ? -acceleration_max : acceleration_min;
        const float acceleration_upper = reverse ? -acceleration_min : acceleration_max;
        const float reachable_lower = previous + acceleration_lower * dt;
        const float reachable_upper = previous + acceleration_upper * dt;
        const float lower = std::max(velocity_min, reachable_lower);
        const float upper = std::min(velocity_max, reachable_upper);

        // No velocity satisfies both the feedback reachability and speed limits.
        if (lower > upper) {
            return 0.0F;
        }

        return std::clamp(requested, lower, upper);
    }

    virtual float projectAngularVelocity(float requested, float previous, float, float dt) const {
        const float reachable_lower = previous - constraints_.az_max * dt;
        const float reachable_upper = previous + constraints_.az_max * dt;
        const float lower = std::max(-constraints_.wz, reachable_lower);
        const float upper = std::min(constraints_.wz, reachable_upper);
        if (lower > upper) {
            return std::clamp(requested, reachable_lower, reachable_upper);
        }

        return std::clamp(requested, lower, upper);
    }

    /**
   * @brief Whether the motion model is holonomic, using Y axis
   * @return Bool If holonomic
   */
    virtual bool isHolonomic() = 0;

    /**
   * @brief Apply hard vehicle constraints to a control sequence
   * @param control_sequence Control sequence to apply constraints to
   */
    virtual void applyConstraints(models::ControlSequence& /*control_sequence*/) {}

  protected:
    bool exceedsVelocityTolerance(float value, float lower, float upper, float tolerance) const {
        if (!isFiniteFloat(value)) {
            return true;
        }
        const float tol = std::max(0.0F, tolerance);
        return constraints_configured_ && (value < lower - tol || value > upper + tol);
    }

    models::ControlConstraints constraints_{};
    float model_dt_{0.0F};
    bool constraints_configured_{false};
};

/**
 * @class mppi::AckermannMotionModel
 * @brief Ackermann motion model
 */
class AckermannMotionModel : public MotionModel {
  public:
    AckermannMotionModel() { min_turning_r_ = 0.2; }

    /**
   * @brief Whether the motion model is holonomic, using Y axis
   * @return Bool If holonomic
   */
    bool isHolonomic() override { return false; }

    /**
   * @brief Apply hard vehicle constraints to a control sequence
   * @param control_sequence Control sequence to apply constraints to
   */
    void applyConstraints(models::ControlSequence& control_sequence) override {
        auto& vx = control_sequence.vx;
        auto& wz = control_sequence.wz;
        for (Eigen::Index i = 0; i < vx.size(); ++i) {
            const float turning_limit = std::abs(vx(i)) / min_turning_r_;
            if (std::abs(wz(i)) > turning_limit) {
                wz(i) = std::copysign(turning_limit, wz(i));
            }
        }
    }

    float projectAngularVelocity(float requested, float previous, float vx, float dt) const override {
        const float turning_limit = std::abs(vx) / min_turning_r_;
        const float kinematic_lower = -turning_limit;
        const float kinematic_upper = turning_limit;

        const float reachable_lower = previous - constraints_.az_max * dt;
        const float reachable_upper = previous + constraints_.az_max * dt;
        const float lower = std::max(std::max(-constraints_.wz, reachable_lower), kinematic_lower);
        const float upper = std::min(std::min(constraints_.wz, reachable_upper), kinematic_upper);
        if (lower <= upper) {
            return std::clamp(requested, lower, upper);
        }

        // Preserve acceleration reachability if the absolute yaw and acceleration
        // intervals are disjoint because feedback is already out of range.
        const float reachable_kinematic_lower = std::max(reachable_lower, kinematic_lower);
        const float reachable_kinematic_upper = std::min(reachable_upper, kinematic_upper);
        if (reachable_kinematic_lower <= reachable_kinematic_upper) {
            return std::clamp(requested, reachable_kinematic_lower, reachable_kinematic_upper);
        }

        // If the intervals are disjoint, prioritize the turning-radius constraint.
        return std::clamp(previous, kinematic_lower, kinematic_upper);
    }

    /**
   * @brief Get minimum turning radius of ackermann drive
   * @return Minimum turning radius
   */
    float getMinTurningRadius() const { return min_turning_r_; }

  private:
    float min_turning_r_{0};
};

/**
 * @class mppi::DiffDriveMotionModel
 * @brief Differential drive motion model
 */
class DiffDriveMotionModel : public MotionModel {
  public:
    DiffDriveMotionModel() = default;

    /**
   * @brief Whether the motion model is holonomic, using Y axis
   * @return Bool If holonomic
   */
    bool isHolonomic() override { return false; }
};

/**
 * @class mppi::OmniMotionModel
 * @brief Omnidirectional motion model
 */
class OmniMotionModel : public MotionModel {
  public:
    OmniMotionModel() = default;

    /**
   * @brief Whether the motion model is holonomic, using Y axis
   * @return Bool If holonomic
   */
    bool isHolonomic() override { return true; }
};

}  // namespace mppi

#endif  // NAV2_MPPI_CONTROLLER__MOTION_MODELS_HPP_
