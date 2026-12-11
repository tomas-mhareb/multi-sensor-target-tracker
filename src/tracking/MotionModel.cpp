#include "mstt/tracking/MotionModel.hpp"

#include <stdexcept>
#include <string>

namespace mstt::tracking {

core::StateMatrix constant_velocity_transition(const double dt_s) {
    if (dt_s <= 0.0) {
        throw std::invalid_argument("dt_s must be strictly positive, got " + std::to_string(dt_s));
    }

    core::StateMatrix transition = core::StateMatrix::Identity();
    transition(core::kIdxX, core::kIdxVx) = dt_s;
    transition(core::kIdxY, core::kIdxVy) = dt_s;
    return transition;
}

core::StateMatrix process_noise_cv(const double dt_s, const double intensity_mps3) {
    if (dt_s <= 0.0) {
        throw std::invalid_argument("dt_s must be strictly positive, got " + std::to_string(dt_s));
    }
    if (intensity_mps3 < 0.0) {
        throw std::invalid_argument("intensity_mps3 must be non-negative, got " +
                                    std::to_string(intensity_mps3));
    }

    // Written as three named quantities rather than inline, so the structure of the
    // matrix below is readable and the two axes visibly share the same block.
    const double position_var = intensity_mps3 * dt_s * dt_s * dt_s / 3.0;
    const double cross_var = intensity_mps3 * dt_s * dt_s / 2.0;
    const double velocity_var = intensity_mps3 * dt_s;

    core::StateMatrix noise = core::StateMatrix::Zero();
    noise(core::kIdxX, core::kIdxX) = position_var;
    noise(core::kIdxY, core::kIdxY) = position_var;
    noise(core::kIdxVx, core::kIdxVx) = velocity_var;
    noise(core::kIdxVy, core::kIdxVy) = velocity_var;
    noise(core::kIdxX, core::kIdxVx) = cross_var;
    noise(core::kIdxVx, core::kIdxX) = cross_var;
    noise(core::kIdxY, core::kIdxVy) = cross_var;
    noise(core::kIdxVy, core::kIdxY) = cross_var;
    return noise;
}

} // namespace mstt::tracking
