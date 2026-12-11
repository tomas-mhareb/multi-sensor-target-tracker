#include "mstt/tracking/KalmanFilter.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace mstt::tracking {

std::pair<double, double> chi_squared_two_dof_interval(const double confidence) {
    if (!(confidence > 0.0) || !(confidence < 1.0)) {
        throw std::invalid_argument("confidence must lie in (0, 1), got " +
                                    std::to_string(confidence));
    }
    const double tail = (1.0 - confidence) / 2.0;
    return {-2.0 * std::log(1.0 - tail), -2.0 * std::log(tail)};
}

core::StateMatrix initial_covariance(const Eigen::Matrix2d& position_covariance,
                                     const double velocity_sigma_mps) {
    if (velocity_sigma_mps <= 0.0) {
        throw std::invalid_argument("velocity_sigma_mps must be strictly positive, got " +
                                    std::to_string(velocity_sigma_mps));
    }

    core::StateMatrix covariance = core::StateMatrix::Zero();
    covariance.topLeftCorner<2, 2>() = position_covariance;
    covariance(core::kIdxVx, core::kIdxVx) = velocity_sigma_mps * velocity_sigma_mps;
    covariance(core::kIdxVy, core::kIdxVy) = velocity_sigma_mps * velocity_sigma_mps;
    return covariance;
}

KalmanFilter::KalmanFilter(core::StateVector state, core::StateMatrix covariance,
                           const double process_noise_intensity_mps3)
    : state_(std::move(state)), covariance_(std::move(covariance)),
      process_noise_intensity_mps3_(process_noise_intensity_mps3) {
    if (process_noise_intensity_mps3 < 0.0) {
        throw std::invalid_argument("process_noise_intensity_mps3 must be non-negative, got " +
                                    std::to_string(process_noise_intensity_mps3));
    }
}

void KalmanFilter::predict(const double dt_s) {
    const core::StateMatrix transition = constant_velocity_transition(dt_s);
    const core::StateMatrix noise = process_noise_cv(dt_s, process_noise_intensity_mps3_);

    state_ = transition * state_;
    covariance_ = transition * covariance_ * transition.transpose() + noise;
    symmetrize();
}

void KalmanFilter::symmetrize() {
    covariance_ = 0.5 * (covariance_ + covariance_.transpose().eval());
}

} // namespace mstt::tracking
