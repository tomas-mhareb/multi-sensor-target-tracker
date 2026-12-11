#include "mstt/sensors/RadarMeasurementModel.hpp"

#include <cmath>

namespace mstt::sensors {

Eigen::Matrix2d polar_to_cartesian_jacobian(const double range_m,
                                            const double bearing_rad) noexcept {
    const double cos_b = std::cos(bearing_rad);
    const double sin_b = std::sin(bearing_rad);

    Eigen::Matrix2d jacobian;
    jacobian << cos_b, -range_m * sin_b, //
        sin_b, range_m * cos_b;
    return jacobian;
}

ConvertedMeasurement convert_radar_measurement(const core::PolarPoint measurement,
                                               const Eigen::Matrix2d& polar_covariance,
                                               const core::CartesianPoint sensor_position) {
    // Shares core::to_cartesian with the geometry module rather than recomputing the
    // trigonometry, so the range check and the sign convention are enforced in exactly
    // one place and are covered by the geometry golden vectors.
    const core::CartesianPoint offset = core::to_cartesian(measurement);

    ConvertedMeasurement converted;
    converted.position_m << sensor_position.x_m + offset.x_m, sensor_position.y_m + offset.y_m;

    const Eigen::Matrix2d jacobian =
        polar_to_cartesian_jacobian(measurement.range_m, measurement.bearing_rad);
    const Eigen::Matrix2d rotated = jacobian * polar_covariance * jacobian.transpose();

    // Symmetric by construction up to rounding; made exactly so, because the
    // eigendecomposition used for covariance ellipses and for V0.5 gating requires it.
    converted.covariance = 0.5 * (rotated + rotated.transpose());
    return converted;
}

Eigen::Matrix<double, 2, core::kStateDim> position_measurement_matrix() noexcept {
    Eigen::Matrix<double, 2, core::kStateDim> matrix =
        Eigen::Matrix<double, 2, core::kStateDim>::Zero();
    matrix(0, core::kIdxX) = 1.0;
    matrix(1, core::kIdxY) = 1.0;
    return matrix;
}

} // namespace mstt::sensors
