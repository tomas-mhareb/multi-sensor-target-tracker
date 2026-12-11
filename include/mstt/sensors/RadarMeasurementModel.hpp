#pragma once

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"

#include <Eigen/Dense>

/// Converted-measurement model for a radar (ADR-004).
///
/// A radar measures range and bearing; the filter's state is Cartesian. That
/// relationship is nonlinear, and at V0.3 it is handled by converting each
/// measurement to Cartesian *before* the filter sees it, which leaves the filter
/// linear with the trivial measurement matrix H = [[1,0,0,0],[0,1,0,0]].
///
/// Converting the value is the easy half. The hard half is converting the
/// uncertainty, and skipping it is the single most common error in this part of a
/// tracker -- it does not crash, it leaves the filter confident about the wrong
/// direction.
///
/// This is the C++ counterpart of python/mstt/tracking/radar_model.py.
namespace mstt::sensors {

/// A radar measurement expressed in the world Cartesian frame.
struct ConvertedMeasurement {
    /// Position in the world frame, metres East and North of the site datum.
    Eigen::Vector2d position_m = Eigen::Vector2d::Zero();
    /// The measurement covariance rotated into world axes, m^2.
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
};

/// Jacobian of the polar-to-Cartesian conversion, evaluated at one measurement.
///
///     J = [[cos(theta), -r sin(theta)],
///          [sin(theta),  r cos(theta)]]
///
/// Rows are (x, y) and columns are (r, theta): the partial derivatives of
/// x = r cos(theta) and y = r sin(theta).
///
/// Evaluated at the *measured* range and bearing, because the true ones are unknown.
/// That approximation is what makes this a converted measurement rather than an exact
/// transformation, and it is the source of the small bias ADR-004 accepts at V0.3.
///
/// The second column scales with @p range_m, which is the whole asymmetry of a radar:
/// an angular error of fixed size subtends an arc that grows with distance. At zero
/// range the column vanishes and the bearing carries no positional information at
/// all -- correctly so, since bearing is undefined there.
[[nodiscard]] Eigen::Matrix2d polar_to_cartesian_jacobian(double range_m,
                                                          double bearing_rad) noexcept;

/// Convert a polar radar measurement, with its covariance, into the world frame.
///
/// The covariance is transformed by sandwiching it with the Jacobian, the same
/// operation P = F P F' performs in the predict step:
///
///     R_xy = J R_rtheta J'
///
/// The result is the radar's wedge-shaped uncertainty region expressed in world axes.
/// Its eigenvalues are exactly the range variance sigma_r^2 and the cross-range
/// variance (r * sigma_theta)^2, and its eigenvectors point along and across the line
/// of sight. For a target 447 m away on a 153 degree bearing with 2 m range noise and
/// 1 degree bearing noise the x and y errors are correlated by 0.825; treating R as
/// diagonal in x and y would discard that and leave the filter trusting the wrong
/// direction.
///
/// @param measurement Measured range and bearing, relative to the sensor.
/// @param polar_covariance The sensor's R in polar units, ordered (range, bearing).
///        Rows must follow that order; the matrix is near-diagonal, so a swap
///        produces something that is still a valid covariance and simply asserts
///        2 rad^2 of bearing noise.
/// @param sensor_position The sensor's location in the world frame. Required rather
///        than assumed to be the origin: a model that assumed otherwise would be
///        correct for one sensor and silently wrong for every other (ADR-001, and
///        docs/conventions.md section 1).
/// @throws std::invalid_argument if the measured range is negative, via
///         core::to_cartesian. A negative range would place the target in exactly the
///         opposite direction -- a mirrored track rather than a visible failure.
[[nodiscard]] ConvertedMeasurement
convert_radar_measurement(core::PolarPoint measurement, const Eigen::Matrix2d& polar_covariance,
                          core::CartesianPoint sensor_position);

/// H for a Cartesian position measurement: selects x and y, ignores velocity.
///
/// The zeros in the velocity columns are the statement that this sensor cannot
/// measure velocity at all. The filter estimates it anyway, through the
/// position/velocity correlations that accumulate in P.
[[nodiscard]] Eigen::Matrix<double, 2, core::kStateDim> position_measurement_matrix() noexcept;

} // namespace mstt::sensors
