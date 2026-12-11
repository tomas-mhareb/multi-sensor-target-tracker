#pragma once

#include <Eigen/Dense>

#include <string>
#include <vector>

/// The common sensor measurement record, as carried by the frozen schema of ADR-005.
///
/// Every sensor produces this same structure whatever it physically measures: a radar
/// contributes range and bearing, and from V0.9 a camera contributes a single bearing.
/// The engine does not branch on sensor hardware -- it reads @c sensor_type and
/// @c frame and applies the matching measurement model, which is what makes adding a
/// sensor a matter of adding a model rather than a pipeline stage (ADR-001).
///
/// Ground truth is deliberately absent. Which target produced a measurement is written
/// to a separate file the engine never reads, so a tracker cannot see the association
/// key even by accident. See docs/conventions.md section 6.2.
namespace mstt::io {

struct Measurement {
    /// Unique and monotonically increasing within a run. Joins to the evaluation key.
    long long meas_id = 0;
    /// Simulation time the measurement was taken, seconds.
    double t_s = 0.0;
    /// Which sensor instance produced it, e.g. "radar_0".
    std::string sensor_id;
    /// Selects the measurement model the engine applies, e.g. "radar".
    std::string sensor_type;
    /// Coordinate frame of @c values: "polar" for radar, "image" for camera.
    std::string frame;
    /// Names of the measured quantities, in covariance row order.
    std::vector<std::string> value_names;
    /// The measured quantities, ordered to match @c covariance.
    std::vector<double> values;
    /// The sensor's R, square, in the units of @c values.
    Eigen::MatrixXd covariance;

    [[nodiscard]] std::size_t dimension() const noexcept { return values.size(); }
};

} // namespace mstt::io
