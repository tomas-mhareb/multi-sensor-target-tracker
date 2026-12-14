#pragma once

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"

#include <Eigen/Dense>

namespace mstt::sensors {

/// One row of a measurement Jacobian: the slope of a scalar measurement with respect
/// to each state element.
using MeasurementRow = Eigen::Matrix<double, 1, core::kStateDim>;

/// Closest a predicted target may be to a sensor for a bearing to be modelled.
/// Bearing is undefined at zero range and its Jacobian grows as 1 / r.
inline constexpr double kMinBearingRangeM = 1e-6;

/// The bearing a sensor would measure to a state, and its Jacobian (V0.9).
///
/// h(x) = atan2(y - s_y, x - s_x); H = [-dy / r^2, dx / r^2, 0, 0]. H is
/// perpendicular to the line of sight with size 1 / r: a bearing corrects position
/// across the line of sight and never along it. Mirrors
/// python/mstt/tracking/bearing_model.py, pinned by tests/data/golden/camera_model.csv.
struct BearingPrediction {
    /// False when the state is within kMinBearingRangeM of the sensor.
    bool defined = false;
    double bearing_rad = 0.0;
    MeasurementRow jacobian = MeasurementRow::Zero();
};

[[nodiscard]] BearingPrediction predict_bearing(const core::StateVector& state,
                                                core::CartesianPoint sensor_position) noexcept;

/// Where a camera is, where it points, and its horizontal intrinsics.
///
/// Measurements stay in pixels as the sensor produced them, and the tracker models
/// them here (ADR-022). Validated on construction, so a camera that exists is one
/// the model can use.
class PinholeCamera {
public:
    /// @throws std::invalid_argument for a non-positive focal length or image width,
    ///         a principal point outside the image, or a non-finite value.
    PinholeCamera(core::CartesianPoint position, double boresight_rad, double focal_length_px,
                  double principal_point_px, double image_width_px);

    [[nodiscard]] core::CartesianPoint position() const noexcept { return position_; }

    /// psi: the direction the optical axis points, counter-clockwise from East.
    [[nodiscard]] double boresight_rad() const noexcept { return boresight_rad_; }

    /// f_x, the focal length in pixels.
    [[nodiscard]] double focal_length_px() const noexcept { return focal_length_px_; }

    /// c_x, the column the optical axis passes through.
    [[nodiscard]] double principal_point_px() const noexcept { return principal_point_px_; }

    [[nodiscard]] double image_width_px() const noexcept { return image_width_px_; }

private:
    core::CartesianPoint position_;
    double boresight_rad_;
    double focal_length_px_;
    double principal_point_px_;
    double image_width_px_;
};

/// Whether a camera could image a state, and if not, why.
///
/// Returned rather than thrown. The tracker asks it for every track on every camera
/// frame, so "this camera cannot see that track" is an ordinary answer, not an error.
enum class Visibility {
    Visible,
    /// Within kMinBearingRangeM of the camera: no bearing, so no column.
    OnSensor,
    /// cos(alpha) <= 0. tan would return a column mirrored through the centre.
    Behind,
    /// In front, but off the side of the image. Modelling it would be worse than
    /// useless: toward 90 degrees off the boresight the NIS of any detection tends to
    /// zero, so the track would gate against detections it cannot have produced.
    OutsideImage,
};

/// The image column at which a camera would see a state, and its Jacobian.
///
///     alpha = wrap(theta - psi)          positive to the camera's left
///     u     = c_x - f_x tan(alpha)
///     H_u   = -f_x / cos^2(alpha) * H_theta
///
/// column_px and jacobian are meaningful only when visibility is Visible.
/// Mirrors python/mstt/tracking/camera_model.py.
struct ColumnPrediction {
    Visibility visibility = Visibility::OnSensor;
    double column_px = 0.0;
    MeasurementRow jacobian = MeasurementRow::Zero();
};

[[nodiscard]] ColumnPrediction predict_column(const core::StateVector& state,
                                              const PinholeCamera& camera) noexcept;

} // namespace mstt::sensors
