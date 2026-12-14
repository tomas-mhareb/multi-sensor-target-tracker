#include "mstt/sensors/CameraMeasurementModel.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace mstt::sensors {

BearingPrediction predict_bearing(const core::StateVector& state,
                                  const core::CartesianPoint sensor_position) noexcept {
    const double dx_m = state(core::kIdxX) - sensor_position.x_m;
    const double dy_m = state(core::kIdxY) - sensor_position.y_m;
    const double range_sq_m2 = dx_m * dx_m + dy_m * dy_m;

    BearingPrediction prediction;
    // Written as "not >=" so that a NaN state is refused rather than modelled.
    if (!(std::sqrt(range_sq_m2) >= kMinBearingRangeM)) {
        return prediction;
    }
    prediction.defined = true;
    prediction.bearing_rad = std::atan2(dy_m, dx_m);
    prediction.jacobian(core::kIdxX) = -dy_m / range_sq_m2;
    prediction.jacobian(core::kIdxY) = dx_m / range_sq_m2;
    return prediction;
}

PinholeCamera::PinholeCamera(const core::CartesianPoint position, const double boresight_rad,
                             const double focal_length_px, const double principal_point_px,
                             const double image_width_px)
    : position_(position), boresight_rad_(boresight_rad), focal_length_px_(focal_length_px),
      principal_point_px_(principal_point_px), image_width_px_(image_width_px) {
    if (!std::isfinite(position.x_m) || !std::isfinite(position.y_m)) {
        throw std::invalid_argument("camera position must be finite");
    }
    if (!(focal_length_px > 0.0) || !std::isfinite(focal_length_px)) {
        throw std::invalid_argument("focal_length_px must be positive, got " +
                                    std::to_string(focal_length_px));
    }
    if (!(image_width_px > 0.0) || !std::isfinite(image_width_px)) {
        throw std::invalid_argument("image_width_px must be positive, got " +
                                    std::to_string(image_width_px));
    }
    // Not rewritten by De Morgan, whatever clang-tidy suggests: "p < 0 || p > w" is
    // false for NaN and would accept a NaN principal point. This form refuses it.
    // NOLINTNEXTLINE(readability-simplify-boolean-expr)
    if (!(principal_point_px >= 0.0 && principal_point_px <= image_width_px)) {
        throw std::invalid_argument("principal_point_px " + std::to_string(principal_point_px) +
                                    " lies outside the image [0, " +
                                    std::to_string(image_width_px) + "]");
    }
    if (!std::isfinite(boresight_rad)) {
        throw std::invalid_argument("boresight_rad must be finite");
    }
}

ColumnPrediction predict_column(const core::StateVector& state,
                                const PinholeCamera& camera) noexcept {
    ColumnPrediction prediction;
    const BearingPrediction bearing = predict_bearing(state, camera.position());
    if (!bearing.defined) {
        prediction.visibility = Visibility::OnSensor;
        return prediction;
    }

    const double alpha_rad = core::wrap_angle(bearing.bearing_rad - camera.boresight_rad());
    const double cos_alpha = std::cos(alpha_rad);
    if (!(cos_alpha > 0.0)) {
        prediction.visibility = Visibility::Behind;
        return prediction;
    }

    const double column_px =
        camera.principal_point_px() - camera.focal_length_px() * std::tan(alpha_rad);
    // NaN-safe for the same reason as the constructor's check: a NaN column is refused.
    // NOLINTNEXTLINE(readability-simplify-boolean-expr)
    if (!(column_px >= 0.0 && column_px <= camera.image_width_px())) {
        prediction.visibility = Visibility::OutsideImage;
        return prediction;
    }

    // Same operations in the same order as the Python reference: the scalar rate
    // first, then the bearing row scaled by it.
    const double column_per_rad = -camera.focal_length_px() / (cos_alpha * cos_alpha);
    prediction.visibility = Visibility::Visible;
    prediction.column_px = column_px;
    prediction.jacobian = column_per_rad * bearing.jacobian;
    return prediction;
}

} // namespace mstt::sensors
