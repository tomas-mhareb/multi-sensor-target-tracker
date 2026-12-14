#pragma once

#include "mstt/sensors/CameraMeasurementModel.hpp"
#include "mstt/tracking/KalmanFilter.hpp"

namespace mstt::tracking {

/// One extended Kalman filter update with an image-column measurement (V0.9).
///
/// The innovation z - h(x) and the Jacobian are both evaluated at the predicted
/// state, before the update moves it. No wrap is needed: the innovation is a
/// difference of columns, and tan and cos repeat every 2 pi. The NIS has one degree
/// of freedom. Mirrors update_with_column in python/mstt/tracking/camera_model.py.
///
/// @throws std::invalid_argument if the variance is not positive, or if the camera
///         cannot image the predicted state. The tracker must ask predict_column
///         first; reaching here with an invisible track is a bug, not an outcome. The
///         filter is left untouched.
[[nodiscard]] UpdateReport<1> update_with_column(KalmanFilter& filter, double measured_column_px,
                                                 double column_variance_px2,
                                                 const sensors::PinholeCamera& camera);

} // namespace mstt::tracking
