#include "mstt/tracking/CameraUpdate.hpp"

#include <stdexcept>
#include <string>

namespace mstt::tracking {

UpdateReport<1> update_with_column(KalmanFilter& filter, const double measured_column_px,
                                   const double column_variance_px2,
                                   const sensors::PinholeCamera& camera) {
    if (!(column_variance_px2 > 0.0)) {
        throw std::invalid_argument("column_variance_px2 must be positive, got " +
                                    std::to_string(column_variance_px2));
    }
    const sensors::ColumnPrediction prediction = sensors::predict_column(filter.state(), camera);
    if (prediction.visibility != sensors::Visibility::Visible) {
        throw std::invalid_argument(
            "update_with_column called for a state the camera cannot image");
    }
    const Eigen::Matrix<double, 1, 1> innovation(measured_column_px - prediction.column_px);
    const Eigen::Matrix<double, 1, 1> variance(column_variance_px2);
    return filter.update_with_innovation<1>(innovation, prediction.jacobian, variance);
}

} // namespace mstt::tracking
