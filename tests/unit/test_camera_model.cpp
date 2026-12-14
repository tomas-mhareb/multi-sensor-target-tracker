// Behaviour of the C++ camera model that the golden files do not express: validation
// on construction, the update's refusal of a track the camera cannot see, and the
// extended update reproducing the linear one exactly.

#include "mstt/core/Types.hpp"
#include "mstt/sensors/CameraMeasurementModel.hpp"
#include "mstt/sensors/RadarMeasurementModel.hpp"
#include "mstt/tracking/CameraUpdate.hpp"
#include "mstt/tracking/KalmanFilter.hpp"

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

using mstt::core::CartesianPoint;
using mstt::core::StateMatrix;
using mstt::core::StateVector;
using mstt::sensors::PinholeCamera;
using mstt::sensors::predict_column;
using mstt::sensors::Visibility;
using mstt::tracking::KalmanFilter;
using mstt::tracking::update_with_column;

const PinholeCamera kEastCamera(CartesianPoint{100.0, -50.0}, 0.0, 800.0, 640.0, 1280.0);

StateVector at(const double bearing_rad, const double range_m) {
    StateVector state;
    state << 100.0 + range_m * std::cos(bearing_rad), -50.0 + range_m * std::sin(bearing_rad), 0.0,
        0.0;
    return state;
}

KalmanFilter isotropic(const StateVector& state) {
    StateMatrix covariance = StateMatrix::Zero();
    covariance.diagonal() << 100.0, 100.0, 25.0, 25.0;
    return KalmanFilter(state, covariance, 0.0);
}

TEST(PinholeCamera, RefusesAnImpossibleCamera) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const CartesianPoint origin{0.0, 0.0};
    EXPECT_THROW(PinholeCamera(origin, 0.0, 0.0, 640.0, 1280.0), std::invalid_argument);
    EXPECT_THROW(PinholeCamera(origin, 0.0, -800.0, 640.0, 1280.0), std::invalid_argument);
    EXPECT_THROW(PinholeCamera(origin, 0.0, 800.0, 1300.0, 1280.0), std::invalid_argument);
    EXPECT_THROW(PinholeCamera(origin, 0.0, 800.0, -1.0, 1280.0), std::invalid_argument);
    // Pins the NaN-safe form of the range check against a De Morgan "simplification".
    EXPECT_THROW(PinholeCamera(origin, 0.0, 800.0, nan, 1280.0), std::invalid_argument);
    EXPECT_THROW(PinholeCamera(origin, 0.0, 800.0, 640.0, 0.0), std::invalid_argument);
    EXPECT_THROW(PinholeCamera(origin, 0.0, 800.0, 640.0, inf), std::invalid_argument);
    EXPECT_THROW(PinholeCamera(origin, nan, 800.0, 640.0, 1280.0), std::invalid_argument);
    EXPECT_THROW(PinholeCamera(CartesianPoint{nan, 0.0}, 0.0, 800.0, 640.0, 1280.0),
                 std::invalid_argument);
}

TEST(PinholeCamera, ANanStateIsNeverVisible) {
    StateVector state = at(0.0, 300.0);
    state(0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NE(predict_column(state, kEastCamera).visibility, Visibility::Visible);
}

TEST(CameraUpdate, RefusesATrackTheCameraCannotSeeAndLeavesItUntouched) {
    for (const double bearing_deg : {60.0, 135.0, -100.0}) {
        const StateVector state = at(bearing_deg * 3.14159265358979323846 / 180.0, 300.0);
        KalmanFilter filter = isotropic(state);
        EXPECT_THROW(static_cast<void>(update_with_column(filter, 640.0, 1.0, kEastCamera)),
                     std::invalid_argument)
            << bearing_deg;
        EXPECT_EQ(filter.state(), state) << bearing_deg;
    }
}

TEST(CameraUpdate, RefusesANonPositiveVariance) {
    KalmanFilter filter = isotropic(at(0.0, 300.0));
    EXPECT_THROW(static_cast<void>(update_with_column(filter, 640.0, 0.0, kEastCamera)),
                 std::invalid_argument);
    EXPECT_THROW(static_cast<void>(update_with_column(
                     filter, 640.0, std::numeric_limits<double>::quiet_NaN(), kEastCamera)),
                 std::invalid_argument);
}

TEST(CameraUpdate, ARightwardSurpriseMovesAnEastwardTrackSouthByTheDerivedAmount) {
    // Hand-derived, as in the Python suite: 4 px right of the prediction at 400 m,
    // f_x = 800, unit pixel variance, isotropic 100 m^2 prior.
    const double range_m = 400.0;
    const StateVector state = at(0.0, range_m);
    KalmanFilter filter = isotropic(state);

    const auto report = update_with_column(filter, 644.0, 1.0, kEastCamera);

    const double cross_range_sq = (range_m / 800.0) * (range_m / 800.0);
    const double expected_south_m = (range_m * 4.0 / 800.0) * 100.0 / (100.0 + cross_range_sq);
    EXPECT_NEAR(filter.state()(0) - state(0), 0.0, 1e-12);
    EXPECT_NEAR(filter.state()(1) - state(1), -expected_south_m, 1e-12);
    EXPECT_NEAR(report.innovation(0), 4.0, 1e-12);
}

TEST(KalmanFilter, TheLinearUpdateIsTheSharedUpdateBitForBit) {
    // ADR-004's EKF-against-KF check in its exact form.
    StateVector state;
    state << 250.0, -80.0, 4.0, 1.0;
    StateMatrix covariance;
    covariance << 9.0, 1.5, 2.0, 0.1, 1.5, 7.0, 0.2, 1.8, 2.0, 0.2, 4.0, 0.3, 0.1, 1.8, 0.3, 3.0;
    const Eigen::Vector2d measurement(253.1, -77.4);
    Eigen::Matrix2d noise;
    noise << 4.0, 0.6, 0.6, 2.5;
    const auto matrix = mstt::sensors::position_measurement_matrix();

    KalmanFilter linear(state, covariance, 0.0);
    KalmanFilter shared(state, covariance, 0.0);
    const auto linear_report = linear.update<2>(measurement, matrix, noise);
    const Eigen::Vector2d innovation = measurement - matrix * state;
    const auto shared_report = shared.update_with_innovation<2>(innovation, matrix, noise);

    EXPECT_EQ(linear.state(), shared.state());
    EXPECT_EQ(linear.covariance(), shared.covariance());
    EXPECT_EQ(linear_report.nis, shared_report.nis);
}

} // namespace
