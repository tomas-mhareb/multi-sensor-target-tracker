// The C++ half of ADR-008 for the camera (V0.9): the engine's bearing model, pinhole
// column model and extended update reproduce the Python reference's golden files.
//
//   camera_model.csv  point by point, including which refusal applies to each state
//   fusion.csv        a radar-started track updated by radar and camera, interleaved
//
// python/tests/test_camera_golden_vectors.py checks the reference against the same
// files, so together: C++ == golden == Python.

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/sensors/CameraMeasurementModel.hpp"
#include "mstt/sensors/RadarMeasurementModel.hpp"
#include "mstt/tracking/CameraUpdate.hpp"
#include "mstt/tracking/KalmanFilter.hpp"

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "support/CsvTable.hpp"

namespace {

using mstt::core::CartesianPoint;
using mstt::core::kStateDim;
using mstt::core::PolarPoint;
using mstt::core::StateMatrix;
using mstt::core::StateVector;
using mstt::sensors::ColumnPrediction;
using mstt::sensors::PinholeCamera;
using mstt::sensors::predict_bearing;
using mstt::sensors::predict_column;
using mstt::sensors::Visibility;
using mstt::test::CsvTable;
using mstt::tracking::KalmanFilter;
using Row = std::map<std::string, std::string>;

constexpr double kPi = 3.14159265358979323846;
/// Equal to TOLERANCE in python/tests/test_camera_golden_vectors.py.
constexpr double kCrossLanguageTolerance = 1e-12;

std::string golden_path(const std::string& name) {
    return std::string(MSTT_TEST_DATA_DIR) + "/golden/" + name;
}

/// pytest.approx(expected, rel=tol, abs=tol), so both sides apply the same test.
::testing::AssertionResult agrees(const double actual, const double expected) {
    const double allowed =
        std::max(kCrossLanguageTolerance * std::abs(expected), kCrossLanguageTolerance);
    if (std::abs(actual - expected) <= allowed) {
        return ::testing::AssertionSuccess();
    }
    return ::testing::AssertionFailure() << actual << " differs from the reference " << expected
                                         << " by " << std::abs(actual - expected);
}

PinholeCamera camera_from(const Row& row) {
    return PinholeCamera(
        CartesianPoint{CsvTable::number(row, "sensor_x_m"), CsvTable::number(row, "sensor_y_m")},
        CsvTable::number(row, "boresight_rad"), CsvTable::number(row, "focal_length_px"),
        CsvTable::number(row, "principal_point_px"), CsvTable::number(row, "image_width_px"));
}

StateVector state_from(const Row& row) {
    StateVector state;
    state << CsvTable::number(row, "x_m"), CsvTable::number(row, "y_m"),
        CsvTable::number(row, "vx_mps"), CsvTable::number(row, "vy_mps");
    return state;
}

Visibility expected_visibility(const std::string& outcome) {
    if (outcome == "ok") {
        return Visibility::Visible;
    }
    if (outcome == "behind") {
        return Visibility::Behind;
    }
    if (outcome == "outside") {
        return Visibility::OutsideImage;
    }
    return Visibility::OnSensor;
}

// --- Point cases ----------------------------------------------------------------------

TEST(CameraGoldenVectors, ThePointFileCoversEveryOutcome) {
    const CsvTable table(golden_path("camera_model.csv"));
    std::map<std::string, int> outcomes;
    for (const auto& row : table.rows()) {
        ++outcomes[CsvTable::text(row, "outcome")];
    }
    EXPECT_GE(outcomes["ok"], 20);
    EXPECT_GE(outcomes["behind"], 4);
    EXPECT_GE(outcomes["outside"], 4);
    EXPECT_GE(outcomes["on_sensor"], 4);
}

TEST(CameraGoldenVectors, EveryVisibilityVerdictMatchesThePythonReference) {
    // A port that modelled a state the reference refuses, or refused one it models,
    // fails here by name -- before any number is compared.
    const CsvTable table(golden_path("camera_model.csv"));
    for (const auto& row : table.rows()) {
        const ColumnPrediction prediction = predict_column(state_from(row), camera_from(row));
        EXPECT_EQ(prediction.visibility, expected_visibility(CsvTable::text(row, "outcome")))
            << CsvTable::text(row, "case");
    }
}

TEST(CameraGoldenVectors, EveryBearingAndItsJacobianMatchThePythonReference) {
    const CsvTable table(golden_path("camera_model.csv"));
    for (const auto& row : table.rows()) {
        const std::string name = CsvTable::text(row, "case");
        const auto bearing = predict_bearing(state_from(row), camera_from(row).position());
        if (CsvTable::text(row, "outcome") == "on_sensor") {
            EXPECT_FALSE(bearing.defined) << name;
            continue;
        }
        ASSERT_TRUE(bearing.defined) << name;
        EXPECT_TRUE(agrees(bearing.bearing_rad, CsvTable::number(row, "bearing_rad"))) << name;
        EXPECT_TRUE(agrees(bearing.jacobian(0), CsvTable::number(row, "bearing_h0"))) << name;
        EXPECT_TRUE(agrees(bearing.jacobian(1), CsvTable::number(row, "bearing_h1"))) << name;
        EXPECT_EQ(bearing.jacobian(2), 0.0) << name;
        EXPECT_EQ(bearing.jacobian(3), 0.0) << name;
    }
}

TEST(CameraGoldenVectors, EveryColumnAndItsJacobianMatchThePythonReference) {
    const CsvTable table(golden_path("camera_model.csv"));
    int compared = 0;
    for (const auto& row : table.rows()) {
        if (CsvTable::text(row, "outcome") != "ok") {
            continue;
        }
        const std::string name = CsvTable::text(row, "case");
        const ColumnPrediction prediction = predict_column(state_from(row), camera_from(row));
        ASSERT_EQ(prediction.visibility, Visibility::Visible) << name;
        EXPECT_TRUE(agrees(prediction.column_px, CsvTable::number(row, "column_px"))) << name;
        EXPECT_TRUE(agrees(prediction.jacobian(0), CsvTable::number(row, "column_h0"))) << name;
        EXPECT_TRUE(agrees(prediction.jacobian(1), CsvTable::number(row, "column_h1"))) << name;
        EXPECT_EQ(prediction.jacobian(2), 0.0) << name;
        EXPECT_EQ(prediction.jacobian(3), 0.0) << name;
        ++compared;
    }
    EXPECT_GE(compared, 20);
}

// --- The fused sequence ---------------------------------------------------------------

struct FusionConfig {
    CartesianPoint radar_position{0.0, 0.0};
    Eigen::Matrix2d polar_covariance = Eigen::Matrix2d::Zero();
    std::optional<PinholeCamera> camera;
    double column_variance_px2 = 0.0;
    double process_noise_intensity_mps3 = 0.0;
    double initial_velocity_sigma_mps = 0.0;
};

FusionConfig load_fusion_config() {
    const CsvTable table(golden_path("fusion_config.csv"));
    std::map<std::string, double> values;
    for (const auto& row : table.rows()) {
        values[CsvTable::text(row, "key")] = CsvTable::number(row, "value");
    }
    FusionConfig config;
    config.radar_position = CartesianPoint{values.at("radar_x_m"), values.at("radar_y_m")};
    const double range_sigma_m = values.at("range_noise_m");
    const double bearing_sigma_rad = values.at("bearing_noise_deg") * kPi / 180.0;
    config.polar_covariance(0, 0) = range_sigma_m * range_sigma_m;
    config.polar_covariance(1, 1) = bearing_sigma_rad * bearing_sigma_rad;
    config.camera.emplace(CartesianPoint{values.at("camera_x_m"), values.at("camera_y_m")},
                          values.at("boresight_rad"), values.at("focal_length_px"),
                          values.at("principal_point_px"), values.at("image_width_px"));
    const double column_sigma_px = values.at("column_noise_px");
    config.column_variance_px2 = column_sigma_px * column_sigma_px;
    config.process_noise_intensity_mps3 = values.at("process_noise_intensity_mps3");
    config.initial_velocity_sigma_mps = values.at("initial_velocity_sigma_mps");
    return config;
}

struct FusedStep {
    Row row;
    StateVector state = StateVector::Zero();
    StateMatrix covariance = StateMatrix::Zero();
    double nis = 0.0;
};

std::vector<FusedStep> replay_fusion() {
    const FusionConfig config = load_fusion_config();
    const CsvTable table(golden_path("fusion.csv"));
    const auto measurement_matrix = mstt::sensors::position_measurement_matrix();

    std::vector<FusedStep> steps;
    std::optional<KalmanFilter> kalman;
    for (const auto& row : table.rows()) {
        const std::string kind = CsvTable::text(row, "kind");
        FusedStep step;
        step.row = row;
        if (kind == "init" || kind == "radar") {
            const auto converted = mstt::sensors::convert_radar_measurement(
                PolarPoint{CsvTable::number(row, "range_m"), CsvTable::number(row, "bearing_rad")},
                config.polar_covariance, config.radar_position);
            if (kind == "init") {
                StateVector state;
                state << converted.position_m(0), converted.position_m(1), 0.0, 0.0;
                kalman.emplace(state,
                               mstt::tracking::initial_covariance(
                                   converted.covariance, config.initial_velocity_sigma_mps),
                               config.process_noise_intensity_mps3);
            } else {
                kalman->predict(CsvTable::number(row, "dt_s"));
                step.nis =
                    kalman
                        ->update<2>(converted.position_m, measurement_matrix, converted.covariance)
                        .nis;
            }
        } else {
            kalman->predict(CsvTable::number(row, "dt_s"));
            step.nis =
                mstt::tracking::update_with_column(*kalman, CsvTable::number(row, "column_px"),
                                                   config.column_variance_px2, *config.camera)
                    .nis;
        }
        step.state = kalman->state();
        step.covariance = kalman->covariance();
        steps.push_back(std::move(step));
    }
    return steps;
}

TEST(CameraGoldenVectors, TheFusedSequenceInterleavesBothSensors) {
    const CsvTable table(golden_path("fusion.csv"));
    int radar = 0;
    int camera = 0;
    for (const auto& row : table.rows()) {
        const std::string kind = CsvTable::text(row, "kind");
        radar += kind == "radar" ? 1 : 0;
        camera += kind == "camera" ? 1 : 0;
    }
    EXPECT_EQ(CsvTable::text(table.rows().front(), "kind"), "init");
    EXPECT_GE(radar, 50);
    EXPECT_GE(camera, 50);
}

TEST(CameraGoldenVectors, EveryFusedStepMatchesThePythonReference) {
    for (const FusedStep& step : replay_fusion()) {
        const std::string t_s = CsvTable::text(step.row, "t_s");
        EXPECT_TRUE(agrees(step.state(0), CsvTable::number(step.row, "x_m"))) << t_s;
        EXPECT_TRUE(agrees(step.state(1), CsvTable::number(step.row, "y_m"))) << t_s;
        EXPECT_TRUE(agrees(step.state(2), CsvTable::number(step.row, "vx_mps"))) << t_s;
        EXPECT_TRUE(agrees(step.state(3), CsvTable::number(step.row, "vy_mps"))) << t_s;
        for (int i = 0; i < kStateDim; ++i) {
            for (int j = i; j < kStateDim; ++j) {
                const std::string column = "p" + std::to_string(i) + std::to_string(j);
                EXPECT_TRUE(agrees(step.covariance(i, j), CsvTable::number(step.row, column)))
                    << t_s << " " << column;
            }
        }
        EXPECT_TRUE(agrees(step.nis, CsvTable::number(step.row, "nis"))) << t_s;
    }
}

} // namespace
