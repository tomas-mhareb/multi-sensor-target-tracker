/// Verify the C++ filter reproduces the Python reference, step for step.
///
/// The other half of the ADR-008 contract. python/tests/test_kalman_golden_vectors.py
/// asserts the reference still produces the committed file; this asserts the engine
/// produces the same thing. Together: golden == Python and C++ == golden, therefore
/// C++ == Python.
///
/// This is the single most valuable test in the C++ suite. A Kalman filter has no
/// closed-form answer to check against -- its output depends on the whole measurement
/// history, on all four matrix products, and on the exact form of the covariance
/// update -- so a transposed index, a dropped Q, or an unrotated R produces output
/// that is smooth, plausible and wrong. Seventy-three sequential updates agreeing to
/// 1e-12 with an independently written implementation is a much stronger statement
/// than any hand-checked value.
///
/// Known limit, worth stating because it would otherwise be assumed away: these
/// vectors cannot distinguish the Joseph form from the short-form covariance update.
/// The two are algebraically identical at the optimal gain, and replacing one with the
/// other leaves every number here unchanged to 1e-12. The reason to prefer the Joseph
/// form is numerical, so it is verified separately by the symmetry and
/// positive-definiteness check over 2000 cycles in test_kalman_filter.cpp.

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/sensors/RadarMeasurementModel.hpp"
#include "mstt/tracking/KalmanFilter.hpp"

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "support/CsvTable.hpp"

namespace {

using mstt::core::CartesianPoint;
using mstt::core::kStateDim;
using mstt::core::PolarPoint;
using mstt::core::StateMatrix;
using mstt::core::StateVector;
using mstt::sensors::convert_radar_measurement;
using mstt::sensors::ConvertedMeasurement;
using mstt::sensors::position_measurement_matrix;
using mstt::test::CsvTable;
using mstt::tracking::initial_covariance;
using mstt::tracking::KalmanFilter;

constexpr double kPi = 3.14159265358979323846;

/// Matches TOLERANCE in python/tests/test_kalman_golden_vectors.py.
///
/// The two must stay equal. Tighter here would reject differences the Python side
/// accepts; looser would let a real divergence through on one side only. The value is
/// roughly ten orders of magnitude above a unit-in-the-last-place difference between
/// C library implementations, and ten orders below any error of substance.
constexpr double kCrossLanguageTolerance = 1e-12;

std::string golden_path(const std::string& name) {
    return std::string(MSTT_TEST_DATA_DIR) + "/golden/" + name;
}

struct GoldenConfig {
    CartesianPoint sensor_position{0.0, 0.0};
    Eigen::Matrix2d polar_covariance = Eigen::Matrix2d::Zero();
    double process_noise_intensity_mps3 = 0.0;
    double initial_velocity_sigma_mps = 0.0;
};

/// The filter and sensor parameters, read as data.
///
/// A file rather than constants duplicated in the Python and C++ test sources, because
/// two copies of a number are two numbers.
GoldenConfig load_config() {
    const CsvTable table(golden_path("kalman_config.csv"));
    std::map<std::string, double> values;
    for (const auto& row : table.rows()) {
        values[CsvTable::text(row, "key")] = CsvTable::number(row, "value");
    }

    GoldenConfig config;
    config.sensor_position = CartesianPoint{values.at("sensor_x_m"), values.at("sensor_y_m")};
    const double range_sigma_m = values.at("range_noise_m");
    const double bearing_sigma_rad = values.at("bearing_noise_deg") * kPi / 180.0;
    config.polar_covariance(0, 0) = range_sigma_m * range_sigma_m;
    config.polar_covariance(1, 1) = bearing_sigma_rad * bearing_sigma_rad;
    config.process_noise_intensity_mps3 = values.at("process_noise_intensity_mps3");
    config.initial_velocity_sigma_mps = values.at("initial_velocity_sigma_mps");
    return config;
}

/// Rebuild the expected 4x4 covariance from the file's upper triangle.
StateMatrix expected_covariance(const std::map<std::string, std::string>& row) {
    StateMatrix covariance = StateMatrix::Zero();
    for (int i = 0; i < kStateDim; ++i) {
        for (int j = i; j < kStateDim; ++j) {
            const double value = CsvTable::number(row, "p" + std::to_string(i) + std::to_string(j));
            covariance(i, j) = value;
            covariance(j, i) = value;
        }
    }
    return covariance;
}

struct ReplayStep {
    std::string kind;
    double t_s = 0.0;
    double dt_s = 0.0;
    StateVector state = StateVector::Zero();
    StateMatrix covariance = StateMatrix::Zero();
    double nis = 0.0;
    std::map<std::string, std::string> row;
};

/// Run the engine's filter over the file's measurement columns.
///
/// The file is replayed, not regenerated: its measurement columns are the input and
/// its state columns are the expected output. Nothing here depends on how the
/// generator produced its input sequence.
std::vector<ReplayStep> replay() {
    const GoldenConfig config = load_config();
    const CsvTable table(golden_path("kalman.csv"));
    const auto measurement_matrix = position_measurement_matrix();

    std::vector<ReplayStep> steps;
    std::optional<KalmanFilter> kalman;
    double previous_t_s = 0.0;

    for (const auto& row : table.rows()) {
        const std::string kind = CsvTable::text(row, "kind");
        const double t_s = CsvTable::number(row, "t_s");
        const ConvertedMeasurement converted = convert_radar_measurement(
            PolarPoint{CsvTable::number(row, "range_m"), CsvTable::number(row, "bearing_rad")},
            config.polar_covariance, config.sensor_position);

        ReplayStep step;
        step.kind = kind;
        step.t_s = t_s;
        step.row = row;

        if (kind == "init") {
            StateVector state;
            state << converted.position_m(0), converted.position_m(1), 0.0, 0.0;
            kalman.emplace(
                state, initial_covariance(converted.covariance, config.initial_velocity_sigma_mps),
                config.process_noise_intensity_mps3);
        } else {
            step.dt_s = t_s - previous_t_s;
            kalman->predict(step.dt_s);
            step.nis =
                kalman->update<2>(converted.position_m, measurement_matrix, converted.covariance)
                    .nis;
        }

        previous_t_s = t_s;
        step.state = kalman->state();
        step.covariance = kalman->covariance();
        steps.push_back(std::move(step));
    }

    return steps;
}

} // namespace

TEST(KalmanGoldenVectors, TheFilesArePresentAndSubstantial) {
    // A truncated file would make every check below vacuously pass.
    const CsvTable table(golden_path("kalman.csv"));

    ASSERT_GT(table.size(), 50U);
    EXPECT_EQ(CsvTable::text(table.rows().front(), "kind"), "init");

    int init_rows = 0;
    for (const auto& row : table.rows()) {
        if (CsvTable::text(row, "kind") == "init") {
            ++init_rows;
        }
    }
    EXPECT_EQ(init_rows, 1);
}

TEST(KalmanGoldenVectors, EveryStateMatchesThePythonReference) {
    std::size_t checked = 0;
    for (const ReplayStep& step : replay()) {
        StateVector expected;
        expected << CsvTable::number(step.row, "x_m"), CsvTable::number(step.row, "y_m"),
            CsvTable::number(step.row, "vx_mps"), CsvTable::number(step.row, "vy_mps");

        EXPECT_TRUE(step.state.isApprox(expected, kCrossLanguageTolerance))
            << "state at t = " << step.t_s << "\n  engine:    " << step.state.transpose()
            << "\n  reference: " << expected.transpose();
        ++checked;
    }
    EXPECT_GT(checked, 50U);
}

TEST(KalmanGoldenVectors, EveryCovarianceMatchesThePythonReference) {
    std::size_t checked = 0;
    for (const ReplayStep& step : replay()) {
        const StateMatrix expected = expected_covariance(step.row);

        EXPECT_TRUE(step.covariance.isApprox(expected, kCrossLanguageTolerance))
            << "covariance at t = " << step.t_s << "\n"
            << (step.covariance - expected);
        ++checked;
    }
    EXPECT_GT(checked, 50U);
}

TEST(KalmanGoldenVectors, EveryNisMatchesThePythonReference) {
    std::size_t checked = 0;
    for (const ReplayStep& step : replay()) {
        if (step.kind == "init") {
            continue;
        }
        EXPECT_NEAR(step.nis, CsvTable::number(step.row, "nis"), kCrossLanguageTolerance)
            << "NIS at t = " << step.t_s;
        ++checked;
    }
    EXPECT_GT(checked, 50U);
}

TEST(KalmanGoldenVectors, TheSequenceContainsGapsSoTheDtDependenceIsExercised) {
    // F and Q both depend on dt. A sequence of identical intervals would pass even if
    // both were wrong about dt in the same way.
    std::set<double> intervals;
    for (const ReplayStep& step : replay()) {
        if (step.kind != "init") {
            intervals.insert(step.dt_s);
        }
    }

    ASSERT_GT(intervals.size(), 1U) << "every interval is identical; dt is not exercised";
    EXPECT_GT(*intervals.rbegin(), 1.5 * *intervals.begin());
}

TEST(KalmanGoldenVectors, TheFilterConvergesOverTheSequence) {
    // The vectors are only meaningful if they record a filter that works. A file full
    // of divergent numbers would be reproduced faithfully by an equally wrong engine.
    const std::vector<ReplayStep> steps = replay();
    ASSERT_FALSE(steps.empty());

    EXPECT_LT(steps.back().covariance.trace(), 0.05 * steps.front().covariance.trace());
    // Truth is (8.0, 4.0) m/s. The filter is told nothing about velocity at
    // initiation; a velocity sigma of 20 m/s says it could be anything.
    EXPECT_NEAR(steps.back().state(mstt::core::kIdxVx), 8.0, 1.0);
    EXPECT_NEAR(steps.back().state(mstt::core::kIdxVy), 4.0, 1.0);
}
