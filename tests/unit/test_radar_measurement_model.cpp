/// Tests for the C++ converted-measurement radar model.
///
/// The same structural checks as python/tests/test_radar_model.py, asserted
/// independently. Most of the effort goes on R rather than on the measured value: the
/// value conversion is easy and hard to get wrong, while omitting or mistranscribing
/// the covariance rotation produces no error at all -- just a filter that is confident
/// about the wrong direction.

#include "mstt/core/Frames.hpp"
#include "mstt/sensors/RadarMeasurementModel.hpp"

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace {

using mstt::core::CartesianPoint;
using mstt::core::kStateDim;
using mstt::core::PolarPoint;
using mstt::sensors::convert_radar_measurement;
using mstt::sensors::ConvertedMeasurement;
using mstt::sensors::polar_to_cartesian_jacobian;
using mstt::sensors::position_measurement_matrix;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRangeSigmaM = 2.0;
const double kBearingSigmaRad = 1.0 * kPi / 180.0;

const double kScenarioBRangeM = std::hypot(400.0, 200.0);
const double kScenarioBBearingRad = std::atan2(200.0, -400.0);

Eigen::Matrix2d polar_covariance() {
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
    covariance(0, 0) = kRangeSigmaM * kRangeSigmaM;
    covariance(1, 1) = kBearingSigmaRad * kBearingSigmaRad;
    return covariance;
}

ConvertedMeasurement convert(double range_m, double bearing_rad,
                             CartesianPoint sensor = CartesianPoint{0.0, 0.0}) {
    return convert_radar_measurement(PolarPoint{range_m, bearing_rad}, polar_covariance(), sensor);
}

} // namespace

// -------------------------------------------------------------------- Jacobian

TEST(RadarJacobian, MatchesTheHandDerivedMatrixAt45Degrees) {
    // At r = 10, theta = 45 deg every entry is +/- 10/sqrt(2) or +/- 1/sqrt(2).
    const double root_half = std::sqrt(0.5);

    const Eigen::Matrix2d jacobian = polar_to_cartesian_jacobian(10.0, kPi / 4.0);

    EXPECT_NEAR(jacobian(0, 0), root_half, 1e-12);
    EXPECT_NEAR(jacobian(0, 1), -10.0 * root_half, 1e-12);
    EXPECT_NEAR(jacobian(1, 0), root_half, 1e-12);
    EXPECT_NEAR(jacobian(1, 1), 10.0 * root_half, 1e-12);
}

TEST(RadarJacobian, IsTheNumericalDerivativeOfTheConversion) {
    // Checked against finite differences. A Jacobian is the one place in a tracker
    // where a sign or a swapped entry yields a perfectly well-formed covariance that
    // is simply wrong.
    constexpr double kRangeM = 312.5;
    constexpr double kBearingRad = -2.1;
    constexpr double kStep = 1e-6;

    const auto position = [](double r, double b) {
        return Eigen::Vector2d(r * std::cos(b), r * std::sin(b));
    };
    Eigen::Matrix2d numerical;
    numerical.col(0) =
        (position(kRangeM + kStep, kBearingRad) - position(kRangeM - kStep, kBearingRad)) /
        (2.0 * kStep);
    numerical.col(1) =
        (position(kRangeM, kBearingRad + kStep) - position(kRangeM, kBearingRad - kStep)) /
        (2.0 * kStep);

    EXPECT_TRUE(polar_to_cartesian_jacobian(kRangeM, kBearingRad).isApprox(numerical, 1e-6));
}

TEST(RadarJacobian, BearingColumnVanishesAtZeroRange) {
    // Correct, not a defect: at zero range a bearing carries no positional
    // information. Scenarios avoid trajectories through a sensor for this reason.
    const Eigen::Matrix2d jacobian = polar_to_cartesian_jacobian(0.0, 1.0);

    EXPECT_DOUBLE_EQ(jacobian(0, 1), 0.0);
    EXPECT_DOUBLE_EQ(jacobian(1, 1), 0.0);
}

TEST(RadarJacobian, BearingColumnGrowsLinearlyWithRange) {
    const double near = polar_to_cartesian_jacobian(100.0, 0.7).col(1).norm();
    const double far = polar_to_cartesian_jacobian(1000.0, 0.7).col(1).norm();

    EXPECT_NEAR(far, 10.0 * near, 1e-9);
}

// ------------------------------------------------------------ value conversion

TEST(RadarConversion, MatchesTheWorkedExampleInConventions) {
    // docs/conventions.md section 7: 223.6068 m at 63.4349 deg is (100, 200).
    const ConvertedMeasurement converted =
        convert(223.60679774997896, 63.43494882292201 * kPi / 180.0);

    EXPECT_NEAR(converted.position_m(0), 100.0, 1e-9);
    EXPECT_NEAR(converted.position_m(1), 200.0, 1e-9);
}

TEST(RadarConversion, TheSensorPositionOffsetsTheResult) {
    // A measurement is relative to its own sensor. A model that assumed the sensor sat
    // at the origin would be correct for one sensor and silently wrong for every
    // other, which is the failure V0.9 would otherwise discover with two sensors.
    const ConvertedMeasurement at_origin = convert(100.0, 0.0);
    const ConvertedMeasurement offset = convert(100.0, 0.0, CartesianPoint{-250.0, 75.0});

    EXPECT_NEAR(at_origin.position_m(0), 100.0, 1e-12);
    EXPECT_NEAR(offset.position_m(0), -150.0, 1e-12);
    EXPECT_NEAR(offset.position_m(1), 75.0, 1e-12);
}

TEST(RadarConversion, TheSensorPositionDoesNotAffectTheCovariance) {
    // Translating a frame cannot change an uncertainty. Rotating it would.
    const ConvertedMeasurement at_origin = convert(400.0, 1.0);
    const ConvertedMeasurement offset = convert(400.0, 1.0, CartesianPoint{1000.0, -2000.0});

    EXPECT_TRUE(offset.covariance.isApprox(at_origin.covariance, 1e-12));
}

TEST(RadarConversion, RejectsANegativeRange) {
    EXPECT_THROW(static_cast<void>(convert(-1.0, 0.5)), std::invalid_argument);
}

// ------------------------------------------------------- covariance conversion

TEST(RadarCovariance, EigenvaluesAreTheRangeAndCrossRangeVariances) {
    // The structural claim: R_xy is the radar's wedge, rotated into world axes. A
    // rotation changes a covariance's orientation and not its spectrum, so the
    // eigenvalues must be exactly the wedge's two half-widths.
    const ConvertedMeasurement converted = convert(kScenarioBRangeM, kScenarioBBearingRad);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(converted.covariance);

    const double cross_range_variance =
        (kScenarioBRangeM * kBearingSigmaRad) * (kScenarioBRangeM * kBearingSigmaRad);
    EXPECT_NEAR(solver.eigenvalues()(0), kRangeSigmaM * kRangeSigmaM, 1e-9);
    EXPECT_NEAR(solver.eigenvalues()(1), cross_range_variance, 1e-9);
}

TEST(RadarCovariance, EigenvectorsPointAlongAndAcrossTheLineOfSight) {
    const ConvertedMeasurement converted = convert(kScenarioBRangeM, kScenarioBBearingRad);
    const Eigen::Vector2d line_of_sight(std::cos(kScenarioBBearingRad),
                                        std::sin(kScenarioBBearingRad));
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(converted.covariance);

    // Eigenvalues come back ascending, so column 0 belongs to the smaller one -- the
    // range variance -- and its eigenvector is the line of sight, up to a sign an
    // eigenvector does not carry.
    const Eigen::Vector2d along = solver.eigenvectors().col(0);
    EXPECT_NEAR(std::abs(along.dot(line_of_sight)), 1.0, 1e-9);
}

TEST(RadarCovariance, CorrelatesXAndYOnADiagonalBearing) {
    // Why a diagonal R in x and y is not an acceptable shortcut. Dropping the
    // off-diagonal term would tell the filter the two position errors are independent
    // and leave it trusting the cross-range direction it should not.
    const ConvertedMeasurement converted = convert(kScenarioBRangeM, kScenarioBBearingRad);

    const double correlation = converted.covariance(0, 1) /
                               std::sqrt(converted.covariance(0, 0) * converted.covariance(1, 1));
    EXPECT_GT(std::abs(correlation), 0.8);
}

TEST(RadarCovariance, IsDiagonalOnlyOnTheAxes) {
    // Due East, North, West or South the wedge aligns with the world axes -- the one
    // configuration in which a diagonal R happens to be right, which is how such a bug
    // survives a hand check at a convenient bearing.
    for (const double bearing_deg : {0.0, 90.0, 180.0, -90.0}) {
        const ConvertedMeasurement converted = convert(500.0, bearing_deg * kPi / 180.0);

        EXPECT_NEAR(converted.covariance(0, 1), 0.0, 1e-9) << "bearing " << bearing_deg;
    }
}

TEST(RadarCovariance, IsExactlySymmetric) {
    // Required by the eigendecomposition used for covariance ellipses and V0.5 gating.
    const ConvertedMeasurement converted = convert(777.0, 2.9);

    EXPECT_EQ(converted.covariance(0, 1), converted.covariance(1, 0));
}

TEST(RadarCovariance, IsPositiveDefiniteAwayFromTheOrigin) {
    const ConvertedMeasurement converted = convert(123.4, -0.9);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(converted.covariance);

    EXPECT_GT(solver.eigenvalues().minCoeff(), 0.0);
}

TEST(RadarCovariance, CrossRangeDominatesAtLongRangeAndRangeDominatesUpClose) {
    // The asymmetry that justifies adding a bearing-only camera (ADR-003).
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> near(convert(50.0, 1.0).covariance);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> far(convert(2000.0, 1.0).covariance);

    EXPECT_NEAR(near.eigenvalues().maxCoeff(), kRangeSigmaM * kRangeSigmaM, 1e-9);
    EXPECT_GT(far.eigenvalues().maxCoeff(), 100.0 * kRangeSigmaM * kRangeSigmaM);
}

// --------------------------------------------------------------------------- H

TEST(RadarMeasurementMatrix, SelectsPositionAndIgnoresVelocity) {
    Eigen::Matrix<double, kStateDim, 1> state;
    state << 7.0, -3.0, 100.0, -50.0;

    const Eigen::Vector2d measured = position_measurement_matrix() * state;

    EXPECT_DOUBLE_EQ(measured(0), 7.0);
    EXPECT_DOUBLE_EQ(measured(1), -3.0);
}
