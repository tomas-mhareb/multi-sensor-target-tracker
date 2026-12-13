/// Tests for the C++ Kalman filter.
///
/// Deliberately the same hand-derived cases as python/tests/test_kalman.py, asserted
/// independently here. The golden vectors prove the two implementations agree; these
/// prove this one is right on its own terms, which the golden vectors cannot -- two
/// implementations can agree and both be wrong.

#include "mstt/tracking/KalmanFilter.hpp"
#include "mstt/tracking/MotionModel.hpp"

#include <Eigen/Dense>
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace {

using mstt::core::kIdxVx;
using mstt::core::kIdxVy;
using mstt::core::kIdxX;
using mstt::core::kIdxY;
using mstt::core::kStateDim;
using mstt::core::StateMatrix;
using mstt::core::StateVector;
using mstt::tracking::chi_squared_two_dof_interval;
using mstt::tracking::constant_velocity_transition;
using mstt::tracking::initial_covariance;
using mstt::tracking::KalmanFilter;
using mstt::tracking::normalized_innovation_squared;
using mstt::tracking::process_noise_cv;

using PositionMatrix = Eigen::Matrix<double, 2, kStateDim>;

/// H for a Cartesian position measurement: selects x and y, ignores velocity.
///
/// The zeros in the velocity columns are the statement that this sensor cannot
/// measure velocity at all. The filter estimates it anyway, through the
/// position/velocity correlations that accumulate in P.
PositionMatrix position_measurement_matrix() {
    PositionMatrix matrix = PositionMatrix::Zero();
    matrix(0, kIdxX) = 1.0;
    matrix(1, kIdxY) = 1.0;
    return matrix;
}

KalmanFilter make_filter(double position_var = 25.0, double velocity_var = 25.0,
                         double intensity = 0.0) {
    StateMatrix covariance = StateMatrix::Zero();
    covariance(kIdxX, kIdxX) = position_var;
    covariance(kIdxY, kIdxY) = position_var;
    covariance(kIdxVx, kIdxVx) = velocity_var;
    covariance(kIdxVy, kIdxVy) = velocity_var;
    return KalmanFilter(StateVector::Zero(), covariance, intensity);
}

constexpr double kTight = 1e-12;

} // namespace

// ------------------------------------------------------------------------- Q

TEST(ProcessNoise, MatchesHandComputedValues) {
    // q = 1, dt = 2: position 8/3, cross 2, velocity 2. Worked from the integral.
    const StateMatrix noise = process_noise_cv(2.0, 1.0);

    EXPECT_NEAR(noise(kIdxX, kIdxX), 8.0 / 3.0, kTight);
    EXPECT_NEAR(noise(kIdxY, kIdxY), 8.0 / 3.0, kTight);
    EXPECT_NEAR(noise(kIdxX, kIdxVx), 2.0, kTight);
    EXPECT_NEAR(noise(kIdxY, kIdxVy), 2.0, kTight);
    EXPECT_NEAR(noise(kIdxVx, kIdxVx), 2.0, kTight);
    EXPECT_NEAR(noise(kIdxVy, kIdxVy), 2.0, kTight);
}

TEST(ProcessNoise, CouplesOnlyWithinAnAxis) {
    const StateMatrix noise = process_noise_cv(0.7, 3.0);

    EXPECT_DOUBLE_EQ(noise(kIdxX, kIdxY), 0.0);
    EXPECT_DOUBLE_EQ(noise(kIdxX, kIdxVy), 0.0);
    EXPECT_DOUBLE_EQ(noise(kIdxY, kIdxVx), 0.0);
    EXPECT_DOUBLE_EQ(noise(kIdxVx, kIdxVy), 0.0);
}

TEST(ProcessNoise, IsSymmetricAndPositiveDefinite) {
    const StateMatrix noise = process_noise_cv(0.1, 0.5);

    EXPECT_TRUE(noise.isApprox(noise.transpose(), kTight));
    const Eigen::SelfAdjointEigenSolver<StateMatrix> solver(noise);
    EXPECT_GT(solver.eigenvalues().minCoeff(), 0.0);
}

TEST(ProcessNoise, IsInvariantToHowTheIntervalIsSplit) {
    // The property that selected this model over the discrete one (ADR-010). Under
    // ADR-001 the engine updates once per measurement, so the interval varies with
    // missed detections and with sensor rate; a Q that depended on how the timeline
    // happened to be divided would make identical physics produce different
    // uncertainties.
    constexpr double kIntensity = 1.7;
    const StateMatrix whole = process_noise_cv(0.2, kIntensity);

    const StateMatrix half = process_noise_cv(0.1, kIntensity);
    const StateMatrix transition = constant_velocity_transition(0.1);
    const StateMatrix split = transition * half * transition.transpose() + half;

    EXPECT_TRUE(split.isApprox(whole, kTight)) << split - whole;
}

TEST(ProcessNoise, IsInvariantToAnyNumberOfPieces) {
    constexpr double kTotalDtS = 0.5;
    constexpr double kIntensity = 2.3;

    for (const int pieces : {2, 3, 5, 10}) {
        const double step_dt_s = kTotalDtS / static_cast<double>(pieces);
        const StateMatrix transition = constant_velocity_transition(step_dt_s);
        const StateMatrix step_noise = process_noise_cv(step_dt_s, kIntensity);

        StateMatrix accumulated = StateMatrix::Zero();
        for (int i = 0; i < pieces; ++i) {
            accumulated = transition * accumulated * transition.transpose() + step_noise;
        }

        EXPECT_TRUE(accumulated.isApprox(process_noise_cv(kTotalDtS, kIntensity), 1e-11))
            << "pieces = " << pieces;
    }
}

TEST(ProcessNoise, RejectsNonPositiveDt) {
    EXPECT_THROW(static_cast<void>(process_noise_cv(0.0, 1.0)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(process_noise_cv(-0.1, 1.0)), std::invalid_argument);
}

TEST(ProcessNoise, RejectsNegativeIntensity) {
    // A negative intensity yields a matrix that is not a covariance.
    EXPECT_THROW(static_cast<void>(process_noise_cv(0.1, -1.0)), std::invalid_argument);
}

TEST(MotionModel, TransitionIntegratesVelocityIntoPosition) {
    StateVector state;
    state << -400.0, 200.0, 8.0, 4.0;

    const StateVector advanced = constant_velocity_transition(0.1) * state;

    EXPECT_NEAR(advanced(kIdxX), -399.2, 1e-12);
    EXPECT_NEAR(advanced(kIdxY), 200.4, 1e-12);
    EXPECT_DOUBLE_EQ(advanced(kIdxVx), 8.0);
    EXPECT_DOUBLE_EQ(advanced(kIdxVy), 4.0);
}

TEST(MotionModel, TransitionHasUnitDeterminant) {
    // Why prediction cannot shrink the uncertainty region: F reshapes it without
    // changing its volume, and Q then adds to it.
    EXPECT_NEAR(constant_velocity_transition(0.37).determinant(), 1.0, kTight);
}

TEST(MotionModel, TransitionRejectsNonPositiveDt) {
    EXPECT_THROW(static_cast<void>(constant_velocity_transition(0.0)), std::invalid_argument);
}

// ------------------------------------------------------------------- predict

TEST(Predict, NeverReducesAnyUncertainty) {
    KalmanFilter kf = make_filter(4.0, 1.0, 0.5);
    const StateMatrix before = kf.covariance();

    kf.predict(0.1);

    for (int i = 0; i < kStateDim; ++i) {
        EXPECT_GE(kf.covariance()(i, i), before(i, i)) << "diagonal entry " << i;
    }
    EXPECT_GT(kf.covariance().determinant(), before.determinant());
}

TEST(Predict, CreatesPositionVelocityCorrelation) {
    // How velocity becomes observable from position measurements alone. P starts
    // diagonal: the filter believes position and velocity errors are unrelated. One
    // predict step creates the off-diagonal term, K inherits it, and that is the only
    // reason a position-only sensor can correct velocity.
    KalmanFilter kf = make_filter();
    ASSERT_DOUBLE_EQ(kf.covariance()(kIdxX, kIdxVx), 0.0);

    kf.predict(0.5);

    EXPECT_GT(kf.covariance()(kIdxX, kIdxVx), 0.0);
    EXPECT_GT(kf.covariance()(kIdxY, kIdxVy), 0.0);
}

TEST(Predict, WithZeroProcessNoiseIsExactlyFPFt) {
    KalmanFilter kf = make_filter();
    const StateMatrix covariance = kf.covariance();
    const StateMatrix transition = constant_velocity_transition(0.3);

    kf.predict(0.3);

    EXPECT_TRUE(kf.covariance().isApprox(transition * covariance * transition.transpose(), kTight));
}

TEST(Predict, RejectsNonPositiveDt) {
    KalmanFilter kf = make_filter();

    EXPECT_THROW(kf.predict(0.0), std::invalid_argument);
}

// -------------------------------------------------------------------- update

TEST(Update, ReproducesTheScalarBlend) {
    // The one-dimensional case, which is the entire idea. P = 25, R = 4, prediction
    // 100, measurement 110 gives K = 25/29 = 0.862069, estimate 108.62069, posterior
    // variance 100/29 = 3.448276.
    StateVector state;
    state << 100.0, 100.0, 0.0, 0.0;
    const StateMatrix covariance = StateMatrix::Identity() * 25.0;
    KalmanFilter kf(state, covariance, 0.0);

    const Eigen::Vector2d measurement(110.0, 110.0);
    const Eigen::Matrix2d measurement_covariance = Eigen::Matrix2d::Identity() * 4.0;
    const auto report =
        kf.update<2>(measurement, position_measurement_matrix(), measurement_covariance);

    EXPECT_NEAR(report.innovation(0), 10.0, kTight);
    EXPECT_NEAR(report.innovation_covariance(0, 0), 29.0, kTight);
    EXPECT_NEAR(kf.state()(kIdxX), 108.620689655172, 1e-10);
    EXPECT_NEAR(kf.covariance()(kIdxX, kIdxX), 100.0 / 29.0, 1e-12);
    EXPECT_NEAR(kf.covariance()(kIdxX, kIdxX), 3.448275862069, 1e-10);
}

TEST(Update, PosteriorVarianceIsBelowBothInputs) {
    // Combining two honest estimates beats the better one alone: P R / (P + R). This
    // is the arithmetic that makes sensor fusion worth doing at V0.9.
    constexpr double kPositionVar = 25.0;
    constexpr double kMeasurementVar = 4.0;
    KalmanFilter kf = make_filter(kPositionVar);

    static_cast<void>(kf.update<2>(Eigen::Vector2d::Zero(), position_measurement_matrix(),
                                   Eigen::Matrix2d::Identity() * kMeasurementVar));

    const double posterior = kf.covariance()(kIdxX, kIdxX);
    EXPECT_LT(posterior, kPositionVar);
    EXPECT_LT(posterior, kMeasurementVar);
    EXPECT_NEAR(posterior, kPositionVar * kMeasurementVar / (kPositionVar + kMeasurementVar),
                kTight);
}

TEST(Update, DoesNotChangeVelocityWhenPIsUncorrelated) {
    // Without correlation there is nothing to transfer the position surprise through.
    // The contrast with the next test is the point: velocity is learned from P, not
    // from H.
    KalmanFilter kf = make_filter();

    static_cast<void>(kf.update<2>(Eigen::Vector2d(50.0, 50.0), position_measurement_matrix(),
                                   Eigen::Matrix2d::Identity() * 4.0));

    EXPECT_NEAR(kf.state()(kIdxVx), 0.0, kTight);
    EXPECT_NEAR(kf.state()(kIdxVy), 0.0, kTight);
}

TEST(Update, CorrectsVelocityOncePIsCorrelated) {
    // A position-only sensor correcting velocity, which is the surprising part.
    KalmanFilter kf = make_filter(25.0, 25.0, 1.0);
    kf.predict(1.0);
    ASSERT_GT(kf.covariance()(kIdxX, kIdxVx), 0.0);

    static_cast<void>(kf.update<2>(Eigen::Vector2d(50.0, 50.0), position_measurement_matrix(),
                                   Eigen::Matrix2d::Identity() * 4.0));

    EXPECT_GT(kf.state()(kIdxVx), 0.0) << "a target found further along than predicted is faster";
    EXPECT_GT(kf.state()(kIdxVy), 0.0);
}

TEST(Update, AVeryPreciseSensorIsAlmostFullyBelieved) {
    KalmanFilter kf = make_filter(100.0);

    static_cast<void>(kf.update<2>(Eigen::Vector2d(7.0, -3.0), position_measurement_matrix(),
                                   Eigen::Matrix2d::Identity() * 1e-9));

    EXPECT_NEAR(kf.state()(kIdxX), 7.0, 1e-6);
    EXPECT_NEAR(kf.state()(kIdxY), -3.0, 1e-6);
}

TEST(Update, AUselessSensorIsAlmostEntirelyIgnored) {
    KalmanFilter kf = make_filter(1.0);

    static_cast<void>(kf.update<2>(Eigen::Vector2d(1e4, 1e4), position_measurement_matrix(),
                                   Eigen::Matrix2d::Identity() * 1e12));

    EXPECT_NEAR(kf.state()(kIdxX), 0.0, 1e-6);
    EXPECT_NEAR(kf.state()(kIdxY), 0.0, 1e-6);
}

TEST(Update, WorksForAOneDimensionalMeasurement) {
    // The bearing-only camera of V0.9 produces a scalar measurement. Exercised now,
    // because a filter that silently assumed a 2D measurement would compile and pass
    // every other test in this file.
    KalmanFilter kf = make_filter(16.0);
    Eigen::Matrix<double, 1, kStateDim> matrix = Eigen::Matrix<double, 1, kStateDim>::Zero();
    matrix(0, kIdxX) = 1.0;

    const auto report =
        kf.update<1>(Eigen::Matrix<double, 1, 1>(8.0), matrix, Eigen::Matrix<double, 1, 1>(16.0));

    EXPECT_NEAR(report.innovation(0), 8.0, kTight);
    EXPECT_NEAR(report.innovation_covariance(0, 0), 32.0, kTight);
    EXPECT_NEAR(kf.state()(kIdxX), 4.0, kTight) << "equal variances split the difference";
    EXPECT_NEAR(kf.state()(kIdxY), 0.0, kTight) << "y is unmeasured and uncorrelated";
    // nu^2 / S = 64 / 32 = 2: a sqrt(2)-sigma innovation on a 1-dof measurement.
    EXPECT_NEAR(report.nis, 2.0, kTight);
}

// --------------------------------------------------------------- Joseph form

TEST(JosephForm, CovarianceStaysSymmetricAndPositiveDefiniteOverManyUpdates) {
    // The property the Joseph form exists to protect (ADR-011). A negative diagonal
    // entry makes the Mahalanobis gating distance of V0.5 meaningless, and the filter
    // can then diverge with nothing raised.
    StateVector state;
    state << -400.0, 200.0, 8.0, 4.0;
    KalmanFilter kf(state, StateMatrix::Identity() * 100.0, 0.3);
    const PositionMatrix matrix = position_measurement_matrix();
    const Eigen::Matrix2d measurement_covariance = Eigen::Matrix2d::Identity() * 4.0;

    // A fixed deterministic pattern rather than a random one, so a failure is
    // reproducible without carrying a seeded generator across languages.
    for (int step = 0; step < 2000; ++step) {
        kf.predict(0.1);
        const double wobble = 2.0 * std::sin(static_cast<double>(step) * 0.7);
        const Eigen::Vector2d measurement = kf.state().head<2>() + Eigen::Vector2d(wobble, -wobble);
        static_cast<void>(kf.update<2>(measurement, matrix, measurement_covariance));

        ASSERT_EQ(kf.covariance()(kIdxX, kIdxVx), kf.covariance()(kIdxVx, kIdxX))
            << "P lost symmetry at step " << step;
        const Eigen::SelfAdjointEigenSolver<StateMatrix> solver(kf.covariance());
        ASSERT_GT(solver.eigenvalues().minCoeff(), 0.0)
            << "P lost positive definiteness at step " << step;
    }
}

TEST(JosephForm, AgreesWithTheShortFormAtTheOptimalGain) {
    // The two are algebraically identical with the optimal K and exact arithmetic.
    // Asserting the agreement proves the longer expression was transcribed correctly;
    // the reason to prefer it is numerical, not algebraic.
    StateMatrix covariance;
    covariance << 30.0, 5.0, 2.0, 1.0, //
        5.0, 28.0, 1.0, 3.0,           //
        2.0, 1.0, 12.0, 0.5,           //
        1.0, 3.0, 0.5, 11.0;
    Eigen::Matrix2d measurement_covariance = Eigen::Matrix2d::Zero();
    measurement_covariance(0, 0) = 4.0;
    measurement_covariance(1, 1) = 9.0;
    const PositionMatrix matrix = position_measurement_matrix();

    KalmanFilter kf(StateVector::Zero(), covariance, 0.0);
    static_cast<void>(kf.update<2>(Eigen::Vector2d(1.0, -2.0), matrix, measurement_covariance));

    const Eigen::Matrix2d innovation_covariance =
        matrix * covariance * matrix.transpose() + measurement_covariance;
    const Eigen::Matrix<double, kStateDim, 2> gain =
        covariance * matrix.transpose() * innovation_covariance.inverse();
    const StateMatrix short_form = (StateMatrix::Identity() - gain * matrix) * covariance;

    EXPECT_TRUE(kf.covariance().isApprox(0.5 * (short_form + short_form.transpose()), 1e-12));
}

// ----------------------------------------------------------------------- NIS

TEST(Nis, OfAOneSigmaInnovationIsOnePerDimension) {
    Eigen::Matrix<double, 1, 1> single_covariance;
    single_covariance << 4.0;
    EXPECT_NEAR(
        normalized_innovation_squared<1>(Eigen::Matrix<double, 1, 1>(2.0), single_covariance), 1.0,
        kTight);

    Eigen::Matrix2d pair_covariance = Eigen::Matrix2d::Zero();
    pair_covariance(0, 0) = 4.0;
    pair_covariance(1, 1) = 9.0;
    EXPECT_NEAR(normalized_innovation_squared<2>(Eigen::Vector2d(2.0, 3.0), pair_covariance), 2.0,
                kTight);
}

TEST(Nis, IsInvariantToTheUnitsOfTheMeasurement) {
    // What makes NIS comparable between a radar in metres and a camera in radians,
    // and why SYS-006 can be one requirement rather than one per sensor.
    const Eigen::Vector2d innovation(1.5, -0.4);
    Eigen::Matrix2d covariance;
    covariance << 4.0, 1.0, 1.0, 2.0;
    constexpr double kScale = 1000.0;

    EXPECT_NEAR(normalized_innovation_squared<2>(innovation * kScale, covariance * kScale * kScale),
                normalized_innovation_squared<2>(innovation, covariance), 1e-11);
}

TEST(ChiSquared, TwoDofIntervalMatchesTheClosedForm) {
    const auto [lower, upper] = chi_squared_two_dof_interval(0.95);

    EXPECT_NEAR(lower, 0.0506356, 1e-7);
    EXPECT_NEAR(upper, 7.3777589, 1e-7);
}

TEST(ChiSquared, RejectsImpossibleConfidence) {
    EXPECT_THROW(static_cast<void>(chi_squared_two_dof_interval(1.0)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(chi_squared_two_dof_interval(0.0)), std::invalid_argument);
}

// ---------------------------------------------------------------- initiation

TEST(InitialCovariance, PlacesTheMeasurementBlockAndAVelocityPrior) {
    Eigen::Matrix2d position_covariance;
    position_covariance << 15.385, 22.769, 22.769, 49.539;

    const StateMatrix covariance = initial_covariance(position_covariance, 10.0);

    // Extracted to a local because the preprocessor splits macro arguments on
    // commas and does not understand template argument lists: passing
    // topLeftCorner<2, 2>() straight into EXPECT_TRUE reads as two arguments.
    const Eigen::Matrix2d position_block = covariance.topLeftCorner<2, 2>();
    EXPECT_TRUE(position_block.isApprox(position_covariance, kTight));
    EXPECT_NEAR(covariance(kIdxVx, kIdxVx), 100.0, kTight);
    EXPECT_NEAR(covariance(kIdxVy, kIdxVy), 100.0, kTight);
}

TEST(InitialCovariance, HasNoPositionVelocityCorrelation) {
    // A single measurement says nothing about velocity, so it cannot imply a
    // correlation. The filter creates that correlation itself on the first predict.
    const StateMatrix covariance = initial_covariance(Eigen::Matrix2d::Identity() * 4.0, 10.0);

    EXPECT_DOUBLE_EQ(covariance(kIdxX, kIdxVx), 0.0);
    EXPECT_DOUBLE_EQ(covariance(kIdxY, kIdxVy), 0.0);
}

TEST(InitialCovariance, RejectsAKnownVelocity) {
    EXPECT_THROW(static_cast<void>(initial_covariance(Eigen::Matrix2d::Identity(), 0.0)),
                 std::invalid_argument);
}

TEST(Constructor, RejectsNegativeProcessNoise) {
    EXPECT_THROW(
        static_cast<void>(KalmanFilter(StateVector::Zero(), StateMatrix::Identity(), -1.0)),
        std::invalid_argument);
}

// ------------------------------------- innovation statistics (V0.7, ADR-018)

TEST(InnovationStatistics, TheNisAgreesWithTheGatingQueryExactly) {
    // innovation_statistic now delegates to innovation_statistics, so the two cannot
    // drift apart; this pins that the delegation returns the same NIS rather than one
    // computed from a different S.
    const KalmanFilter kf = make_filter(9.0, 4.0);
    const Eigen::Vector2d z(3.0, -2.0);
    const Eigen::Matrix2d r = Eigen::Matrix2d::Identity() * 4.0;

    const auto statistics = kf.innovation_statistics<2>(z, position_measurement_matrix(), r);

    EXPECT_EQ(statistics.nis, kf.innovation_statistic<2>(z, position_measurement_matrix(), r));
}

TEST(InnovationStatistics, TheLogDeterminantIsThatOfHPHtPlusR) {
    // With P_pos = 9 I and R = 4 I, S = 13 I, so |S| = 169 and ln|S| = ln 169.
    // Independent of the measurement, which is why the textbook form is per-track --
    // and why this engine's converted R, which varies with range, is not.
    const KalmanFilter kf = make_filter(9.0, 4.0);
    const Eigen::Matrix2d r = Eigen::Matrix2d::Identity() * 4.0;

    const auto near = kf.innovation_statistics<2>(Eigen::Vector2d(0.0, 0.0),
                                                  position_measurement_matrix(), r);
    const auto far = kf.innovation_statistics<2>(Eigen::Vector2d(50.0, -50.0),
                                                 position_measurement_matrix(), r);

    EXPECT_NEAR(near.log_determinant, std::log(169.0), kTight);
    EXPECT_NEAR(far.log_determinant, near.log_determinant, kTight)
        << "ln|S| must not depend on z; only the NIS does";
    EXPECT_NEAR(near.nis, 0.0, kTight);
    EXPECT_NEAR(far.nis, (50.0 * 50.0 + 50.0 * 50.0) / 13.0, 1e-9);
}

TEST(InnovationStatistics, AWiderCovarianceCostsMoreAndLooksCloser) {
    // The mechanism of ADR-017 in one filter pair. Widen P and the same innovation's
    // NIS falls while ln|S| rises: the NIS rewards uncertainty, and ln|S| charges for
    // it.
    const Eigen::Vector2d z(10.0, 0.0);
    const Eigen::Matrix2d r = Eigen::Matrix2d::Identity() * 4.0;
    const auto tight = make_filter(1.0, 1.0)
                           .innovation_statistics<2>(z, position_measurement_matrix(), r);
    const auto wide = make_filter(400.0, 400.0)
                          .innovation_statistics<2>(z, position_measurement_matrix(), r);

    EXPECT_LT(wide.nis, tight.nis);
    EXPECT_GT(wide.log_determinant, tight.log_determinant);
}

TEST(InnovationStatistics, ADegenerateCovarianceIsADefectNotAFloor) {
    // S is positive-definite for any valid P and R; zero R and zero P make it singular.
    // Throwing rather than clamping keeps a broken covariance from being silently
    // priced as a merely cheap one.
    const KalmanFilter kf = make_filter(0.0, 0.0);

    EXPECT_THROW(static_cast<void>(kf.innovation_statistics<2>(
                     Eigen::Vector2d(1.0, 1.0), position_measurement_matrix(),
                     Eigen::Matrix2d::Zero())),
                 std::domain_error);
}
