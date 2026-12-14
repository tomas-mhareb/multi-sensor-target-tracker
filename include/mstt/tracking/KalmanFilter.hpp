#pragma once

#include "mstt/core/Types.hpp"
#include "mstt/tracking/MotionModel.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <stdexcept>
#include <utility>

/// The linear Kalman filter: the engine's estimator.
///
/// This is the C++ counterpart of python/mstt/tracking/kalman.py. The two are a
/// contract, verified against shared golden vectors in both directions (ADR-008),
/// because a filter has no closed-form answer to check against and a transposed index
/// or a dropped Q produces output that is smooth, plausible and wrong.
///
/// One cycle has two halves.
///
/// **Predict** moves the belief forward and inflates it, because a motion model is
/// never exactly right:
///
///     x = F x
///     P = F P F' + Q
///
/// **Update** folds in a measurement, weighting model against sensor by their
/// relative uncertainty:
///
///     nu = z - H x              innovation: what the sensor saw minus what we expected
///     S  = H P H' + R           how large that disagreement should be
///     K  = P H' S^-1            gain: the fraction of the disagreement to believe
///     x  = x + K nu
///     P  = (I - K H) P (I - K H)' + K R K'
///
/// With scalar P and R the gain reduces to P / (P + R), and the posterior variance
/// P R / (P + R) is smaller than either input. That is the whole idea, and it is also
/// why fusing two sensors helps -- provided both state their uncertainty honestly.
/// normalized_innovation_squared() is how that honesty is checked rather than assumed.
///
/// A radar never measures velocity: H has zeros in its velocity columns. The filter
/// estimates it anyway, through the position/velocity terms that F and Q create in P
/// on every predict step. Because K = P H' S^-1 carries those terms, a position
/// surprise corrects the velocity too.
namespace mstt::tracking {

/// Degrees of freedom of the NIS statistic for a 2D position measurement.
inline constexpr int kNisDofPosition = 2;

/// Diagnostics from one measurement update.
///
/// Returned rather than logged, because these are the quantities later releases need:
/// the innovation and its covariance are what V0.5 gates on, and the NIS is how
/// SYS-006 is verified.
template <int MeasDim>
struct UpdateReport {
    /// z - H x, in measurement units.
    Eigen::Matrix<double, MeasDim, 1> innovation;
    /// S = H P H' + R.
    Eigen::Matrix<double, MeasDim, MeasDim> innovation_covariance;
    /// nu' S^-1 nu.
    double nis = 0.0;
};

/// NIS: the squared innovation measured in units of its own predicted size.
///
/// If the filter's uncertainties are honest this is a chi-squared sample with one
/// degree of freedom per measured dimension, so for a 2D position measurement its
/// long-run mean is 2.
///
/// A mean well above 2 means the filter is overconfident -- Q or R too small, so the
/// innovations are larger than S admits and good measurements will eventually be
/// rejected. Well below 2 means it is underconfident and discarding precision it has.
/// This turns "the track looks about right" into a number that can fail. See SYS-006.
/// The gating statistic and the log-determinant of one innovation covariance (V0.7).
///
/// Returned together because ADR-018's association cost is `nis + ln|S|` and both come
/// from the same `S`. Keeping them in one value means a caller cannot pair a NIS from
/// one `S` with a determinant from another.
struct InnovationStatistics {
    /// `nu' S^-1 nu`, dimensionless, chi-squared with MeasDim degrees of freedom.
    double nis = 0.0;

    /// `ln|S|`. Negative whenever the uncertainty ellipse is under one squared unit of
    /// area, so a caller may not assume a sign.
    double log_determinant = 0.0;
};

template <int MeasDim>
[[nodiscard]] double normalized_innovation_squared(
    const Eigen::Matrix<double, MeasDim, 1>& innovation,
    const Eigen::Matrix<double, MeasDim, MeasDim>& innovation_covariance) {
    return innovation.dot(innovation_covariance.partialPivLu().solve(innovation));
}

/// Two-sided chi-squared interval for 2 degrees of freedom.
///
/// With exactly 2 degrees of freedom the chi-squared CDF has the closed form
/// 1 - exp(-x / 2), so the quantile is -2 * ln(1 - p) and no table or special-function
/// library is needed. For 95% confidence the interval is [0.050636, 7.377759].
///
/// @param confidence Central probability mass to enclose, strictly between 0 and 1.
/// @throws std::invalid_argument if @p confidence is outside (0, 1).
[[nodiscard]] std::pair<double, double> chi_squared_two_dof_interval(double confidence);

/// Build the covariance for a track started from a single position measurement.
///
/// A single measurement constrains position and says nothing at all about velocity, so
/// the velocity block is seeded from a stated prior on target speed rather than from
/// data. Position and velocity are uncorrelated at this instant; the filter creates
/// the correlation itself on the first predict step.
///
/// @param position_covariance The measurement's 2x2 covariance in world Cartesian
///        coordinates, from the converted radar measurement.
/// @param velocity_sigma_mps One-sigma prior on each velocity component. Should cover
///        the fastest target the scenario contains: too small and the filter will
///        refuse to believe the target is moving for the first several updates.
/// @throws std::invalid_argument if @p velocity_sigma_mps is not strictly positive. A
///         zero would claim the initial velocity is known exactly, which would stop
///         the filter ever correcting it.
[[nodiscard]] core::StateMatrix initial_covariance(const Eigen::Matrix2d& position_covariance,
                                                   double velocity_sigma_mps);

/// A linear Kalman filter over the 2D constant-velocity state.
///
/// Owns its state and mutates it in place, which is how a tracker behaves: one object
/// per track, advanced as measurements arrive.
class KalmanFilter {
public:
    /// @param state Initial state [x_m, y_m, vx_mps, vy_mps].
    /// @param covariance Initial covariance, symmetric and positive definite.
    /// @param process_noise_intensity_mps3 q, for process_noise_cv().
    /// @throws std::invalid_argument if the intensity is negative.
    KalmanFilter(core::StateVector state, core::StateMatrix covariance,
                 double process_noise_intensity_mps3);

    [[nodiscard]] const core::StateVector& state() const noexcept { return state_; }

    [[nodiscard]] const core::StateMatrix& covariance() const noexcept { return covariance_; }

    [[nodiscard]] double process_noise_intensity_mps3() const noexcept {
        return process_noise_intensity_mps3_;
    }

    /// Advance the estimate by @p dt_s seconds: x = F x, P = F P F' + Q.
    ///
    /// Prediction never reduces uncertainty: F has unit determinant, so it reshapes
    /// the uncertainty region without shrinking it, and Q then adds to it. A track
    /// coasting through missed detections therefore grows steadily less certain until
    /// the next measurement arrives, which is correct and is what makes the gain large
    /// when it does.
    ///
    /// @throws std::invalid_argument if @p dt_s is not strictly positive.
    void predict(double dt_s);

    /// Fold one measurement into the estimate.
    ///
    /// Templated on the measurement dimension rather than taking dynamically sized
    /// matrices, so every matrix here is stack allocated and its arithmetic unrolled
    /// at compile time. The dimension is a property of the sensor, known statically:
    /// 2 for a converted radar position, 1 for the bearing-only camera of V0.9.
    ///
    /// NIS of a candidate measurement, **without** consuming it.
    ///
    /// The gating query of V0.5: could this measurement have come from this track?
    /// Identical arithmetic to the first half of update(), deliberately -- the gate
    /// and the update must agree about what the innovation is, or a measurement could
    /// be admitted on one basis and applied on another.
    ///
    /// Const, and that is the point. Gating compares every track against every
    /// measurement before any pairing is chosen, so a version that advanced the
    /// filter would make a pair's cost depend on how many candidates happened to be
    /// examined before it.
    template <int MeasDim>
    [[nodiscard]] double innovation_statistic(
        const Eigen::Matrix<double, MeasDim, 1>& measurement,
        const Eigen::Matrix<double, MeasDim, core::kStateDim>& measurement_matrix,
        const Eigen::Matrix<double, MeasDim, MeasDim>& measurement_covariance) const {
        return innovation_statistics<MeasDim>(measurement, measurement_matrix,
                                              measurement_covariance)
            .nis;
    }

    /// The gating statistic and the log-determinant of the same S (V0.7).
    ///
    /// Both quantities come from one `S = H P H' + R`, and the association cost of
    /// ADR-018 needs both for every track-measurement pair, so computing them together
    /// halves the work and -- more to the point -- makes it impossible for the gate and
    /// the cost to disagree about which `S` they are talking about.
    ///
    /// Const for the same reason innovation_statistic is: association compares every
    /// track against every measurement before any pairing is chosen, so a version that
    /// advanced the filter would make a pair's cost depend on how many candidates
    /// happened to be examined before it.
    ///
    /// @throws std::domain_error if `|S|` is not positive. For a covariance that is
    ///         symmetric positive-definite it always is, so a failure here is a defect
    ///         in the filter rather than a condition to paper over with a floor.
    template <int MeasDim>
    [[nodiscard]] InnovationStatistics innovation_statistics(
        const Eigen::Matrix<double, MeasDim, 1>& measurement,
        const Eigen::Matrix<double, MeasDim, core::kStateDim>& measurement_matrix,
        const Eigen::Matrix<double, MeasDim, MeasDim>& measurement_covariance) const {
        const Eigen::Matrix<double, MeasDim, 1> innovation =
            measurement - measurement_matrix * state_;
        return statistics_of_innovation<MeasDim>(innovation, measurement_matrix,
                                                 measurement_covariance);
    }

    /// innovation_statistics for a caller that forms the innovation itself (V0.9).
    ///
    /// The counterpart of update_with_innovation: an extended filter's innovation is
    /// `z - h(x)`, not `z - H x`, and for a bearing it must also be wrapped. The camera
    /// gate uses this, so the gate, the cost and the update all see the same nu and S.
    template <int MeasDim>
    [[nodiscard]] InnovationStatistics statistics_of_innovation(
        const Eigen::Matrix<double, MeasDim, 1>& innovation,
        const Eigen::Matrix<double, MeasDim, core::kStateDim>& measurement_matrix,
        const Eigen::Matrix<double, MeasDim, MeasDim>& measurement_covariance) const {
        const Eigen::Matrix<double, MeasDim, MeasDim> innovation_covariance =
            measurement_matrix * covariance_ * measurement_matrix.transpose() +
            measurement_covariance;

        const double determinant = innovation_covariance.determinant();
        if (!(determinant > 0.0)) {
            throw std::domain_error(
                "innovation covariance has a non-positive determinant: " +
                std::to_string(determinant) + "; S must be positive-definite");
        }
        return InnovationStatistics{
            normalized_innovation_squared<MeasDim>(innovation, innovation_covariance),
            std::log(determinant)};
    }

    /// @param measurement The measurement vector z.
    /// @param measurement_matrix H, mapping state to measurement space.
    /// @param measurement_covariance The sensor covariance R.
    /// @return Diagnostics for this update, including the NIS.
    template <int MeasDim>
    [[nodiscard]] UpdateReport<MeasDim>
    update(const Eigen::Matrix<double, MeasDim, 1>& measurement,
           const Eigen::Matrix<double, MeasDim, core::kStateDim>& measurement_matrix,
           const Eigen::Matrix<double, MeasDim, MeasDim>& measurement_covariance) {
        const Eigen::Matrix<double, MeasDim, 1> innovation =
            measurement - measurement_matrix * state_;
        return update_with_innovation<MeasDim>(innovation, measurement_matrix,
                                               measurement_covariance);
    }

    /// The update both filters share: fold in a measurement whose innovation the
    /// caller has already formed.
    ///
    /// The linear filter's innovation is z - H x. The extended filter's (V0.9) is
    /// z - h(x), with H the Jacobian of h at the prediction, and for an angle it must
    /// also be wrapped, which only the measurement model knows to do. Everything after
    /// the innovation is identical, so it is written once, and update() is this with
    /// nu = z - H x. That is what makes an extended update with a linear model
    /// reproduce the linear one exactly rather than within a tolerance (ADR-004).
    template <int MeasDim>
    [[nodiscard]] UpdateReport<MeasDim> update_with_innovation(
        const Eigen::Matrix<double, MeasDim, 1>& innovation,
        const Eigen::Matrix<double, MeasDim, core::kStateDim>& measurement_matrix,
        const Eigen::Matrix<double, MeasDim, MeasDim>& measurement_covariance) {
        using MeasMatrix = Eigen::Matrix<double, MeasDim, MeasDim>;
        using GainMatrix = Eigen::Matrix<double, core::kStateDim, MeasDim>;

        const MeasMatrix innovation_covariance =
            measurement_matrix * covariance_ * measurement_matrix.transpose() +
            measurement_covariance;

        // Solved rather than inverted: a factorization with back-substitution is both
        // cheaper and better conditioned than forming S^-1 and multiplying. S becomes
        // nearly singular whenever a sensor is far more precise than the prior along
        // one axis, which is exactly what the camera creates at V0.9.
        //
        // partialPivLu specifically, rather than Eigen's ldlt(). Both are correct and
        // ldlt() exploits the symmetry of S, but the Python reference solves this
        // system with numpy.linalg.solve, which is LAPACK's partially pivoted LU. The
        // golden vectors require the two implementations to agree to 1e-12 over
        // seventy sequential updates, and agreeing on the algorithm rather than only
        // on the answer removes one source of accumulating last-bit divergence.
        const GainMatrix gain = innovation_covariance.partialPivLu()
                                    .solve(measurement_matrix * covariance_.transpose())
                                    .transpose();

        state_ += gain * innovation;

        // Joseph form, rather than the shorter P = (I - K H) P.
        //
        // The two are algebraically identical only when K is exactly the optimal gain
        // and the arithmetic is exact. In floating point the short form loses symmetry
        // step by step and can produce a negative variance on the diagonal, at which
        // point the Mahalanobis gating distance of V0.5 is meaningless and the filter
        // can diverge with nothing raised. Both terms below are symmetric and
        // positive-semidefinite by construction, so rounding degrades the result
        // gracefully instead of destroying its structure. See ADR-011.
        const core::StateMatrix residual =
            core::StateMatrix::Identity() - gain * measurement_matrix;
        covariance_ = residual * covariance_ * residual.transpose() +
                      gain * measurement_covariance * gain.transpose();
        symmetrize();

        return UpdateReport<MeasDim>{
            innovation, innovation_covariance,
            normalized_innovation_squared<MeasDim>(innovation, innovation_covariance)};
    }

private:
    /// Force exact symmetry of P.
    ///
    /// The Joseph form keeps P symmetric to within rounding, not exactly: the two
    /// halves of each off-diagonal pair are computed by different sequences of
    /// operations and can differ in their last bits. Averaging costs nothing and means
    /// a later Cholesky factorization or symmetric eigendecomposition cannot fail on
    /// an asymmetry that carries no information.
    void symmetrize();

    core::StateVector state_;
    core::StateMatrix covariance_;
    double process_noise_intensity_mps3_;
};

} // namespace mstt::tracking
