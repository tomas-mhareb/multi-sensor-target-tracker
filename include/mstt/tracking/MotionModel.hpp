#pragma once

#include "mstt/core/Types.hpp"

/// The constant-velocity motion model and its process noise.
///
/// Separated from KalmanFilter.hpp because these are statements about the *target*,
/// not about the estimator: the same F and Q would be used by a particle filter or a
/// smoother. In the Python reference the equivalent of F lives in
/// python/mstt/sim/motion.py, where the simulator also uses it to propagate truth.
/// The engine has no simulator, so it carries only the filter's copy -- which is why
/// the golden vectors matter: nothing else forces the two F's to agree.
namespace mstt::tracking {

/// Build the state-transition matrix F for a constant-velocity target.
///
/// Applying F advances the state by @p dt_s seconds. The matrix is the identity with
/// two off-diagonal terms, which encode the single physical statement that position
/// is the integral of velocity:
///
///     [1  0  dt  0 ]     new_x  = x + vx*dt
///     [0  1  0   dt]     new_y  = y + vy*dt
///     [0  0  1   0 ]     new_vx = vx      (constant)
///     [0  0  0   1 ]     new_vy = vy      (constant)
///
/// @param dt_s Timestep in seconds. Must be strictly positive.
/// @return A 4x4 transition matrix.
/// @throws std::invalid_argument if @p dt_s is not strictly positive. A zero or
///         negative timestep indicates a malformed measurement stream rather than an
///         edge case worth supporting, so it fails at the source.
[[nodiscard]] core::StateMatrix constant_velocity_transition(double dt_s);

/// Process noise covariance Q for the continuous white-noise-acceleration model.
///
/// Q answers "how wrong can the constant-velocity model be over @p dt_s seconds?"
/// The answer is modelled as an unknown acceleration acting on each axis
/// independently with spectral intensity @p intensity_mps3. Integrating that
/// acceleration twice gives, per axis:
///
///     Q_axis = q * [[dt^3 / 3, dt^2 / 2],
///                   [dt^2 / 2, dt      ]]
///
/// The off-diagonal term is the point of the model, not a detail: an unmodelled
/// acceleration corrupts position and velocity together, and a diagonal Q would
/// assert they go wrong independently -- costing the filter its ability to correct
/// velocity from a position measurement.
///
/// The continuous model is used rather than the discrete piecewise-constant one
/// because it is exactly additive under subdivision: one 0.2 s prediction gives the
/// same covariance as two 0.1 s predictions. The discrete model differs by a factor
/// of 1.6 on that comparison, and ADR-001 drives one update per measurement
/// timestamp, so the interval varies with missed detections and with sensor rate.
/// See ADR-010.
///
/// @param dt_s Prediction interval in seconds. Must be strictly positive.
/// @param intensity_mps3 Acceleration noise intensity q, in m^2/s^3. Must be
///        non-negative; a negative value would produce a matrix that is not a
///        covariance, and the filter would diverge without raising anything.
/// @return A 4x4 symmetric positive-definite matrix.
/// @throws std::invalid_argument on a non-positive dt_s or a negative intensity.
[[nodiscard]] core::StateMatrix process_noise_cv(double dt_s, double intensity_mps3);

} // namespace mstt::tracking
