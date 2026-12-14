#pragma once

#include <Eigen/Dense>

#include <utility>
#include <vector>

/// Gating and global nearest-neighbour data association (V0.5).
///
/// The C++ counterpart of python/mstt/tracking/association.py, verified against the
/// same golden vectors from both sides (ADR-008). See ADR-015 for why the assignment
/// is solved globally rather than greedily, and for the two consequences that shape
/// this interface: the optimal assignment is not unique while the optimal cost is,
/// and gated-out pairs are priced with a finite sentinel rather than excluded.
namespace mstt::tracking {

/// Degrees of freedom of the gating statistic: one per measured dimension.
inline constexpr int kGateDof = 2;

/// Probability that a correct measurement falls inside its own track's gate.
///
/// Lowering this tightens the gate, rejecting more clutter but also discarding real
/// detections whose noise happened to be large -- and a track that stops being fed
/// diverges, after which its gate is in the wrong place and it never recovers.
inline constexpr double kDefaultGateProbability = 0.99;

/// Sentinel for a track or measurement that received no partner.
inline constexpr int kUnassigned = -1;

/// Negative log-likelihood cost of every track-measurement pairing (V0.7).
///
/// `cost(i, j) = nis(i, j) + ln|S_i|`
///
/// **Why the second term exists.** Minimising the NIS alone -- V0.5's choice, recorded
/// in ADR-015 -- compares Mahalanobis distances measured with different rulers. A
/// freshly initiated track carries the full velocity prior, so its `S` is wide and its
/// NIS is small *however wrong its prediction*, and global nearest neighbour hands it
/// the measurement. ADR-017 measured the consequence: the newcomer confirms on
/// detections belonging to a mature track, which then starves and is deleted.
///
/// Under a Gaussian likelihood the quantity to minimise is
/// `-ln p = (nis + ln|S|)/2 + ln 2pi`. The constant is identical for every pair, so it
/// shifts every assignment's total equally and cannot change which is cheapest;
/// dropping it and scaling by two gives the expression above. The `ln|S|` term charges
/// a track for the area of its own uncertainty ellipse, which is exactly the advantage
/// the NIS handed out free.
///
/// **Whether `ln|S|` is per-track or per-pair depends on the sensor model, and in this
/// engine it is per-pair.** The textbook derivation takes `R` as a fixed sensor
/// covariance, making `S = H P H' + R` a property of the track alone and `ln|S|`
/// constant along each row. That is not this engine. ADR-004 feeds the filter
/// *converted* radar measurements, whose covariance is the polar `R` sandwiched with
/// the conversion Jacobian: `|R_xy| = r^2 sigma_r^2 sigma_theta^2`, a function of the
/// measurement's own range. Measured over the shipped scenarios, `ln|R|` spans 0.478 on
/// `G_single_clean`, 2.963 on `C_multi_target` and **19.447 on** `F_false_alarms`,
/// where clutter is uniform in range across the radar's full reach -- against a gate of
/// 18.421 at p = 0.9999. On the scenario ADR-017 was diagnosed on, the spread in
/// `ln|R|` alone exceeds the whole gate, so collapsing it to one value per track would
/// be a larger error than the one this function exists to fix.
///
/// @param nis_values `(tracks, measurements)` squared Mahalanobis distances.
/// @param log_determinants `ln|S|`. A single column is one value per track, broadcast
///        along the row, which is correct for a sensor whose `R` does not vary -- an
///        `Eigen::VectorXd` converts to exactly that. Otherwise `(tracks,
///        measurements)`, one value per pair, which a converted measurement requires.
/// @return `(tracks, measurements)` costs. **Not** necessarily non-negative: `ln|S|` is
///         negative whenever the uncertainty ellipse is under one squared unit of area,
///         so nothing downstream may assume a sign.
/// @throws std::invalid_argument if the shapes disagree or either input is not finite.
[[nodiscard]] Eigen::MatrixXd association_cost(const Eigen::MatrixXd& nis_values,
                                               const Eigen::MatrixXd& log_determinants);

/// Squared Mahalanobis distance a measurement must fall under to be admissible.
///
/// One-sided: a measurement agreeing with the prediction better than expected is not
/// suspicious, so only the upper tail gates.
///
/// The degrees of freedom are the measurement's dimension, because the NIS of a
/// correct measurement is chi-squared with that many. Two for a converted radar
/// position; **one for a camera's pixel column (V0.9)**. Gating a column against the
/// two-dimensional threshold would be a looser gate than configured: at p = 0.999 it
/// is 13.82 where the right value is 10.83, which admits a correct measurement with
/// probability 0.99980 rather than 0.999.
///
/// Two degrees of freedom have the closed form `-2 ln(1 - p)`, unchanged since V0.5.
/// One degree of freedom is the square of a standard normal, so `F(x) = erf(sqrt(x/2))`
/// and the quantile is found by bisecting it -- the same method and the same 200
/// halvings as python/mstt/tracking/kalman.py, using the standard library's erf on
/// both sides.
///
/// @throws std::invalid_argument if the probability does not lie in (0, 1), or if the
///         degrees of freedom are not 1 or 2.
[[nodiscard]] double gate_threshold(double probability = kDefaultGateProbability,
                                    int degrees_of_freedom = kGateDof);

/// A cost matrix with its admissibility mask.
struct GatedCosts {
    /// Inadmissible entries replaced by a finite sentinel, never infinity: the solver
    /// adds and subtracts matrix entries, and two infinities meeting produce a NaN
    /// that propagates silently.
    Eigen::MatrixXd cost;

    /// Kept alongside, so a pair the solver was forced into can be discarded after
    /// the fact rather than trusted.
    Eigen::Array<bool, Eigen::Dynamic, Eigen::Dynamic> admissible;
};

/// Turn a table of NIS values into a cost matrix plus an admissibility mask.
///
/// The sentinel is derived from the matrix, and the margin is load-bearing. Any
/// value above the gate looks sufficient -- swapping a sentinel for an admissible
/// pair appears to reduce the total -- but that compares one position at a time where
/// two assignments differ in several at once. The golden case "sentinel_pressure"
/// records a matrix where a sentinel of gate + 1 makes the solver abandon a track
/// holding an admissible measurement, because dropping it buys two cheaper pairs
/// elsewhere.
///
/// **The margin, derived.** The solver fills every row, so every assignment selects
/// exactly `k = min(rows, columns)` entries; one using `s` of them on sentinels costs
/// at most `s * sentinel + (k - s) * c_max` and at least
/// `s * sentinel + (k - s) * c_min`, where `c_max` and `c_min` bound the *admissible*
/// costs. Requiring an assignment with `s` sentinels to beat every assignment with
/// `s + 1`, for every `s`, reduces to `sentinel > k * (c_max - c_min) + c_min`, which
/// `max(c_max, 0) + (k + 1) * span + 1` satisfies for any finite cost matrix.
///
/// V0.5 used `threshold * (k + 1) + 1`, taking the gate as an upper bound on admissible
/// costs. Correct while cost and gating statistic were one quantity, and wrong the
/// moment they are not: the threshold bounds the NIS and says nothing whatever about
/// `nis + ln|S|`. Keeping `threshold` as a floor under `span` costs nothing -- the
/// sentinel need only be large enough -- and makes the two agree exactly when the cost
/// is the NIS, which is why V0.5's golden vectors still hold.
///
/// @param nis_values The gating statistic, and the only thing gated on. The gate is a
///        chi-squared test, so adding anything to the statistic would invalidate the
///        distribution the threshold came from.
/// @param threshold Gate.
/// @param cost_values The quantity to minimise, when it differs from the gating
///        statistic. See association_cost.
/// @throws std::invalid_argument if the shapes disagree or a cost is not finite.
[[nodiscard]] GatedCosts gated_cost_matrix(const Eigen::MatrixXd& nis_values, double threshold,
                                           const Eigen::MatrixXd& cost_values);

/// Overload minimising the gating statistic itself, as V0.5 and V0.6 did.
[[nodiscard]] GatedCosts gated_cost_matrix(const Eigen::MatrixXd& nis_values, double threshold);

/// The outcome of associating measurements with tracks.
struct Assignment {
    /// `(track_index, measurement_index)`, ascending by track. Each index appears at
    /// most once on either side.
    std::vector<std::pair<int, int>> pairs;

    /// Tracks that got nothing: a missed detection, or every candidate gated out.
    std::vector<int> unassigned_tracks;

    /// Measurements belonging to no track: clutter, or a new target. V0.5 cannot tell
    /// those apart; track initiation is V0.6.
    std::vector<int> unassigned_measurements;

    /// Summed cost of the chosen pairs. **The one number that is well defined even
    /// when the assignment is not**, which is why the cross-language vectors compare
    /// it rather than the pairing.
    double total_cost = 0.0;

    /// Measurement assigned to a track, or kUnassigned.
    [[nodiscard]] int measurement_for(int track_index) const;
};

/// Minimum-cost one-to-one assignment of rows to columns.
///
/// The Hungarian algorithm in its shortest-augmenting-path form, O(n^2 m). Rows are
/// placed one at a time, each routed to a free column along the cheapest augmenting
/// path, with dual potentials maintained so every reduced cost stays non-negative.
/// When the last row is placed the assignment is optimal, and the potentials are the
/// certificate.
///
/// @param cost Finite throughout. Use gated_cost_matrix to build it.
/// @return `(assignment, total)`; `assignment[i]` is the column given to row `i`, or
///         kUnassigned when there are more rows than columns and that row lost.
/// @throws std::invalid_argument if any entry is not finite.
[[nodiscard]] std::pair<std::vector<int>, double> solve_assignment(const Eigen::MatrixXd& cost);

/// Gate on the NIS, then globally assign on the cost.
///
/// Pairs whose NIS exceeded the gate are dropped even though the solver placed them:
/// the solver must assign every row it can, and being the least-bad option is not
/// evidence. `total_cost` sums the quantity minimised, so it is the cost and not the
/// NIS when the two differ.
[[nodiscard]] Assignment associate(const Eigen::MatrixXd& nis_values, double threshold,
                                   const Eigen::MatrixXd& cost_values);

/// Overload minimising the gating statistic itself, as V0.5 and V0.6 did.
[[nodiscard]] Assignment associate(const Eigen::MatrixXd& nis_values, double threshold);

/// Overload using the default gate.
[[nodiscard]] Assignment associate(const Eigen::MatrixXd& nis_values);

} // namespace mstt::tracking
