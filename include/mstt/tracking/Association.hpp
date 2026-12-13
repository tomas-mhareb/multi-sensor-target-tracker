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

/// Squared Mahalanobis distance a measurement must fall under to be admissible.
///
/// One-sided: a measurement agreeing with the prediction better than expected is not
/// suspicious, so only the upper tail gates.
///
/// For two degrees of freedom the chi-squared quantile is closed form,
/// `-2 ln(1 - p)`, so unlike the Python reference -- which supports any even number
/// of degrees of freedom for the four-dimensional NEES statistic and bisects a series
/// to get there -- no iteration is needed here. The engine only ever gates a
/// two-dimensional position measurement.
///
/// @throws std::invalid_argument if the probability does not lie in (0, 1).
[[nodiscard]] double gate_threshold(double probability = kDefaultGateProbability);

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
/// The sentinel is scaled by the matrix's size, and the margin is load-bearing. Any
/// value above the gate looks sufficient -- swapping a sentinel for an admissible
/// pair appears to reduce the total -- but that compares one position at a time where
/// two assignments differ in several at once. The golden case "sentinel_pressure"
/// records a matrix where a sentinel of gate + 1 makes the solver abandon a track
/// holding an admissible measurement, because dropping it buys two cheaper pairs
/// elsewhere.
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

/// Gate, then globally assign.
///
/// Pairs whose cost exceeded the gate are dropped even though the solver placed them:
/// the solver must assign every row it can, and being the least-bad option is not
/// evidence.
[[nodiscard]] Assignment associate(const Eigen::MatrixXd& nis_values, double threshold);

/// Overload using the default gate.
[[nodiscard]] Assignment associate(const Eigen::MatrixXd& nis_values);

} // namespace mstt::tracking
