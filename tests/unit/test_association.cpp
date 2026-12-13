#include "mstt/tracking/Association.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <set>
#include <vector>

// Independent assertion of the same properties the Python suite checks, rather than a
// translation of it. The golden vectors prove the two implementations agree; two
// implementations can agree and both be wrong, which is why each side also states
// what it believes on its own.
//
// As in Python, the solver is checked against brute force: every permutation, for
// matrices small enough to enumerate. Exhaustive enumeration establishes that an
// answer is optimal, where a second library would only establish that two
// implementations concur.

namespace {

using mstt::tracking::associate;
using mstt::tracking::association_cost;
using mstt::tracking::gate_threshold;
using mstt::tracking::gated_cost_matrix;
using mstt::tracking::kUnassigned;
using mstt::tracking::solve_assignment;

constexpr double kTight = 1e-12;

double brute_force(const Eigen::MatrixXd& cost) {
    const auto rows = static_cast<int>(cost.rows());
    const auto columns = static_cast<int>(cost.cols());
    if (rows == 0 || columns == 0) {
        return 0.0;
    }

    const int smaller = std::min(rows, columns);
    const int larger = std::max(rows, columns);
    std::vector<int> order(static_cast<std::size_t>(larger));
    std::iota(order.begin(), order.end(), 0);

    double best = std::numeric_limits<double>::infinity();
    // Permuting the larger axis and taking its first `smaller` entries enumerates
    // every partial assignment, with repeats that cost time and not correctness.
    do {
        double total = 0.0;
        for (int index = 0; index < smaller; ++index) {
            const int other = order[static_cast<std::size_t>(index)];
            total += rows <= columns ? cost(index, other) : cost(other, index);
        }
        best = std::min(best, total);
    } while (std::next_permutation(order.begin(), order.end()));
    return best;
}

Eigen::MatrixXd make(std::initializer_list<std::initializer_list<double>> values) {
    const auto rows = static_cast<Eigen::Index>(values.size());
    const auto columns = static_cast<Eigen::Index>(values.begin()->size());
    Eigen::MatrixXd matrix(rows, columns);
    Eigen::Index row = 0;
    for (const auto& line : values) {
        Eigen::Index column = 0;
        for (const double value : line) {
            matrix(row, column++) = value;
        }
        ++row;
    }
    return matrix;
}

} // namespace

TEST(GateThreshold, MatchesPublishedChiSquaredValues) {
    EXPECT_NEAR(gate_threshold(0.95), 5.9915, 1e-4);
    EXPECT_NEAR(gate_threshold(0.99), 9.2103, 1e-4);
    EXPECT_NEAR(gate_threshold(0.999), 13.8155, 1e-4);
}

TEST(GateThreshold, DefaultsToNinetyNinePercent) {
    EXPECT_NEAR(gate_threshold(), gate_threshold(0.99), kTight);
}

TEST(GateThreshold, IsMonotonic) {
    EXPECT_LT(gate_threshold(0.90), gate_threshold(0.99));
    EXPECT_LT(gate_threshold(0.99), gate_threshold(0.999));
}

TEST(GateThreshold, RejectsAProbabilityOutsideTheOpenUnitInterval) {
    EXPECT_THROW(static_cast<void>(gate_threshold(0.0)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(gate_threshold(1.0)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(gate_threshold(-0.5)), std::invalid_argument);
}

TEST(GatedCostMatrix, ReplacesInadmissibleEntriesWithAFiniteSentinel) {
    // Finite, not infinite: the solver adds and subtracts matrix entries, and two
    // infinities meeting produce a NaN that propagates silently.
    const auto gated = gated_cost_matrix(make({{1.0, 100.0}, {100.0, 2.0}}), 9.21);

    EXPECT_TRUE(gated.cost.allFinite());
    EXPECT_TRUE(gated.admissible(0, 0));
    EXPECT_FALSE(gated.admissible(0, 1));
    EXPECT_GT(gated.cost(0, 1), 9.21);
}

TEST(GatedCostMatrix, TheSentinelScalesWithTheMatrixSize) {
    // The margin is load-bearing; see the golden case "sentinel_pressure". A sentinel
    // only just above the gate lets the solver abandon a track that has an admissible
    // measurement, because dropping it buys cheaper pairs elsewhere.
    const double threshold = 9.2103;
    const auto small = gated_cost_matrix(Eigen::MatrixXd::Constant(2, 2, 1e6), threshold);
    const auto large = gated_cost_matrix(Eigen::MatrixXd::Constant(6, 6, 1e6), threshold);

    EXPECT_GT(large.cost(0, 0), small.cost(0, 0));
    EXPECT_GT(small.cost(0, 0), 2.0 * threshold);
    EXPECT_GT(large.cost(0, 0), 6.0 * threshold);
}

TEST(SolveAssignment, TheCaseGreedyNearestNeighbourGetsWrong) {
    // Row 0's cheapest column is 0, at 1. Taking it forces row 1 onto column 1 at 9,
    // for 10. Conceding row 0 its second choice costs 2 and frees column 0 for 2, for
    // 4. Greedy cannot see this because it commits before looking. ADR-015.
    const auto [assignment, total] = solve_assignment(make({{1.0, 2.0}, {2.0, 9.0}}));

    EXPECT_NEAR(total, 4.0, kTight);
    ASSERT_EQ(assignment.size(), 2U);
    EXPECT_EQ(assignment[0], 1);
    EXPECT_EQ(assignment[1], 0);
}

TEST(SolveAssignment, MatchesBruteForceOnSquareMatrices) {
    std::mt19937 generator(20260915);
    std::uniform_real_distribution<double> values(0.0, 50.0);

    for (int trial = 0; trial < 40; ++trial) {
        const auto size = static_cast<Eigen::Index>(1 + trial % 6);
        Eigen::MatrixXd cost(size, size);
        for (Eigen::Index row = 0; row < size; ++row) {
            for (Eigen::Index column = 0; column < size; ++column) {
                cost(row, column) = values(generator);
            }
        }

        const auto [assignment, total] = solve_assignment(cost);
        EXPECT_NEAR(total, brute_force(cost), 1e-9) << "trial " << trial;
    }
}

TEST(SolveAssignment, MatchesBruteForceOnRectangularMatrices) {
    // Both orientations. More measurements than tracks is the ordinary case with
    // clutter present; more tracks than measurements happens whenever the radar
    // misses.
    std::mt19937 generator(981);
    std::uniform_real_distribution<double> values(0.0, 50.0);
    std::uniform_int_distribution<int> sizes(1, 5);

    for (int trial = 0; trial < 40; ++trial) {
        const auto rows = static_cast<Eigen::Index>(sizes(generator));
        const auto columns = static_cast<Eigen::Index>(sizes(generator));
        Eigen::MatrixXd cost(rows, columns);
        for (Eigen::Index row = 0; row < rows; ++row) {
            for (Eigen::Index column = 0; column < columns; ++column) {
                cost(row, column) = values(generator);
            }
        }

        const auto [assignment, total] = solve_assignment(cost);
        EXPECT_NEAR(total, brute_force(cost), 1e-9) << "trial " << trial;

        const auto placed = static_cast<Eigen::Index>(
            std::count_if(assignment.begin(), assignment.end(),
                          [](const int value) { return value != kUnassigned; }));
        EXPECT_EQ(placed, std::min(rows, columns));
    }
}

TEST(SolveAssignment, UsesEveryIndexAtMostOnce) {
    // The one-to-one constraint, which is the physical content of the model: a target
    // produces at most one detection per scan.
    std::mt19937 generator(7);
    std::uniform_real_distribution<double> values(0.0, 50.0);
    Eigen::MatrixXd cost(6, 6);
    for (Eigen::Index row = 0; row < 6; ++row) {
        for (Eigen::Index column = 0; column < 6; ++column) {
            cost(row, column) = values(generator);
        }
    }

    const auto [assignment, total] = solve_assignment(cost);
    std::set<int> taken;
    for (const int column : assignment) {
        if (column != kUnassigned) {
            EXPECT_TRUE(taken.insert(column).second) << "column " << column << " reused";
        }
    }
}

TEST(SolveAssignment, TiedCostsStillGiveTheOptimalTotal) {
    // The optimal assignment is not unique when costs tie; the optimal cost is. This
    // is why the cross-language vectors compare cost rather than pairings.
    const auto [assignment, total] = solve_assignment(Eigen::MatrixXd::Ones(4, 4));

    EXPECT_NEAR(total, 4.0, kTight);
    std::vector<int> sorted = assignment;
    std::sort(sorted.begin(), sorted.end());
    EXPECT_EQ(sorted, (std::vector<int>{0, 1, 2, 3}));
}

TEST(SolveAssignment, IsDeterministic) {
    // SYS-003 applies to the tracker as well as to the simulator.
    std::mt19937 generator(99);
    std::uniform_real_distribution<double> values(0.0, 50.0);
    Eigen::MatrixXd cost(5, 5);
    for (Eigen::Index row = 0; row < 5; ++row) {
        for (Eigen::Index column = 0; column < 5; ++column) {
            cost(row, column) = values(generator);
        }
    }

    EXPECT_EQ(solve_assignment(cost).first, solve_assignment(cost).first);
}

TEST(SolveAssignment, HandlesEmptyInputs) {
    // A scan in which the radar detected nothing, or a tracker holding no tracks.
    // Both ordinary, and neither should need a special case at the call site.
    EXPECT_TRUE(solve_assignment(Eigen::MatrixXd(0, 0)).first.empty());
    EXPECT_TRUE(solve_assignment(Eigen::MatrixXd(0, 3)).first.empty());

    const auto [assignment, total] = solve_assignment(Eigen::MatrixXd(3, 0));
    EXPECT_EQ(assignment, (std::vector<int>{kUnassigned, kUnassigned, kUnassigned}));
    EXPECT_NEAR(total, 0.0, kTight);
}

TEST(SolveAssignment, RejectsNonFiniteCostsRatherThanProducingNaN) {
    Eigen::MatrixXd cost = make({{1.0, 2.0}, {3.0, 4.0}});
    cost(0, 1) = std::numeric_limits<double>::infinity();

    EXPECT_THROW(static_cast<void>(solve_assignment(cost)), std::invalid_argument);
}

TEST(SolveAssignment, HandlesASingleCell) {
    const auto [assignment, total] = solve_assignment(make({{3.5}}));

    EXPECT_EQ(assignment, (std::vector<int>{0}));
    EXPECT_NEAR(total, 3.5, kTight);
}

TEST(Associate, PairsEachTrackWithItsOwnMeasurement) {
    const auto result = associate(make({{0.5, 30.0}, {30.0, 0.8}}));

    ASSERT_EQ(result.pairs.size(), 2U);
    EXPECT_EQ(result.pairs[0], std::make_pair(0, 0));
    EXPECT_EQ(result.pairs[1], std::make_pair(1, 1));
    EXPECT_TRUE(result.unassigned_tracks.empty());
    EXPECT_NEAR(result.total_cost, 1.3, kTight);
}

TEST(Associate, LeavesAMeasurementOutsideEveryGateUnassigned) {
    // Clutter, or a new target. V0.5 cannot tell those apart; initiation is V0.6.
    const auto result = associate(make({{0.5, 500.0}}));

    ASSERT_EQ(result.pairs.size(), 1U);
    EXPECT_EQ(result.unassigned_measurements, (std::vector<int>{1}));
}

TEST(Associate, DiscardsAPairTheSolverWasForcedInto) {
    // The solver must place every row it can, so it returns a pair here. That pair is
    // not evidence of anything.
    const auto result = associate(make({{500.0, 600.0}}));

    EXPECT_TRUE(result.pairs.empty());
    EXPECT_EQ(result.unassigned_tracks, (std::vector<int>{0}));
    EXPECT_EQ(result.unassigned_measurements, (std::vector<int>{0, 1}));
    EXPECT_NEAR(result.total_cost, 0.0, kTight);
}

TEST(Associate, GatingChangesTheAnswerTheSolverWouldOtherwiseGive) {
    const Eigen::MatrixXd nis = make({{1.0, 2.0}, {400.0, 500.0}});

    const auto ungated = solve_assignment(nis).first;
    const auto gated = associate(nis);

    EXPECT_EQ(ungated, (std::vector<int>{1, 0})) << "ungated, the solver assigns both rows";
    ASSERT_EQ(gated.pairs.size(), 1U);
    EXPECT_EQ(gated.pairs[0], std::make_pair(0, 0));
    EXPECT_EQ(gated.unassigned_tracks, (std::vector<int>{1}));
}

TEST(Associate, TheCrossingCaseInMiniature) {
    // Scenario D, reduced to the one scan that matters. Track 0 is marginally closer
    // to both measurements, so a greedy pass takes measurement 0 and leaves track 1
    // with 9.0, totalling 9.2. The global solution swaps them for 2.3. At a crossing
    // that is the difference between two tracks following their own targets and two
    // swapping identities.
    const auto result = associate(make({{0.2, 2.0}, {0.3, 9.0}}));

    ASSERT_EQ(result.pairs.size(), 2U);
    EXPECT_EQ(result.pairs[0], std::make_pair(0, 1));
    EXPECT_EQ(result.pairs[1], std::make_pair(1, 0));
    EXPECT_NEAR(result.total_cost, 2.3, 1e-9);
}

TEST(Associate, MeasurementForReportsUnassignedRatherThanThrowing) {
    const auto result = associate(make({{0.5, 500.0}, {500.0, 500.0}}));

    EXPECT_EQ(result.measurement_for(0), 0);
    EXPECT_EQ(result.measurement_for(1), kUnassigned);
}

TEST(Associate, HandlesAScanWithNoTracks) {
    const auto result = associate(Eigen::MatrixXd(0, 3));

    EXPECT_TRUE(result.pairs.empty());
    EXPECT_TRUE(result.unassigned_tracks.empty());
    EXPECT_EQ(result.unassigned_measurements, (std::vector<int>{0, 1, 2}));
}

TEST(Associate, TotalCostSumsTheChosenPairsAndNotTheSentinels) {
    const auto result = associate(make({{0.5, 1000.0}, {1000.0, 1.5}}));

    EXPECT_NEAR(result.total_cost, 2.0, kTight);
    EXPECT_TRUE(std::isfinite(result.total_cost));
}

TEST(Associate, NoSurvivingPairExceedsItsGate) {
    const double threshold = 5.0;
    const Eigen::MatrixXd nis = make({{1.0, 6.0, 20.0}, {7.0, 2.0, 30.0}});

    for (const auto& [track, measurement] : associate(nis, threshold).pairs) {
        EXPECT_LE(nis(track, measurement), threshold);
    }
}

// ------------------------------------------ the association cost (V0.7, ADR-018)

namespace {

/// The two tracks of ADR-017, reduced to the one scan that decides the outcome.
///
/// A mature track knows its target's position to about 2 m per axis. A track initiated
/// one scan ago still carries the full 20 m/s velocity prior, so its position
/// uncertainty is an order of magnitude wider. One measurement arrives, 6 m from the
/// mature track's prediction -- inside its gate, but only just -- and 15 m from the
/// fresh track's, which is simply wrong.
const double kMatureLogDet = std::log(4.0 * 4.0);
const double kFreshLogDet = std::log(400.0 * 400.0);

Eigen::MatrixXd outbid_nis() { return make({{9.0}, {0.5625}}); }

Eigen::VectorXd priced() {
    Eigen::VectorXd determinants(2);
    determinants << kMatureLogDet, kFreshLogDet;
    return determinants;
}

} // namespace

TEST(AssociationCost, AddsEachTracksOwnLogDeterminant) {
    Eigen::VectorXd determinants(2);
    determinants << 0.5, -0.5;

    const Eigen::MatrixXd cost = association_cost(make({{1.0, 2.0}, {3.0, 4.0}}), determinants);

    EXPECT_NEAR(cost(0, 0), 1.5, kTight);
    EXPECT_NEAR(cost(0, 1), 2.5, kTight);
    EXPECT_NEAR(cost(1, 0), 2.5, kTight);
    EXPECT_NEAR(cost(1, 1), 3.5, kTight);
}

TEST(AssociationCost, BroadcastsASingleColumnAlongEachRow) {
    // The per-track form, correct only for a sensor whose R is fixed. Constant along a
    // row, so it cancels when one track competes with itself across measurements and
    // does not cancel when two tracks compete for one measurement -- the case ADR-017
    // is about. **This engine does not use this form**: ADR-004's converted measurement
    // makes |R_xy| proportional to the square of the measurement's range, so the
    // tracker passes a full matrix. Kept because it is the textbook form, and an
    // Eigen::VectorXd converts straight to it.
    Eigen::VectorXd determinants(2);
    determinants << 7.0, -3.0;

    const Eigen::MatrixXd cost = association_cost(Eigen::MatrixXd::Zero(2, 4), determinants);

    EXPECT_TRUE(cost.row(0).isApproxToConstant(7.0));
    EXPECT_TRUE(cost.row(1).isApproxToConstant(-3.0));
}

TEST(AssociationCost, ChargesPerPairWhenGivenAFullMatrix) {
    // What the tracker actually passes, because S = H P H' + R_j depends on the
    // measurement through R_j as well as on the track through P.
    const Eigen::MatrixXd cost =
        association_cost(Eigen::MatrixXd::Zero(2, 2), make({{1.0, 2.0}, {3.0, 4.0}}));

    EXPECT_NEAR(cost(0, 0), 1.0, kTight);
    EXPECT_NEAR(cost(0, 1), 2.0, kTight);
    EXPECT_NEAR(cost(1, 0), 3.0, kTight);
    EXPECT_NEAR(cost(1, 1), 4.0, kTight);
}

TEST(Associate, APerPairDeterminantDecidesBetweenTwoEquallyLikelyMeasurements) {
    // Two measurements at the same Mahalanobis distance from one track. Only their own
    // precision separates them, and the near one -- a smaller converted covariance --
    // is the more probable origin. sigma_r = 2 m, sigma_theta = 1 degree.
    // std::acos(-1.0) rather than M_PI, which is POSIX and not guaranteed under
    // -std=c++17: exactly the portability class that broke the first Linux build.
    const double degree = std::acos(-1.0) / 180.0;
    const double factor = std::log(2.0 * 2.0 * degree * degree);
    const double near = 2.0 * std::log(10.0) + factor;
    const double far = 2.0 * std::log(900.0) + factor;
    const Eigen::MatrixXd nis = make({{2.0, 2.0}});

    const auto result =
        associate(nis, gate_threshold(), association_cost(nis, make({{near, far}})));

    EXPECT_EQ(result.measurement_for(0), 0) << "the precise measurement should win";
}

TEST(AssociationCost, RejectsAPerPairMatrixOfTheWrongWidth) {
    EXPECT_THROW(static_cast<void>(association_cost(Eigen::MatrixXd::Zero(2, 3),
                                                    Eigen::MatrixXd::Zero(2, 4))),
                 std::invalid_argument);
}

TEST(AssociationCost, IsNegativeWhenTheUncertaintyEllipseIsSmall) {
    // ln|S| is negative whenever |S| < 1, so the cost matrix is not sign-constrained
    // and nothing downstream may assume that it is.
    Eigen::VectorXd determinants(1);
    determinants << std::log(0.01);

    EXPECT_LT(association_cost(Eigen::MatrixXd::Zero(1, 1), determinants)(0, 0), 0.0);
}

TEST(AssociationCost, RejectsAMismatchedNumberOfDeterminants) {
    EXPECT_THROW(static_cast<void>(association_cost(Eigen::MatrixXd::Zero(3, 2),
                                                    Eigen::VectorXd::Zero(2))),
                 std::invalid_argument);
}

TEST(AssociationCost, AcceptsASquareMatrixAsPerPairRatherThanPerTrack) {
    // The one shape that could be read either way is a single column, and there the
    // two readings coincide. A 2x2 is unambiguously per-pair, and reading it as
    // per-track would silently use column 0 for both measurements.
    const Eigen::MatrixXd cost =
        association_cost(Eigen::MatrixXd::Zero(2, 2), make({{1.0, 100.0}, {2.0, 200.0}}));

    EXPECT_NEAR(cost(0, 1), 100.0, kTight);
    EXPECT_NEAR(cost(1, 1), 200.0, kTight);
}

TEST(AssociationCost, RejectsNonFiniteInput) {
    Eigen::VectorXd singular(1);
    singular << std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(static_cast<void>(association_cost(Eigen::MatrixXd::Zero(1, 1), singular)),
                 std::invalid_argument);

    Eigen::MatrixXd infinite = Eigen::MatrixXd::Zero(1, 1);
    infinite(0, 0) = std::numeric_limits<double>::infinity();
    EXPECT_THROW(static_cast<void>(association_cost(infinite, Eigen::VectorXd::Zero(1))),
                 std::invalid_argument);
}

TEST(Associate, OnTheNisAloneAFreshTrackOutbidsAMatureOne) {
    // ADR-017's defect, asserted rather than inferred from a log. The fresh track's
    // prediction is wrong by 15 m and the mature track's by 6 m, and the fresh track
    // still wins -- 0.5625 against 9.0 -- because its covariance is wide enough to
    // make any innovation look small.
    const Eigen::MatrixXd nis = outbid_nis();
    ASSERT_LT(nis(0, 0), gate_threshold()) << "the mature track's gate must admit it";

    const auto result = associate(nis);

    EXPECT_EQ(result.measurement_for(1), 0);
    EXPECT_EQ(result.measurement_for(0), kUnassigned);
}

TEST(Associate, PricingATracksOwnUncertaintyReturnsTheMeasurementToTheMatureTrack) {
    // ADR-018's fix, on exactly the data above, changing only the cost. The fresh
    // track pays ln(400 * 400) = 11.98 against the incumbent's ln(4 * 4) = 2.77, and
    // the newcomer's 9.44-unit head start on the NIS is more than paid back.
    const Eigen::MatrixXd nis = outbid_nis();
    const Eigen::MatrixXd cost = association_cost(nis, priced());
    EXPECT_NEAR(cost(0, 0), 11.7726, 1e-4);
    EXPECT_NEAR(cost(1, 0), 12.5454, 1e-4);

    const auto result = associate(nis, gate_threshold(), cost);

    EXPECT_EQ(result.measurement_for(0), 0);
    EXPECT_EQ(result.measurement_for(1), kUnassigned);
    EXPECT_NEAR(result.total_cost, 11.7726, 1e-4);
}

TEST(Associate, TheGateStillTestsTheNisAndNotTheCost) {
    // A chi-squared threshold applies to a chi-squared statistic. ln|S| would make a
    // pair admissible on a quantity whose distribution the threshold knows nothing
    // about, so a cheap cost must not rescue an ungateable pair.
    const auto result = associate(make({{1000.0}}), gate_threshold(), make({{-50.0}}));

    EXPECT_TRUE(result.pairs.empty());
    EXPECT_EQ(result.unassigned_tracks, std::vector<int>{0});
    EXPECT_EQ(result.unassigned_measurements, std::vector<int>{0});
}

TEST(Associate, ACheapCostCannotRescueTheGatedPairEvenWhenItIsTheCheapestEntry) {
    const auto result = associate(make({{1000.0, 5.0}, {5.0, 1000.0}}), gate_threshold(),
                                  make({{-99.0, 1.0}, {1.0, 2.0}}));

    const std::vector<std::pair<int, int>> expected{{0, 1}, {1, 0}};
    EXPECT_EQ(result.pairs, expected);
}

TEST(Associate, TotalCostSumsTheQuantityMinimisedRatherThanTheGatingStatistic) {
    const auto result = associate(make({{0.5, 1000.0}, {1000.0, 1.5}}), gate_threshold(),
                                  make({{10.0, -1.0}, {-1.0, 20.0}}));

    const std::vector<std::pair<int, int>> expected{{0, 0}, {1, 1}};
    EXPECT_EQ(result.pairs, expected);
    EXPECT_NEAR(result.total_cost, 30.0, kTight);
}

TEST(GatedCostMatrix, RejectsACostMatrixOfTheWrongShape) {
    EXPECT_THROW(static_cast<void>(gated_cost_matrix(Eigen::MatrixXd::Zero(2, 3), 9.21,
                                                     Eigen::MatrixXd::Zero(3, 2))),
                 std::invalid_argument);
}

TEST(GatedCostMatrix, RejectsANonFiniteCostMatrix) {
    Eigen::MatrixXd infinite = Eigen::MatrixXd::Zero(1, 1);
    infinite(0, 0) = std::numeric_limits<double>::infinity();

    EXPECT_THROW(
        static_cast<void>(gated_cost_matrix(Eigen::MatrixXd::Zero(1, 1), 9.21, infinite)),
        std::invalid_argument);
}

TEST(GatedCostMatrix, EveryPairableTrackIsPairedForArbitrarySignedCosts) {
    // The sentinel invariant, re-verified for the case that broke V0.5's formula. That
    // one bounded admissible costs by the gate threshold, which is true of the NIS and
    // false of anything else. Here the costs are large, shifted, signed and unrelated
    // to the gating statistic, so a threshold-derived margin would let the solver
    // abandon a track that has an admissible measurement.
    std::mt19937 generator(20260915);
    std::uniform_real_distribution<double> statistic(0.0, 40.0);
    std::uniform_real_distribution<double> price(-500.0, 500.0);
    const double threshold = gate_threshold();

    for (int trial = 0; trial < 40; ++trial) {
        const auto rows = static_cast<Eigen::Index>(1 + (trial % 4));
        const auto columns = static_cast<Eigen::Index>(1 + ((trial / 4) % 4));
        Eigen::MatrixXd nis(rows, columns);
        Eigen::MatrixXd cost(rows, columns);
        for (Eigen::Index r = 0; r < rows; ++r) {
            for (Eigen::Index c = 0; c < columns; ++c) {
                nis(r, c) = statistic(generator);
                cost(r, c) = price(generator);
            }
        }

        const auto result = associate(nis, threshold, cost);

        // The largest matching on the admissible entries alone, by brute force.
        Eigen::MatrixXd pairable(rows, columns);
        for (Eigen::Index r = 0; r < rows; ++r) {
            for (Eigen::Index c = 0; c < columns; ++c) {
                pairable(r, c) = nis(r, c) <= threshold ? -1.0 : 0.0;
            }
        }
        const auto best = static_cast<std::size_t>(std::lround(-brute_force(pairable)));

        EXPECT_EQ(result.pairs.size(), best)
            << "trial " << trial << ": a track holding an admissible measurement was "
            << "abandoned, so the sentinel margin does not survive unbounded costs";
    }
}
