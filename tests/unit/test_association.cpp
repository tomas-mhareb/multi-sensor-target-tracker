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
