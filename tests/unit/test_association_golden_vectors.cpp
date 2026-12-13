#include "mstt/tracking/Association.hpp"

#include <gtest/gtest.h>

#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "support/CsvTable.hpp"

// The C++ half of ADR-008 for association. python/tests/test_association_golden_
// vectors.py asserts the reference still produces the committed file; this asserts
// the engine produces the same, and together they close the loop.
//
// Each case carries log_determinants, one ln|S| per track, from which the cost is
// rebuilt here rather than read from the file -- so the replay checks ADR-018's cost
// function and not only the solver downstream of it. Cases predating V0.7 carry
// zeros, which makes the cost identically the NIS.
//
// What is compared is governed by ADR-015. Total cost and pair count always, because
// both are invariant across equally optimal assignments; the pairing itself only for
// cases the generator marked as having a unique optimum. Comparing pairings
// everywhere would fail on correct code the moment two costs tied -- a symmetric
// geometry produces exact ties, so this is not hypothetical.

namespace {

using Csv = mstt::test::CsvTable;
using mstt::tracking::associate;
using mstt::tracking::association_cost;
using mstt::tracking::kUnassigned;

constexpr double kCrossLanguageTolerance = 1e-12;

const Csv& golden() {
    static const Csv table(std::string(MSTT_TEST_DATA_DIR) + "/golden/association.csv");
    return table;
}

std::vector<double> split_numbers(const std::string& field) {
    std::vector<double> values;
    std::istringstream stream(field);
    std::string piece;
    while (std::getline(stream, piece, ';')) {
        if (!piece.empty()) {
            values.push_back(std::stod(piece));
        }
    }
    return values;
}

std::vector<std::pair<int, int>> split_pairs(const std::string& field) {
    std::vector<std::pair<int, int>> pairs;
    std::istringstream stream(field);
    std::string piece;
    while (std::getline(stream, piece, ';')) {
        const std::size_t colon = piece.find(':');
        if (colon != std::string::npos) {
            pairs.emplace_back(std::stoi(piece.substr(0, colon)),
                               std::stoi(piece.substr(colon + 1)));
        }
    }
    return pairs;
}

Eigen::MatrixXd matrix_of(const std::map<std::string, std::string>& row) {
    const auto rows = static_cast<Eigen::Index>(Csv::number(row, "tracks"));
    const auto columns = static_cast<Eigen::Index>(Csv::number(row, "measurements"));
    Eigen::MatrixXd matrix(rows, columns);
    if (rows == 0 || columns == 0) {
        return matrix;
    }

    const std::vector<double> values = split_numbers(Csv::text(row, "nis"));
    EXPECT_EQ(values.size(), static_cast<std::size_t>(rows * columns))
        << "case " << Csv::text(row, "case");
    for (Eigen::Index r = 0; r < rows; ++r) {
        for (Eigen::Index c = 0; c < columns; ++c) {
            matrix(r, c) = values[static_cast<std::size_t>(r * columns + c)];
        }
    }
    return matrix;
}

/// Per track or per pair, folded by counting.
///
/// The column holds either `tracks` values or `tracks * measurements` of them; see the
/// generator's docstring for why both forms exist. Where the two readings are ambiguous
/// -- a single measurement, or a single track with one measurement -- they coincide, so
/// counting suffices. A single column is the per-track form as association_cost reads
/// it, so no separate flag has to be carried around.
Eigen::MatrixXd log_determinants_of(const std::map<std::string, std::string>& row) {
    const auto rows = static_cast<Eigen::Index>(Csv::number(row, "tracks"));
    const auto columns = static_cast<Eigen::Index>(Csv::number(row, "measurements"));
    const std::vector<double> values = split_numbers(Csv::text(row, "log_determinants"));

    if (values.size() == static_cast<std::size_t>(rows)) {
        Eigen::MatrixXd determinants(rows, 1);
        for (Eigen::Index r = 0; r < rows; ++r) {
            determinants(r, 0) = values[static_cast<std::size_t>(r)];
        }
        return determinants;
    }

    EXPECT_EQ(values.size(), static_cast<std::size_t>(rows * columns))
        << "case " << Csv::text(row, "case") << ": expected " << rows << " or "
        << rows * columns << " determinants";
    Eigen::MatrixXd determinants(rows, columns);
    for (Eigen::Index r = 0; r < rows; ++r) {
        for (Eigen::Index c = 0; c < columns; ++c) {
            determinants(r, c) = values[static_cast<std::size_t>(r * columns + c)];
        }
    }
    return determinants;
}

/// Gate on the NIS, minimise the cost rebuilt from the physical inputs.
mstt::tracking::Assignment replay(const std::map<std::string, std::string>& row) {
    const Eigen::MatrixXd nis = matrix_of(row);
    const double threshold = Csv::number(row, "gate_threshold");
    if (nis.size() == 0) {
        return associate(nis, threshold);
    }
    return associate(nis, threshold, association_cost(nis, log_determinants_of(row)));
}

} // namespace

TEST(AssociationGoldenVectors, TheFileIsPresentAndCoversEnoughCases) {
    ASSERT_GE(golden().size(), 12U) << "regenerate with "
                                       "scripts/generate_association_golden_vectors.py";
}

TEST(AssociationGoldenVectors, TheFileCoversBothTheUniqueAndTheTiedCase) {
    // A suite of only-unique cases would never exercise tie handling; a suite of
    // only-tied cases could not check a pairing at all.
    std::size_t unique = 0;
    for (const auto& row : golden().rows()) {
        if (Csv::number(row, "unique_optimum") > 0.5) {
            ++unique;
        }
    }

    EXPECT_GT(unique, 0U);
    EXPECT_LT(unique, golden().size());
}

TEST(AssociationGoldenVectors, TotalCostMatchesTheReference) {
    for (const auto& row : golden().rows()) {
        const std::string name = Csv::text(row, "case");
        const auto result = replay(row);

        EXPECT_NEAR(result.total_cost, Csv::number(row, "total_cost"), kCrossLanguageTolerance)
            << "case " << name;
    }
}

TEST(AssociationGoldenVectors, PairCountMatchesTheReference) {
    // Invariant for the reason ADR-015 records: within one matrix the sentinel is a
    // single constant and every admissible cost is below it, so a total decomposes
    // uniquely into admissible costs plus a fixed number of sentinels.
    for (const auto& row : golden().rows()) {
        const std::string name = Csv::text(row, "case");
        const auto result = replay(row);

        EXPECT_EQ(result.pairs.size(), static_cast<std::size_t>(Csv::number(row, "pair_count")))
            << "case " << name;
    }
}

TEST(AssociationGoldenVectors, TheExactPairingMatchesWhereTheOptimumIsUnique) {
    // The cases that would catch an implementation reaching the right cost by a
    // wrong route.
    std::size_t checked = 0;
    for (const auto& row : golden().rows()) {
        if (Csv::number(row, "unique_optimum") < 0.5) {
            continue;
        }
        const std::string name = Csv::text(row, "case");
        const auto result = replay(row);

        EXPECT_EQ(result.pairs, split_pairs(Csv::text(row, "pairs"))) << "case " << name;
        ++checked;
    }
    EXPECT_GT(checked, 0U) << "no unique-optimum case was exercised";
}

TEST(AssociationGoldenVectors, NoSurvivingPairExceedsItsGate) {
    for (const auto& row : golden().rows()) {
        const Eigen::MatrixXd nis = matrix_of(row);
        const double threshold = Csv::number(row, "gate_threshold");

        // Through replay, so the gate is exercised against the priced cost -- which is
        // where gating on the cost instead of the NIS would show up.
        for (const auto& [track, measurement] : replay(row).pairs) {
            EXPECT_LE(nis(track, measurement), threshold) << "case " << Csv::text(row, "case");
        }
    }
}

TEST(AssociationGoldenVectors, EveryIndexAppearsAtMostOnce) {
    for (const auto& row : golden().rows()) {
        const auto result = replay(row);

        std::set<int> tracks;
        std::set<int> measurements;
        for (const auto& [track, measurement] : result.pairs) {
            EXPECT_TRUE(tracks.insert(track).second);
            EXPECT_TRUE(measurements.insert(measurement).second);
        }
    }
}
