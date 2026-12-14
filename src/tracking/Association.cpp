#include "mstt/tracking/Association.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace mstt::tracking {

double gate_threshold(const double probability, const int degrees_of_freedom) {
    if (!(probability > 0.0) || !(probability < 1.0)) {
        throw std::invalid_argument("probability must lie in (0, 1), got " +
                                    std::to_string(probability));
    }
    if (degrees_of_freedom == 2) {
        // Closed form; see the header.
        return -2.0 * std::log(1.0 - probability);
    }
    if (degrees_of_freedom != 1) {
        throw std::invalid_argument("gate_threshold supports 1 or 2 degrees of freedom, got " +
                                    std::to_string(degrees_of_freedom));
    }
    // Bisection on F(x) = erf(sqrt(x / 2)), bracket doubled until it holds p, as in
    // the Python reference.
    const auto cdf = [](const double x) { return std::erf(std::sqrt(x / 2.0)); };
    double low = 0.0;
    double high = 2.0;
    while (cdf(high) < probability) {
        high *= 2.0;
    }
    constexpr int kHalvings = 200;
    for (int halving = 0; halving < kHalvings; ++halving) {
        const double mid = 0.5 * (low + high);
        if (cdf(mid) < probability) {
            low = mid;
        } else {
            high = mid;
        }
    }
    return 0.5 * (low + high);
}

Eigen::MatrixXd association_cost(const Eigen::MatrixXd& nis_values,
                                 const Eigen::MatrixXd& log_determinants) {
    if (log_determinants.rows() != nis_values.rows()) {
        throw std::invalid_argument("log_determinants has " +
                                    std::to_string(log_determinants.rows()) + " rows for " +
                                    std::to_string(nis_values.rows()) + " tracks");
    }
    // One column is the per-track form, broadcast along each row. An Eigen::VectorXd
    // converts to exactly that, so the textbook call site needs no ceremony.
    const bool per_track = log_determinants.cols() == 1;
    if (!per_track && log_determinants.cols() != nis_values.cols()) {
        throw std::invalid_argument(
            "log_determinants is " + std::to_string(log_determinants.rows()) + "x" +
            std::to_string(log_determinants.cols()) + ", expected one column per track or " +
            std::to_string(nis_values.rows()) + "x" + std::to_string(nis_values.cols()));
    }
    if (!nis_values.allFinite()) {
        throw std::invalid_argument("nis_values must be finite");
    }
    if (!log_determinants.allFinite()) {
        throw std::invalid_argument("log_determinants must be finite; a singular S is a bug");
    }
    if (nis_values.size() == 0) {
        return nis_values;
    }
    if (per_track) {
        return nis_values.colwise() + log_determinants.col(0);
    }
    return nis_values + log_determinants;
}

GatedCosts gated_cost_matrix(const Eigen::MatrixXd& nis_values, const double threshold,
                             const Eigen::MatrixXd& cost_values) {
    const Eigen::Index rows = nis_values.rows();
    const Eigen::Index columns = nis_values.cols();

    if (cost_values.rows() != rows || cost_values.cols() != columns) {
        throw std::invalid_argument("cost_values is " + std::to_string(cost_values.rows()) + "x" +
                                    std::to_string(cost_values.cols()) + ", expected " +
                                    std::to_string(rows) + "x" + std::to_string(columns) +
                                    " to match nis_values");
    }

    GatedCosts result;
    result.admissible = (nis_values.array() <= threshold);
    if (rows == 0 || columns == 0) {
        result.cost = Eigen::MatrixXd::Zero(rows, columns);
        return result;
    }
    if (!cost_values.allFinite()) {
        throw std::invalid_argument("cost_values must be finite; see solve_assignment");
    }

    // Bounds over the admissible costs only. An inadmissible entry is about to be
    // overwritten, so its value must not influence the margin that replaces it.
    //
    // **This filter is not load-bearing, and the comment is here so nobody claims it
    // is.** Mutation testing removed it and all 196 cases still passed, which is
    // correct rather than a gap in the suite: including inadmissible entries can only
    // widen [c_min, c_max], so span and the sentinel both grow, and the inequality the
    // margin has to satisfy is a lower bound. A larger sentinel is always still valid.
    // It is kept because the sentinel should not be computed from values that are
    // being discarded, and because the Python reference filters the same way -- so
    // both languages build the identical gated matrix and not merely the identical
    // assignment, which is a stronger form of the ADR-008 agreement.
    bool any_admissible = false;
    double largest = 0.0;
    double smallest = 0.0;
    for (Eigen::Index column = 0; column < columns; ++column) {
        for (Eigen::Index row = 0; row < rows; ++row) {
            if (!result.admissible(row, column)) {
                continue;
            }
            const double value = cost_values(row, column);
            if (!any_admissible) {
                largest = value;
                smallest = value;
                any_admissible = true;
            } else {
                largest = std::max(largest, value);
                smallest = std::min(smallest, value);
            }
        }
    }
    if (!any_admissible) {
        // Nothing to bound. The value is then irrelevant to the outcome -- every entry
        // is a sentinel and every assignment ties -- but it must still be a definite
        // number, and zero reproduces V0.5's formula exactly.
        largest = 0.0;
        smallest = 0.0;
    }

    const auto smaller = static_cast<double>(std::min(rows, columns));
    // Same operations in the same order as the Python reference, so the two produce
    // the identical double rather than one within a tolerance of the other.
    const double span = std::max(largest - smallest, threshold);
    const double sentinel = std::max(largest, 0.0) + (smaller + 1.0) * span + 1.0;
    result.cost =
        result.admissible.select(cost_values, Eigen::MatrixXd::Constant(rows, columns, sentinel));
    return result;
}

GatedCosts gated_cost_matrix(const Eigen::MatrixXd& nis_values, const double threshold) {
    return gated_cost_matrix(nis_values, threshold, nis_values);
}

int Assignment::measurement_for(const int track_index) const {
    const auto found =
        std::find_if(pairs.begin(), pairs.end(), [track_index](const std::pair<int, int>& pair) {
            return pair.first == track_index;
        });
    return found == pairs.end() ? kUnassigned : found->second;
}

std::pair<std::vector<int>, double> solve_assignment(const Eigen::MatrixXd& cost) {
    const Eigen::Index rows = cost.rows();
    const Eigen::Index columns = cost.cols();

    if (!cost.allFinite()) {
        throw std::invalid_argument("cost must be finite; infinities break the dual potentials");
    }
    if (rows == 0 || columns == 0) {
        return {std::vector<int>(static_cast<std::size_t>(rows), kUnassigned), 0.0};
    }

    // The algorithm needs at least as many columns as rows. Transposing is cheaper
    // and less error-prone than padding with dummy columns, whose cost would have to
    // be chosen carefully to avoid competing with real ones.
    const bool transposed = rows > columns;
    const Eigen::MatrixXd work = transposed ? Eigen::MatrixXd(cost.transpose()) : cost;
    const Eigen::Index n = work.rows();
    const Eigen::Index m = work.cols();

    const auto size_n = static_cast<std::size_t>(n) + 1U;
    const auto size_m = static_cast<std::size_t>(m) + 1U;

    // One-based internally: index 0 of each array is the sentinel the augmenting path
    // terminates on, which removes a special case from the inner loop.
    std::vector<double> potential_row(size_n, 0.0);
    std::vector<double> potential_column(size_m, 0.0);
    std::vector<Eigen::Index> column_owner(size_m, 0);
    std::vector<Eigen::Index> came_from(size_m, 0);

    constexpr double kInfinity = std::numeric_limits<double>::infinity();

    for (Eigen::Index row = 1; row <= n; ++row) {
        column_owner[0] = row;
        Eigen::Index current_column = 0;
        std::vector<double> slack(size_m, kInfinity);
        std::vector<char> visited(size_m, 0);

        while (true) {
            visited[static_cast<std::size_t>(current_column)] = 1;
            const Eigen::Index owner = column_owner[static_cast<std::size_t>(current_column)];
            double delta = kInfinity;
            Eigen::Index next_column = 0;

            for (Eigen::Index column = 1; column <= m; ++column) {
                const auto index = static_cast<std::size_t>(column);
                if (visited[index] != 0) {
                    continue;
                }
                const double reduced = work(owner - 1, column - 1) -
                                       potential_row[static_cast<std::size_t>(owner)] -
                                       potential_column[index];
                if (reduced < slack[index]) {
                    slack[index] = reduced;
                    came_from[index] = current_column;
                }
                if (slack[index] < delta) {
                    delta = slack[index];
                    next_column = column;
                }
            }

            // Shift the potentials so the chosen column's reduced cost reaches zero,
            // keeping every other reduced cost non-negative.
            for (Eigen::Index column = 0; column <= m; ++column) {
                const auto index = static_cast<std::size_t>(column);
                if (visited[index] != 0) {
                    potential_row[static_cast<std::size_t>(column_owner[index])] += delta;
                    potential_column[index] -= delta;
                } else {
                    slack[index] -= delta;
                }
            }

            current_column = next_column;
            if (column_owner[static_cast<std::size_t>(current_column)] == 0) {
                break;
            }
        }

        // Walk the augmenting path back, flipping ownership as we go.
        while (current_column != 0) {
            const Eigen::Index previous = came_from[static_cast<std::size_t>(current_column)];
            column_owner[static_cast<std::size_t>(current_column)] =
                column_owner[static_cast<std::size_t>(previous)];
            current_column = previous;
        }
    }

    std::vector<int> assignment(static_cast<std::size_t>(n), kUnassigned);
    for (Eigen::Index column = 1; column <= m; ++column) {
        const Eigen::Index owner = column_owner[static_cast<std::size_t>(column)];
        if (owner != 0) {
            assignment[static_cast<std::size_t>(owner - 1)] = static_cast<int>(column - 1);
        }
    }

    if (transposed) {
        std::vector<int> flipped(static_cast<std::size_t>(rows), kUnassigned);
        for (std::size_t column_index = 0; column_index < assignment.size(); ++column_index) {
            const int row_index = assignment[column_index];
            if (row_index != kUnassigned) {
                flipped[static_cast<std::size_t>(row_index)] = static_cast<int>(column_index);
            }
        }
        assignment = std::move(flipped);
    }

    double total = 0.0;
    for (std::size_t index = 0; index < assignment.size(); ++index) {
        if (assignment[index] != kUnassigned) {
            total += cost(static_cast<Eigen::Index>(index),
                          static_cast<Eigen::Index>(assignment[index]));
        }
    }
    return {assignment, total};
}

Assignment associate(const Eigen::MatrixXd& nis_values, const double threshold,
                     const Eigen::MatrixXd& cost_values) {
    const GatedCosts gated = gated_cost_matrix(nis_values, threshold, cost_values);
    const auto [solved, ignored_total] = solve_assignment(gated.cost);
    static_cast<void>(ignored_total);

    Assignment result;
    std::vector<char> track_taken(static_cast<std::size_t>(nis_values.rows()), 0);
    std::vector<char> measurement_taken(static_cast<std::size_t>(nis_values.cols()), 0);

    for (std::size_t track = 0; track < solved.size(); ++track) {
        const int measurement = solved[track];
        if (measurement == kUnassigned) {
            continue;
        }
        const auto row = static_cast<Eigen::Index>(track);
        const auto column = static_cast<Eigen::Index>(measurement);
        if (!gated.admissible(row, column)) {
            continue;
        }
        result.pairs.emplace_back(static_cast<int>(track), measurement);
        result.total_cost += cost_values(row, column);
        track_taken[track] = 1;
        measurement_taken[static_cast<std::size_t>(measurement)] = 1;
    }

    for (std::size_t track = 0; track < track_taken.size(); ++track) {
        if (track_taken[track] == 0) {
            result.unassigned_tracks.push_back(static_cast<int>(track));
        }
    }
    for (std::size_t measurement = 0; measurement < measurement_taken.size(); ++measurement) {
        if (measurement_taken[measurement] == 0) {
            result.unassigned_measurements.push_back(static_cast<int>(measurement));
        }
    }
    return result;
}

Assignment associate(const Eigen::MatrixXd& nis_values, const double threshold) {
    return associate(nis_values, threshold, nis_values);
}

Assignment associate(const Eigen::MatrixXd& nis_values) {
    return associate(nis_values, gate_threshold());
}

} // namespace mstt::tracking
