#include "mstt/tracking/Association.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace mstt::tracking {

double gate_threshold(const double probability) {
    if (!(probability > 0.0) || !(probability < 1.0)) {
        throw std::invalid_argument("probability must lie in (0, 1), got " +
                                    std::to_string(probability));
    }
    // Closed form for two degrees of freedom; see the header for why no iteration is
    // needed on this side.
    return -2.0 * std::log(1.0 - probability);
}

GatedCosts gated_cost_matrix(const Eigen::MatrixXd& nis_values, const double threshold) {
    const Eigen::Index rows = nis_values.rows();
    const Eigen::Index columns = nis_values.cols();

    GatedCosts result;
    result.admissible = (nis_values.array() <= threshold);
    if (rows == 0 || columns == 0) {
        result.cost = Eigen::MatrixXd::Zero(rows, columns);
        return result;
    }

    const double smaller = static_cast<double>(std::min(rows, columns));
    const double sentinel = threshold * (smaller + 1.0) + 1.0;
    result.cost =
        result.admissible.select(nis_values, Eigen::MatrixXd::Constant(rows, columns, sentinel));
    return result;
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

Assignment associate(const Eigen::MatrixXd& nis_values, const double threshold) {
    const GatedCosts gated = gated_cost_matrix(nis_values, threshold);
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
        result.total_cost += nis_values(row, column);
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

Assignment associate(const Eigen::MatrixXd& nis_values) {
    return associate(nis_values, gate_threshold());
}

} // namespace mstt::tracking
