#include "mstt/io/TrackWriter.hpp"

#include <cmath>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <vector>

namespace mstt::io {
namespace {

/// Round to a fixed number of decimal places before serialization.
///
/// The library prints a double using the shortest representation that round-trips, so
/// controlling the output means controlling the value rather than the format. Rounding
/// at the boundary is what makes two runs of the same scenario compare byte for byte
/// (SYS-003): the last few bits of a double are where platform differences live, and
/// they are far below any quantity this project measures.
double rounded(double value, int places) {
    const double scale = std::pow(10.0, places);
    return std::round(value * scale) / scale;
}

} // namespace

TrackWriter::TrackWriter(const std::string& path) : file_(path), path_(path) {
    if (!file_.is_open()) {
        throw std::runtime_error("cannot create track stream at " + path);
    }
}

void TrackWriter::write(const TrackRecord& record) {
    // ordered_json so the fields appear in the order the schema documents rather than
    // alphabetically. The engine's own reader does not care, but a human reading the
    // file does, and so would any consumer that assumed insertion order.
    nlohmann::ordered_json line;
    line["kind"] = record.kind;
    line["status"] = record.status;
    line["t_s"] = rounded(record.t_s, kStatePrecision);
    line["track_id"] = record.track_id;
    line["meas_id"] = record.meas_id;
    line["sensor_id"] = record.sensor_id;

    nlohmann::ordered_json state;
    state["x_m"] = rounded(record.state(core::kIdxX), kStatePrecision);
    state["y_m"] = rounded(record.state(core::kIdxY), kStatePrecision);
    state["vx_mps"] = rounded(record.state(core::kIdxVx), kStatePrecision);
    state["vy_mps"] = rounded(record.state(core::kIdxVy), kStatePrecision);
    line["state"] = state;

    // The full symmetric matrix, row-major, rather than its upper triangle. It costs
    // six numbers a line and saves every consumer from reconstructing it, which is a
    // step that can be got wrong silently.
    std::vector<std::vector<double>> covariance(static_cast<std::size_t>(core::kStateDim));
    for (int i = 0; i < core::kStateDim; ++i) {
        covariance[static_cast<std::size_t>(i)].reserve(static_cast<std::size_t>(core::kStateDim));
        for (int j = 0; j < core::kStateDim; ++j) {
            covariance[static_cast<std::size_t>(i)].push_back(
                rounded(record.covariance(i, j), kCovariancePrecision));
        }
    }
    line["covariance"] = covariance;
    line["nis"] = rounded(record.nis, kCovariancePrecision);

    file_ << line.dump() << "\n";
    if (!file_) {
        throw std::runtime_error("failed writing to track stream at " + path_);
    }
    ++count_;
}

} // namespace mstt::io
