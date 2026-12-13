#include "mstt/tracking/MultiTargetTracker.hpp"

#include "mstt/sensors/RadarMeasurementModel.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>

namespace mstt::tracking {
namespace {

constexpr const char* kRadarSensorType = "radar";
constexpr const char* kPolarFrame = "polar";

/// The order a radar measurement's values and covariance rows must follow.
///
/// Checked rather than trusted. The covariance is square and near-diagonal, so
/// swapping the rows produces a matrix that is still a valid covariance -- it simply
/// asserts 2 rad^2 of bearing noise and 0.0003 m^2 of range noise. The filter would
/// run happily and track nothing. The reader parses with an order-preserving JSON
/// type for the same reason; this is the second half of that guard.
void require_radar_measurement(const io::Measurement& measurement) {
    if (measurement.sensor_type != kRadarSensorType) {
        throw std::invalid_argument("measurement " + std::to_string(measurement.meas_id) +
                                    ": expected sensor_type 'radar', got '" +
                                    measurement.sensor_type + "'");
    }
    if (measurement.frame != kPolarFrame) {
        throw std::invalid_argument("measurement " + std::to_string(measurement.meas_id) +
                                    ": expected frame 'polar', got '" + measurement.frame + "'");
    }
    if (measurement.value_names.size() != 2 || measurement.value_names[0] != "range_m" ||
        measurement.value_names[1] != "bearing_rad") {
        std::string found;
        for (const std::string& name : measurement.value_names) {
            found += (found.empty() ? "" : ", ") + name;
        }
        throw std::invalid_argument("measurement " + std::to_string(measurement.meas_id) +
                                    ": expected values ordered (range_m, bearing_rad), got (" +
                                    found + ")");
    }
}

} // namespace

MultiTargetTracker::MultiTargetTracker(MultiTargetTrackerConfig config,
                                       std::map<std::string, core::CartesianPoint> sensor_positions)
    : config_(config), sensor_positions_(std::move(sensor_positions)) {}

core::CartesianPoint MultiTargetTracker::sensor_position(const std::string& sensor_id) const {
    const auto found = sensor_positions_.find(sensor_id);
    if (found == sensor_positions_.end()) {
        // Not defaulted to the origin. A sensor at an unknown position would place
        // every one of its measurements in the wrong part of the world, and
        // defaulting would hide a missing run_summary.json behind a plausible track.
        throw std::invalid_argument("no position known for sensor '" + sensor_id + "'");
    }
    return found->second;
}

std::vector<io::TrackRecord>
MultiTargetTracker::process_scan(const std::vector<io::Measurement>& scan) {
    std::vector<io::TrackRecord> records;
    if (scan.empty()) {
        // A scan with no detections. Tracks are not predicted here: without a
        // timestamp there is nothing to predict *to*, and the next scan that does
        // arrive will predict across the whole elapsed interval in one step. The
        // continuous-time process noise of ADR-010 makes those two routes identical,
        // which is exactly the property that decision was taken for.
        return records;
    }

    const double scan_t_s = scan.front().t_s;
    const std::string& sensor_id = scan.front().sensor_id;
    for (const io::Measurement& measurement : scan) {
        if (measurement.t_s != scan_t_s || measurement.sensor_id != sensor_id) {
            throw std::invalid_argument(
                "a scan must share one timestamp and one sensor; measurement " +
                std::to_string(measurement.meas_id) + " does not match the first");
        }
        require_radar_measurement(measurement);
    }

    // Convert every measurement once. Doing it inside the cost loop would repeat the
    // trigonometry for each track.
    const core::CartesianPoint sensor = sensor_position(sensor_id);
    std::vector<sensors::ConvertedMeasurement> converted;
    converted.reserve(scan.size());
    for (const io::Measurement& measurement : scan) {
        const Eigen::Matrix2d polar_covariance = measurement.covariance;
        converted.push_back(sensors::convert_radar_measurement(
            core::PolarPoint{measurement.values[0], measurement.values[1]}, polar_covariance,
            sensor));
    }

    // Predict every track to the scan's time, before any of them are compared with
    // any measurement. A track predicted after its neighbour had already been updated
    // would be compared on a different basis, and the assignment would depend on the
    // order tracks happen to sit in.
    for (Track& track : tracks_) {
        const double dt_s = scan_t_s - track.last_update_t_s;
        if (dt_s > 0.0) {
            track.filter.predict(dt_s);
            track.last_update_t_s = scan_t_s;
        }
        // Otherwise the track is already at this instant. Predicting by zero is not a
        // no-op in the model: F would be the identity but Q would still be added,
        // inflating the covariance for no elapsed time.
    }

    const auto track_count = static_cast<Eigen::Index>(tracks_.size());
    const auto measurement_count = static_cast<Eigen::Index>(scan.size());
    const Eigen::Matrix<double, 2, core::kStateDim> measurement_matrix =
        sensors::position_measurement_matrix();

    Eigen::MatrixXd nis_values(track_count, measurement_count);
    for (Eigen::Index row = 0; row < track_count; ++row) {
        const Track& track = tracks_[static_cast<std::size_t>(row)];
        for (Eigen::Index column = 0; column < measurement_count; ++column) {
            const auto& candidate = converted[static_cast<std::size_t>(column)];
            nis_values(row, column) = track.filter.innovation_statistic<2>(
                candidate.position_m, measurement_matrix, candidate.covariance);
        }
    }

    const Assignment assignment = associate(nis_values, gate_threshold(config_.gate_probability));

    std::vector<char> measurement_used(scan.size(), 0);
    for (const auto& [track_index, measurement_index] : assignment.pairs) {
        Track& track = tracks_[static_cast<std::size_t>(track_index)];
        const auto& candidate = converted[static_cast<std::size_t>(measurement_index)];
        const io::Measurement& measurement = scan[static_cast<std::size_t>(measurement_index)];

        const auto report =
            track.filter.update<2>(candidate.position_m, measurement_matrix, candidate.covariance);
        track.last_update_t_s = scan_t_s;
        track.consecutive_misses = 0;
        measurement_used[static_cast<std::size_t>(measurement_index)] = 1;

        io::TrackRecord record;
        record.kind = "update";
        record.t_s = scan_t_s;
        record.track_id = track.track_id;
        record.meas_id = measurement.meas_id;
        record.sensor_id = measurement.sensor_id;
        record.nis = report.nis;
        record.state = track.filter.state();
        record.covariance = track.filter.covariance();
        records.push_back(std::move(record));
    }

    for (const int track_index : assignment.unassigned_tracks) {
        ++tracks_[static_cast<std::size_t>(track_index)].consecutive_misses;
    }

    for (std::size_t index = 0; index < scan.size(); ++index) {
        if (measurement_used[index] != 0) {
            continue;
        }
        ++measurements_unassociated_;

        if (tracks_.size() >= config_.max_tracks) {
            throw std::runtime_error(
                "track ceiling of " + std::to_string(config_.max_tracks) +
                " reached at t = " + std::to_string(scan_t_s) +
                " s. V0.5 initiates tracks and never deletes them, so cluttered input "
                "grows the track list without bound; track management is V0.6 (SYS-008).");
        }

        // Track initiation. Position comes from the measurement; velocity is unknown
        // from a single point and is seeded from the configured prior rather than
        // guessed.
        const auto& candidate = converted[index];
        core::StateVector state;
        state << candidate.position_m(0), candidate.position_m(1), 0.0, 0.0;

        Track track{next_track_id_++,
                    KalmanFilter(state,
                                 initial_covariance(candidate.covariance,
                                                    config_.initial_velocity_sigma_mps),
                                 config_.process_noise_intensity_mps3),
                    scan_t_s, 0};
        ++tracks_initiated_;

        io::TrackRecord record;
        record.kind = "init";
        record.t_s = scan_t_s;
        record.track_id = track.track_id;
        record.meas_id = scan[index].meas_id;
        record.sensor_id = scan[index].sensor_id;
        record.state = track.filter.state();
        record.covariance = track.filter.covariance();
        records.push_back(std::move(record));

        tracks_.push_back(std::move(track));
    }

    std::sort(records.begin(), records.end(),
              [](const io::TrackRecord& left, const io::TrackRecord& right) {
                  return left.track_id < right.track_id;
              });
    return records;
}

std::vector<std::vector<io::Measurement>>
group_into_scans(const std::vector<io::Measurement>& measurements) {
    std::vector<std::vector<io::Measurement>> scans;
    for (const io::Measurement& measurement : measurements) {
        const bool continues_scan = !scans.empty() && scans.back().front().t_s == measurement.t_s &&
                                    scans.back().front().sensor_id == measurement.sensor_id;
        if (!continues_scan) {
            scans.emplace_back();
        }
        scans.back().push_back(measurement);
    }
    return scans;
}

} // namespace mstt::tracking
