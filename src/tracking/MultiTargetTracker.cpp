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
                                       std::map<std::string, core::CartesianPoint> sensor_positions,
                                       logging::Logger* logger)
    : config_(config), sensor_positions_(std::move(sensor_positions)), logger_(logger) {
    // Validated in the constructor rather than on first use. An M/N/K that can never
    // confirm anything should stop the run before it starts, not after it has
    // processed every scan and reported no tracks.
    config_.lifecycle.validate();
}

std::size_t MultiTargetTracker::confirmed_track_count() const noexcept {
    return static_cast<std::size_t>(
        std::count_if(tracks_.begin(), tracks_.end(),
                      [](const Track& track) { return track.status == TrackStatus::Confirmed; }));
}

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

    // Two matrices from one pass. The gate tests the NIS; the solver minimises
    // nis + ln|S| (ADR-018). Both come out of the same S, which is why they are read
    // together rather than in two loops -- a gate and a cost disagreeing about S would
    // be a defect with no symptom until a track quietly lost its target.
    //
    // ln|S| is a full matrix here and not one value per track, because ADR-004 feeds
    // the filter *converted* radar measurements: R_xy is the polar R sandwiched with
    // the conversion Jacobian, so |R_xy| = r^2 sigma_r^2 sigma_theta^2 and depends on
    // the measurement's own range. On F_false_alarms, where clutter is uniform across
    // the radar's reach, the measured spread in ln|R| is 19.447 -- more than the whole
    // gate at p = 0.9999.
    Eigen::MatrixXd nis_values(track_count, measurement_count);
    Eigen::MatrixXd log_determinants(track_count, measurement_count);
    for (Eigen::Index row = 0; row < track_count; ++row) {
        const Track& track = tracks_[static_cast<std::size_t>(row)];
        for (Eigen::Index column = 0; column < measurement_count; ++column) {
            const auto& candidate = converted[static_cast<std::size_t>(column)];
            const auto statistics = track.filter.innovation_statistics<2>(
                candidate.position_m, measurement_matrix, candidate.covariance);
            nis_values(row, column) = statistics.nis;
            log_determinants(row, column) = statistics.log_determinant;
        }
    }

    const Assignment assignment =
        associate(nis_values, gate_threshold(config_.gate_probability),
                  association_cost(nis_values, log_determinants));

    // Records are built as the work happens but their status is filled in afterwards,
    // because a track's status for this scan is not decided until every track's
    // outcome is known. record_track[i] is the index in tracks_ that records[i]
    // describes; appending to tracks_ below does not invalidate an index, only a
    // pointer, which is why the two can be built in this order.
    std::vector<std::size_t> record_track;

    std::vector<char> measurement_used(scan.size(), 0);
    std::vector<char> track_was_hit(tracks_.size(), 0);
    for (const auto& [track_index, measurement_index] : assignment.pairs) {
        Track& track = tracks_[static_cast<std::size_t>(track_index)];
        const auto& candidate = converted[static_cast<std::size_t>(measurement_index)];
        const io::Measurement& measurement = scan[static_cast<std::size_t>(measurement_index)];

        const auto report =
            track.filter.update<2>(candidate.position_m, measurement_matrix, candidate.covariance);
        track.last_update_t_s = scan_t_s;
        track_was_hit[static_cast<std::size_t>(track_index)] = 1;
        measurement_used[static_cast<std::size_t>(measurement_index)] = 1;

        if (logger_ != nullptr && logger_->enabled(logging::Severity::Trace)) {
            logger_->log(scan_t_s, logging::Severity::Trace, "tracker",
                         "measurement " + std::to_string(measurement.meas_id) +
                             " associated, NIS " + std::to_string(report.nis),
                         track.track_id);
        }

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
        record_track.push_back(static_cast<std::size_t>(track_index));
    }

    // The tracks that existed when this scan began. Everything initiated below has
    // already accounted for this scan in its own counters -- one detection, in one
    // scan -- and must not be advanced again for it.
    const std::size_t pre_existing_tracks = tracks_.size();

    for (std::size_t index = 0; index < scan.size(); ++index) {
        if (measurement_used[index] != 0) {
            continue;
        }
        ++measurements_unassociated_;

        if (tracks_.size() >= config_.max_tracks) {
            const std::string reason =
                "track ceiling of " + std::to_string(config_.max_tracks) +
                " reached at t = " + std::to_string(scan_t_s) +
                " s. Deletion bounds the track count at roughly the clutter rate times N, "
                "so reaching this ceiling means the lifecycle configuration is not doing "
                "that: check that N is not far too long and that the gate is not so wide "
                "that clutter reaches M.";
            if (logger_ != nullptr) {
                logger_->log(scan_t_s, logging::Severity::Error, "tracker", reason);
            }
            throw std::runtime_error(reason);
        }

        // Track initiation. Position comes from the measurement; velocity is unknown
        // from a single point and is seeded from the configured prior rather than
        // guessed.
        const auto& candidate = converted[index];
        core::StateVector state;
        state << candidate.position_m(0), candidate.position_m(1), 0.0, 0.0;

        // Aggregate-initialized because KalmanFilter has no default constructor: a
        // filter without a state and a covariance is not a filter, and the type says
        // so rather than offering a zeroed one that would track the origin.
        Track track{next_track_id_++,
                    KalmanFilter(state,
                                 initial_covariance(candidate.covariance,
                                                    config_.initial_velocity_sigma_mps),
                                 config_.process_noise_intensity_mps3),
                    scan_t_s, TrackStatus::Tentative, TrackLifecycleCounters{}};
        ++tracks_initiated_;

        if (logger_ != nullptr && logger_->enabled(logging::Severity::Debug)) {
            logger_->log(scan_t_s, logging::Severity::Debug, "lifecycle",
                         "initiated tentative from measurement " +
                             std::to_string(scan[index].meas_id),
                         track.track_id);
        }

        io::TrackRecord record;
        record.kind = "init";
        record.t_s = scan_t_s;
        record.track_id = track.track_id;
        record.meas_id = scan[index].meas_id;
        record.sensor_id = scan[index].sensor_id;
        record.state = track.filter.state();
        record.covariance = track.filter.covariance();
        records.push_back(std::move(record));
        record_track.push_back(tracks_.size());

        tracks_.push_back(std::move(track));
    }

    // The lifecycle pass. Pre-existing tracks are charged a hit or a miss for this
    // scan; tracks initiated in it are not, because their counters already describe
    // it. Then every track's status is re-decided, new tracks included -- so that
    // M = 1 confirms on initiation rather than one scan late.
    for (std::size_t index = 0; index < tracks_.size(); ++index) {
        Track& track = tracks_[index];
        const TrackStatus before = track.status;

        if (index < pre_existing_tracks) {
            track.lifecycle = advance(
                track.lifecycle, track_was_hit[index] != 0 ? ScanOutcome::Hit : ScanOutcome::Miss);
        }
        track.status = next_status(track.status, track.lifecycle, config_.lifecycle);

        if (before == track.status) {
            continue;
        }
        if (track.status == TrackStatus::Confirmed) {
            ++tracks_confirmed_;
            if (logger_ != nullptr) {
                logger_->log(scan_t_s, logging::Severity::Info, "lifecycle",
                             "confirmed on " + std::to_string(track.lifecycle.hits) +
                                 " detections in " + std::to_string(track.lifecycle.scans) +
                                 " scans",
                             track.track_id);
            }
        } else if (track.status == TrackStatus::Deleted) {
            ++tracks_deleted_;
            // The two deletion reasons are counted apart because they say different
            // things: a track that never confirmed is clutter the tracker declined to
            // believe, while a confirmed track deleted for consecutive misses is a
            // target it lost. Reported together they would average into a number that
            // means neither.
            const bool never_confirmed = before == TrackStatus::Tentative;
            if (never_confirmed) {
                ++tracks_deleted_unconfirmed_;
            }
            if (logger_ != nullptr) {
                const bool by_misses =
                    track.lifecycle.consecutive_misses >= config_.lifecycle.delete_misses;
                logger_->log(
                    scan_t_s, logging::Severity::Info, "lifecycle",
                    std::string("deleted ") +
                        (never_confirmed ? "while tentative" : "after confirmation") + ": " +
                        (by_misses ? std::to_string(track.lifecycle.consecutive_misses) +
                                         " consecutive misses"
                                   : "reached only " + std::to_string(track.lifecycle.hits) +
                                         " of " + std::to_string(config_.lifecycle.confirm_hits) +
                                         " detections in " +
                                         std::to_string(config_.lifecycle.confirm_window_scans) +
                                         " scans"),
                    track.track_id);
            }

            // A delete row so that a track the tracker ended can be told apart from
            // one whose records merely stop because the run did. sensor_id is the scan
            // being processed, which is the honest answer to "deleted while doing
            // what"; there is no measurement, hence kNoMeasId.
            io::TrackRecord record;
            record.kind = "delete";
            record.t_s = scan_t_s;
            record.track_id = track.track_id;
            record.meas_id = io::kNoMeasId;
            record.sensor_id = sensor_id;
            record.state = track.filter.state();
            record.covariance = track.filter.covariance();
            records.push_back(std::move(record));
            record_track.push_back(index);
        }
    }

    for (std::size_t i = 0; i < records.size(); ++i) {
        records[i].status = std::string(to_string(tracks_[record_track[i]].status));
    }

    if (logger_ != nullptr && logger_->enabled(logging::Severity::Debug)) {
        logger_->log(scan_t_s, logging::Severity::Debug, "tracker",
                     std::to_string(scan.size()) + " measurements, " +
                         std::to_string(assignment.pairs.size()) + " associated, " +
                         std::to_string(tracks_.size()) + " tracks held (" +
                         std::to_string(confirmed_track_count()) + " confirmed)");
    }

    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [](const Track& track) { return track.status == TrackStatus::Deleted; }),
        tracks_.end());

    // stable_sort, not sort. A track given a measurement and then deleted on the same
    // scan produces an update row and a delete row with the same track id, and they
    // were pushed in that order; an unstable sort is free to swap them and would
    // record the track being deleted before it was last updated.
    std::stable_sort(records.begin(), records.end(),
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
