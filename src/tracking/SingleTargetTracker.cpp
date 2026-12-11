#include "mstt/tracking/SingleTargetTracker.hpp"

#include "mstt/sensors/RadarMeasurementModel.hpp"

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
/// run happily and track nothing. The reader parses with an order-preserving JSON type
/// for the same reason; this is the second half of that guard.
void require_radar_value_order(const io::Measurement& measurement) {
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

SingleTargetTracker::SingleTargetTracker(
    TrackerConfig config, std::map<std::string, core::CartesianPoint> sensor_positions)
    : config_(config), sensor_positions_(std::move(sensor_positions)) {}

core::CartesianPoint SingleTargetTracker::sensor_position(const std::string& sensor_id) const {
    const auto found = sensor_positions_.find(sensor_id);
    if (found == sensor_positions_.end()) {
        // Not defaulted to the origin. A sensor at an unknown position would place
        // every one of its measurements in the wrong part of the world, and defaulting
        // would hide a missing run_summary.json behind a plausible-looking track.
        throw std::invalid_argument("no position known for sensor '" + sensor_id + "'");
    }
    return found->second;
}

io::TrackRecord SingleTargetTracker::process(const io::Measurement& measurement) {
    if (measurement.sensor_type != kRadarSensorType) {
        throw std::invalid_argument("measurement " + std::to_string(measurement.meas_id) +
                                    ": expected sensor_type 'radar', got '" +
                                    measurement.sensor_type + "'");
    }
    if (measurement.frame != kPolarFrame) {
        throw std::invalid_argument("measurement " + std::to_string(measurement.meas_id) +
                                    ": expected frame 'polar', got '" + measurement.frame + "'");
    }
    require_radar_value_order(measurement);

    const Eigen::Matrix2d polar_covariance = measurement.covariance;
    const sensors::ConvertedMeasurement converted = sensors::convert_radar_measurement(
        core::PolarPoint{measurement.values[0], measurement.values[1]}, polar_covariance,
        sensor_position(measurement.sensor_id));

    io::TrackRecord record;
    record.t_s = measurement.t_s;
    record.meas_id = measurement.meas_id;
    record.sensor_id = measurement.sensor_id;

    if (!filter_.has_value()) {
        // Track initiation. Position comes from the measurement; velocity is unknown
        // and is seeded from the configured prior rather than guessed from one point.
        core::StateVector state;
        state << converted.position_m(0), converted.position_m(1), 0.0, 0.0;
        filter_.emplace(
            state, initial_covariance(converted.covariance, config_.initial_velocity_sigma_mps),
            config_.process_noise_intensity_mps3);
        track_id_ = next_track_id_++;
        record.kind = "init";
    } else {
        const double dt_s = measurement.t_s - previous_t_s_;
        if (dt_s > 0.0) {
            filter_->predict(dt_s);
        }
        // Otherwise the track is already at this timestamp and no prediction is
        // needed. Predicting by zero would not be a no-op in the model: F would be the
        // identity but Q would still be added, inflating the covariance for no elapsed
        // time. Two sensors reporting the same instant is normal from V0.9, so this is
        // a supported case rather than an error.
        const auto report = filter_->update<2>(
            converted.position_m, sensors::position_measurement_matrix(), converted.covariance);
        record.kind = "update";
        record.nis = report.nis;
    }

    // Repeated timestamps from one sensor are the one symptom of missing association
    // this class can see: a scan that produced several returns needed a decision about
    // which one belongs to the track, and got none.
    const auto last = last_t_s_by_sensor_.find(measurement.sensor_id);
    if (last != last_t_s_by_sensor_.end() && last->second == measurement.t_s) {
        ++ambiguous_measurements_;
    }
    last_t_s_by_sensor_[measurement.sensor_id] = measurement.t_s;

    previous_t_s_ = measurement.t_s;
    record.track_id = track_id_;
    record.state = filter_->state();
    record.covariance = filter_->covariance();
    return record;
}

} // namespace mstt::tracking
