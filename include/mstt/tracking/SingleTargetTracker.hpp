#pragma once

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/io/Measurement.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/tracking/KalmanFilter.hpp"

#include <map>
#include <optional>
#include <string>

/// The V0.3 tracking cycle: one track, one sensor, no data association.
///
/// **This class is a deliberate scaffold and will be replaced at V0.5.** It is named
/// SingleTargetTracker rather than Tracker so that its limitation is in the type name
/// and cannot be forgotten. What it does is the real update cycle of ADR-001 --
/// predict to the measurement time, apply that sensor's measurement model, update --
/// with the association step omitted because there is nothing yet to associate: the
/// track is started by the first measurement and every subsequent measurement is
/// assumed to belong to it.
///
/// That assumption holds only on a clutter-free, single-target scenario, which is why
/// config/scenarios/G_single_clean.yaml exists. Given cluttered input this class would
/// fold false alarms into the track and produce a confident, wrong answer. It cannot
/// detect that in general, but it does count the one symptom it can see -- more than
/// one measurement at the same timestamp from the same sensor -- and reports it, so a
/// run made outside the tool's range of validity says so rather than looking fine.
///
/// The alternative, filtering clutter out using measurement_truth.csv, is precisely
/// the cheating that keeping the evaluation key in a separate file exists to prevent
/// (docs/conventions.md section 6.2).
namespace mstt::tracking {

struct TrackerConfig {
    /// q for the process noise model, m^2/s^3. See ADR-010.
    double process_noise_intensity_mps3 = 0.5;

    /// One-sigma prior on each velocity component at track initiation, m/s.
    ///
    /// A single measurement says nothing about velocity, so this is a stated prior
    /// rather than an estimate. It should comfortably exceed the fastest target in the
    /// scenario: too small and the filter spends its first several updates refusing to
    /// believe the target is moving.
    double initial_velocity_sigma_mps = 20.0;
};

class SingleTargetTracker {
public:
    /// @param config Filter tuning.
    /// @param sensor_positions Where each sensor sits in the world frame, keyed by
    ///        sensor id. Required because a measurement is relative to its own sensor;
    ///        read from the run's own run_summary.json so a run directory is
    ///        interpretable without its originating scenario file.
    SingleTargetTracker(TrackerConfig config,
                        std::map<std::string, core::CartesianPoint> sensor_positions);

    /// Run one update cycle for one measurement and return the resulting estimate.
    ///
    /// @throws std::invalid_argument if the measurement is not a polar radar
    ///         measurement with values ordered (range_m, bearing_rad), or if its
    ///         sensor has no known position. All three are configuration or contract
    ///         errors rather than data conditions, and none of them is survivable: a
    ///         swapped value order yields a covariance that is still valid and simply
    ///         about the wrong quantities.
    [[nodiscard]] io::TrackRecord process(const io::Measurement& measurement);

    [[nodiscard]] bool has_track() const noexcept { return filter_.has_value(); }

    /// Measurements that arrived at a timestamp already seen from the same sensor.
    ///
    /// Non-zero means the input needed data association and did not get it, so the
    /// resulting track is not a valid measurement of filter performance.
    [[nodiscard]] long long ambiguous_measurements() const noexcept {
        return ambiguous_measurements_;
    }

private:
    [[nodiscard]] core::CartesianPoint sensor_position(const std::string& sensor_id) const;

    TrackerConfig config_;
    std::map<std::string, core::CartesianPoint> sensor_positions_;
    std::optional<KalmanFilter> filter_;
    int next_track_id_ = 1;
    int track_id_ = 0;
    double previous_t_s_ = 0.0;
    /// Last timestamp seen from each sensor, so the ambiguity count is per sensor.
    /// Two sensors reporting the same instant is normal from V0.9 and is not a
    /// symptom of anything; two reports from one sensor at one instant is.
    std::map<std::string, double> last_t_s_by_sensor_;
    long long ambiguous_measurements_ = 0;
};

} // namespace mstt::tracking
