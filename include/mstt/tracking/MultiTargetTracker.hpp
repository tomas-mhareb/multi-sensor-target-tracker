#pragma once

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/io/Measurement.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/tracking/Association.hpp"
#include "mstt/tracking/KalmanFilter.hpp"

#include <cstddef>
#include <map>
#include <string>
#include <vector>

/// The V0.5 tracking cycle: many tracks, gated global nearest-neighbour association.
///
/// Replaces SingleTargetTracker, which assumed every measurement belonged to its one
/// track and said so in its name. The filter mathematics is unchanged from V0.3; what
/// is new is deciding which measurement updates which track.
///
/// **The unit of work changes from a measurement to a scan**, and that is the real
/// architectural shift. Association is a decision about a *set* of measurements taken
/// together: which track gets which is not answerable one measurement at a time, and
/// ADR-001's one-update-per-measurement cycle is now one-update-per-measurement
/// *within* a scan. A scan is every measurement sharing a timestamp and a sensor --
/// not just a timestamp, because from V0.9 two sensors may report the same instant
/// and each has its own measurement model and its own set of returns.
///
/// **Tracks are initiated and never deleted at V0.5.** An unassociated measurement is
/// either clutter or a new target and this version cannot tell them apart; deciding
/// is track management, which is SYS-008 at V0.6. On a clutter-free scenario the
/// consequence is benign -- the first scan creates one track per target and every
/// later measurement associates -- but on a cluttered one the track count grows
/// without bound. The tracker counts initiations so a run outside its range of
/// validity says so instead of looking plausible, and refuses to exceed a configured
/// ceiling rather than consuming memory until something else fails.
namespace mstt::tracking {

struct MultiTargetTrackerConfig {
    /// q for the process noise model, m^2/s^3. See ADR-010 and ADR-014.
    double process_noise_intensity_mps3 = 0.5;

    /// One-sigma prior on each velocity component at track initiation, m/s.
    double initial_velocity_sigma_mps = 20.0;

    /// Probability that a correct measurement falls inside its own track's gate.
    ///
    /// **Deliberately looser than the 0.99 the literature suggests, and that is a
    /// consequence of V0.5 having no track management rather than a tuning
    /// preference.** At 0.99 a consistent filter sees roughly one rejection per
    /// hundred updates, which over a 569-update run is about six. Each one is a
    /// measurement that belonged to a track and was refused, and with no deletion
    /// rule each starts a permanent duplicate. Measured on G_single_clean: at 0.99
    /// the tracker ends with three tracks for one target and a mean NIS of 1.22,
    /// against the correct 1.87.
    ///
    /// At 0.9999 the expected rejections over the same run are 0.057, and the
    /// tracker reproduces the V0.4 single-target result exactly. The cost is a wider
    /// gate, which admits more clutter -- but V0.5 cannot handle clutter for the
    /// same missing reason, so nothing is being traded away that exists yet.
    ///
    /// This is a mitigation, not a fix. SYS-008's confirm-and-delete logic at V0.6
    /// is what lets the gate be tightened back toward 0.99.
    double gate_probability = 0.9999;

    /// Hard ceiling on simultaneous tracks.
    ///
    /// Not a tuning parameter but a guard. Without deletion, cluttered input initiates
    /// a track per false alarm per scan; a run that would otherwise exhaust memory
    /// should fail with a sentence naming the cause instead.
    std::size_t max_tracks = 500;
};

/// One track: a filter, its identity, and when it was last touched.
struct Track {
    int track_id = 0;
    KalmanFilter filter;
    double last_update_t_s = 0.0;

    /// Scans in which this track was predicted but received no measurement. Not acted
    /// on at V0.5 -- it is what SYS-008's deletion rule will be built from at V0.6 --
    /// but counted now because it costs nothing and makes the gap visible.
    int consecutive_misses = 0;
};

class MultiTargetTracker {
public:
    MultiTargetTracker(MultiTargetTrackerConfig config,
                       std::map<std::string, core::CartesianPoint> sensor_positions);

    /// Run one association-and-update cycle over a scan.
    ///
    /// Every track is predicted to the scan's timestamp, the gated cost matrix is
    /// built, the assignment is solved globally, and each paired track is updated.
    /// Unassociated measurements initiate tracks.
    ///
    /// @param scan Measurements sharing one timestamp and one sensor. May be empty,
    ///        which is a scan in which the radar detected nothing; tracks still
    ///        predict, so their covariance still grows.
    /// @return One record per track touched this scan, ascending by track id.
    /// @throws std::invalid_argument if the scan mixes timestamps or sensors, if a
    ///         measurement is not a polar radar measurement, or if the sensor's
    ///         position is unknown.
    /// @throws std::runtime_error if the track ceiling is reached.
    std::vector<io::TrackRecord> process_scan(const std::vector<io::Measurement>& scan);

    [[nodiscard]] std::size_t track_count() const noexcept { return tracks_.size(); }

    [[nodiscard]] long long tracks_initiated() const noexcept { return tracks_initiated_; }

    [[nodiscard]] long long measurements_unassociated() const noexcept {
        return measurements_unassociated_;
    }

    [[nodiscard]] const std::vector<Track>& tracks() const noexcept { return tracks_; }

private:
    [[nodiscard]] core::CartesianPoint sensor_position(const std::string& sensor_id) const;

    MultiTargetTrackerConfig config_;
    std::map<std::string, core::CartesianPoint> sensor_positions_;
    std::vector<Track> tracks_;
    int next_track_id_ = 1;
    long long tracks_initiated_ = 0;
    long long measurements_unassociated_ = 0;
};

/// Split a time-ordered measurement stream into scans.
///
/// A scan is a maximal run of consecutive measurements sharing a timestamp and a
/// sensor. Consecutive rather than global, because the stream is ordered by time
/// (docs/conventions.md section 4) and a later repeat of an earlier timestamp would
/// be a defect in the file rather than part of the same scan.
[[nodiscard]] std::vector<std::vector<io::Measurement>>
group_into_scans(const std::vector<io::Measurement>& measurements);

} // namespace mstt::tracking
