#pragma once

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/io/Measurement.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/logging/Logger.hpp"
#include "mstt/tracking/Association.hpp"
#include "mstt/tracking/KalmanFilter.hpp"
#include "mstt/tracking/TrackLifecycle.hpp"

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
/// **Tracks are initiated, confirmed and deleted (V0.6).** An unassociated measurement
/// is either clutter or a new target and no single scan can tell them apart, so the
/// tracker stops trying to: it initiates a *tentative* track and lets the next few
/// scans decide. See TrackLifecycle.hpp for the rule and ADR-016 for why a miss is
/// defined as a scan that arrived rather than a detection that did not.
///
/// **The gate stays at 0.9999, and track management is not what decides that.** The
/// expectation going into V0.6 was that confirmation and deletion would let the gate
/// return to the textbook 0.99, since a duplicate started by a rejected measurement
/// would now fail to confirm and be deleted. Half of that is true: the duplicates do
/// get deleted, so V0.5's unbounded growth is gone. The conclusion was wrong anyway,
/// because a measured sweep showed 0.99 is strictly *worse* -- see ADR-017.
///
/// The reason is that a rejected measurement does not merely create a track that dies.
/// It creates a *competitor*. A freshly initiated track carries the full
/// initial_velocity_sigma_mps prior, so its S is large, so its NIS is small whatever
/// the prediction -- and the assignment minimises NIS. The fresh track therefore
/// outbids the mature one for the next real detection, the mature track starves, and
/// the target is handed to a new identity. Confirmed tracks held, by gate:
///
///     gate p    C_multi_target   D_crossing   F_false_alarms
///     0.99       12 of 10         2 of 2       6 confirmed ever, 1 target
///     0.999      11 of 10         2 of 2       2 confirmed ever
///     0.9999     10 of 10         2 of 2       3 confirmed ever
///
/// Tightening the gate makes it worse on every scenario, monotonically. The fix is to
/// the association cost, not to the gate or the lifecycle, and is deferred to its own
/// version: ADR-017 records the root cause and the designed remedy.
///
/// **All tracks compete for measurements, tentative and confirmed alike.** Withholding
/// measurements from tentative tracks would be self-defeating: a real target's
/// tentative track would starve while its own detections initiated fresh tracks beside
/// it, and it could never confirm. Status governs what is reported and what is
/// deleted, never what may be associated.
///
/// **Every track reaches the output, carrying its status.** SYS-012's false-track
/// count cannot be computed from a file that has already hidden the false tracks.
/// Scoring filters; the file records.
namespace mstt::tracking {

struct MultiTargetTrackerConfig {
    /// q for the process noise model, m^2/s^3. See ADR-010 and ADR-014.
    double process_noise_intensity_mps3 = 0.5;

    /// One-sigma prior on each velocity component at track initiation, m/s.
    double initial_velocity_sigma_mps = 20.0;

    /// Probability that a correct measurement falls inside its own track's gate.
    ///
    /// **0.9999 rather than the textbook 0.99, and at V0.6 for a different reason than
    /// at V0.5.** V0.5 widened the gate because every legitimate rejection became a
    /// permanent duplicate track, with no deletion rule to clear it: measured on
    /// G_single_clean, the tracker ended with three tracks for one target and a mean
    /// NIS of 1.22 against the correct 1.87. That reason is gone. At 0.99 V0.6
    /// initiates nine tracks on the same scenario and deletes eight, ending with one.
    ///
    /// It stays at 0.9999 because tightening it is still worse, for a cause that has
    /// nothing to do with the lifecycle: a rejected measurement initiates a fresh
    /// track whose large covariance lets it outbid the mature track it was rejected
    /// from. See the note at the top of this file for the measured sweep, and ADR-017
    /// for the root cause and the fix.
    ///
    /// A further consequence worth knowing: the gate truncates the NIS distribution
    /// SYS-006 measures, so the expected mean NIS is not 2.0 but the truncated mean --
    /// 1.9070 at p = 0.99, 1.9982 at p = 0.9999. The scoring tooling reads this value
    /// from tracker_config.json for exactly that reason.
    double gate_probability = 0.9999;

    /// M, N and K. See TrackLifecycle.hpp.
    TrackLifecycleConfig lifecycle;

    /// Hard ceiling on simultaneous tracks.
    ///
    /// Still not a tuning parameter but a guard, and still worth keeping now that
    /// deletion exists. Deletion bounds the track count at roughly the clutter rate
    /// times N; a misconfiguration -- N far too long, or a gate so wide that every
    /// false alarm reaches M -- can defeat that, and a run that would otherwise
    /// exhaust memory should fail with a sentence naming the cause instead.
    std::size_t max_tracks = 500;
};

/// One track: a filter, its identity, when it was last touched, and where it is in
/// its life.
struct Track {
    int track_id = 0;
    KalmanFilter filter;
    double last_update_t_s = 0.0;
    TrackStatus status = TrackStatus::Tentative;
    TrackLifecycleCounters lifecycle;
};

class MultiTargetTracker {
public:
    /// @param logger Optional. A null logger is the absence of logging, not a logger
    ///        that discards: the call sites read `if (log_)`, which costs nothing and
    ///        is honest about a tracker that was given nowhere to speak. Every test
    ///        that does not care about the log passes nothing.
    /// @throws std::invalid_argument if the lifecycle configuration cannot confirm a
    ///         track -- validated here rather than on first use, so a bad M/N/K is
    ///         reported before a run begins instead of after it has produced nothing.
    MultiTargetTracker(MultiTargetTrackerConfig config,
                       std::map<std::string, core::CartesianPoint> sensor_positions,
                       logging::Logger* logger = nullptr);

    /// Run one association-and-update cycle over a scan.
    ///
    /// Every track is predicted to the scan's timestamp, the gated cost matrix is
    /// built, the assignment is solved globally, and each paired track is updated.
    /// Unassociated measurements initiate tracks.
    ///
    /// @param scan Measurements sharing one timestamp and one sensor. An empty scan is
    ///        returned from untouched -- see ADR-016: in practice a scan in which the
    ///        radar detected nothing is absent from the stream rather than present and
    ///        empty, and a track coasting across such a gap must not be charged a miss
    ///        for it.
    /// @return One record per track touched this scan, ascending by track id: an
    ///         `init` for each track started, an `update` for each track given a
    ///         measurement, and a `delete` for each track whose life ended here. A
    ///         track given a measurement and then deleted on the same scan produces
    ///         both, which is the honest account of what happened to it.
    /// @throws std::invalid_argument if the scan mixes timestamps or sensors, if a
    ///         measurement is not a polar radar measurement, or if the sensor's
    ///         position is unknown.
    /// @throws std::runtime_error if the track ceiling is reached.
    std::vector<io::TrackRecord> process_scan(const std::vector<io::Measurement>& scan);

    [[nodiscard]] std::size_t track_count() const noexcept { return tracks_.size(); }

    /// Tracks currently held that have confirmed. The figure a run should be judged on:
    /// the remainder are candidates the tracker has not yet committed to.
    [[nodiscard]] std::size_t confirmed_track_count() const noexcept;

    [[nodiscard]] long long tracks_initiated() const noexcept { return tracks_initiated_; }

    [[nodiscard]] long long tracks_confirmed() const noexcept { return tracks_confirmed_; }

    [[nodiscard]] long long tracks_deleted() const noexcept { return tracks_deleted_; }

    /// Tracks deleted for failing to reach M within N scans, as opposed to those
    /// deleted for K consecutive misses. Separated because the two say different
    /// things: the first counts clutter the tracker declined to believe, the second
    /// counts targets it lost.
    [[nodiscard]] long long tracks_deleted_unconfirmed() const noexcept {
        return tracks_deleted_unconfirmed_;
    }

    [[nodiscard]] long long measurements_unassociated() const noexcept {
        return measurements_unassociated_;
    }

    [[nodiscard]] const std::vector<Track>& tracks() const noexcept { return tracks_; }

private:
    [[nodiscard]] core::CartesianPoint sensor_position(const std::string& sensor_id) const;

    MultiTargetTrackerConfig config_;
    std::map<std::string, core::CartesianPoint> sensor_positions_;
    logging::Logger* logger_ = nullptr;
    std::vector<Track> tracks_;
    int next_track_id_ = 1;
    long long tracks_initiated_ = 0;
    long long tracks_confirmed_ = 0;
    long long tracks_deleted_ = 0;
    long long tracks_deleted_unconfirmed_ = 0;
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
