#pragma once

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/io/Measurement.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/logging/Logger.hpp"
#include "mstt/sensors/CameraMeasurementModel.hpp"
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
/// **Association minimises nis + ln|S| and gates on the NIS alone (V0.7, ADR-018).**
/// Until V0.7 it minimised the NIS, and ADR-017 found the consequence: a rejected
/// measurement does not merely create a track that dies, it creates a *competitor*. A
/// freshly initiated track carries the full initial_velocity_sigma_mps prior, so its S
/// is wide and its NIS small whatever its prediction, and it outbid the mature track
/// for the next real detection until the mature track starved and the target was
/// handed to a new identity. The ln|S| term charges each track for the area of its own
/// uncertainty ellipse, which is exactly the advantage the NIS handed out free.
///
/// ln|S| is charged **per pair**, not per track. ADR-004's converted radar measurement
/// has |R_xy| = r^2 sigma_r^2 sigma_theta^2, so S = H P H' + R_j depends on the
/// measurement's range as well as on the track; on F_false_alarms the spread in ln|R|
/// alone is 19.447, more than the whole gate.
///
/// Confirmed tracks over the run, before and after, same runs and same scorer:
///
///     gate p    C_multi_target (10)   D_crossing (2)   E_missed (1)   F_false_alarms (1)
///     0.99         24 -> 14              6 -> 3            4 -> 1          6 -> 3
///     0.999        12 -> 10              2 -> 2            1 -> 1          2 -> 2
///     0.9999       10 -> 10              2 -> 2            1 -> 1          3 -> 3
///
/// On F at 0.99 the target was held by three identities in turn under V0.6 and by one
/// for the whole run under V0.7.
///
/// **All tracks compete for measurements, tentative and confirmed alike.** Withholding
/// measurements from tentative tracks would be self-defeating: a real target's
/// tentative track would starve while its own detections initiated fresh tracks beside
/// it, and it could never confirm. Status governs what is reported and what is
/// deleted, never what may be associated.
///
/// **A camera refines tracks; it never starts, confirms or deletes one (V0.9,
/// ADR-023).** A pixel column fixes a line of sight with no range, so it cannot place
/// a new track, and every track anywhere along that line matches it equally, so it is
/// weak evidence that a track exists. Camera frames therefore update the state of the
/// tracks the camera can see and leave every lifecycle counter alone: M, N and K stay
/// counted in the initiating sensor's scans, which is the unit ADR-020 measured them
/// in. Tracks the camera cannot see -- behind it, or projecting outside the image --
/// are left out of the camera's association entirely rather than gated out of it.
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
    /// **0.999 since V0.8, and the reason has changed at every version since V0.5.**
    /// V0.5 opened the gate to 0.9999 because every legitimate rejection became a
    /// permanent duplicate track. V0.6's lifecycle cleared those, and the gate stayed
    /// wide because a rejected detection seeded a competitor that stole the mature
    /// track's target (ADR-017). V0.7's association cost removed that (ADR-018), and
    /// the gate still stayed, because on V0.7's metrics 0.999 was not a measured
    /// improvement.
    ///
    /// V0.8's metrics say it is (ADR-020). Measured over forty clutter fields of
    /// F_false_alarms, moving from 0.9999 to 0.999 cuts **false tracks from 21 to 12**
    /// -- fewer on 8 fields and more on none -- because a narrower gate lets fewer
    /// clutter returns confirm a tentative clutter track. It changes no identity switch
    /// on any field. Its one cost is that a few more of a target's detections are
    /// rejected and go to tentative tracks: coverage falls by 0.085 percentage points
    /// on average, and on all forty fields that is the whole of the continuity loss.
    ///
    /// It is not tightened further. At 0.99 false tracks fall again, to 6, but
    /// identity switches rise from 2 to 52 and the worst continuity on one field falls
    /// to 0.4975: every rejected target detection starts a tentative track on the
    /// target, and nothing in the cost prices how unlikely a one-scan-old track is to
    /// exist (ADR-018). That is the defect to fix before going tighter.
    ///
    /// A further consequence worth knowing: the gate truncates the NIS distribution
    /// SYS-006 measures, so the expected mean NIS is not 2.0 but the truncated mean --
    /// 1.9070 at p = 0.99, 1.9862 at p = 0.999, 1.9982 at p = 0.9999. The scoring
    /// tooling reads this value from tracker_config.json for exactly that reason.
    double gate_probability = 0.999;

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
    /// @param cameras Each camera's pose and intrinsics, keyed by sensor id (V0.9).
    ///        Empty for a radar-only run.
    MultiTargetTracker(MultiTargetTrackerConfig config,
                       std::map<std::string, core::CartesianPoint> sensor_positions,
                       std::map<std::string, sensors::PinholeCamera> cameras = {},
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
    /// A camera scan (V0.9) updates the tracks it can see and nothing else: no track
    ///         is initiated from it and no lifecycle counter moves; see ADR-023.
    ///
    /// @throws std::invalid_argument if the scan mixes timestamps or sensors, if a
    ///         measurement is neither a polar radar measurement nor an image-column
    ///         camera measurement, or if the sensor's position or camera is unknown.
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

    /// Radar measurements no track took, each of which initiated a track.
    [[nodiscard]] long long measurements_unassociated() const noexcept {
        return measurements_unassociated_;
    }

    /// Camera measurements that updated a track (V0.9).
    [[nodiscard]] long long camera_updates() const noexcept { return camera_updates_; }

    /// Camera measurements no visible track took (V0.9). Discarded, not initiated:
    /// clutter, a target with no track yet, or a detection beyond every gate.
    [[nodiscard]] long long camera_measurements_unassociated() const noexcept {
        return camera_measurements_unassociated_;
    }

    [[nodiscard]] const std::vector<Track>& tracks() const noexcept { return tracks_; }

private:
    [[nodiscard]] core::CartesianPoint sensor_position(const std::string& sensor_id) const;
    [[nodiscard]] const sensors::PinholeCamera& camera(const std::string& sensor_id) const;
    void predict_tracks_to(double t_s);
    std::vector<io::TrackRecord> process_camera_scan(const std::vector<io::Measurement>& scan,
                                                     const sensors::PinholeCamera& camera);

    MultiTargetTrackerConfig config_;
    std::map<std::string, core::CartesianPoint> sensor_positions_;
    std::map<std::string, sensors::PinholeCamera> cameras_;
    logging::Logger* logger_ = nullptr;
    std::vector<Track> tracks_;
    int next_track_id_ = 1;
    long long tracks_initiated_ = 0;
    long long tracks_confirmed_ = 0;
    long long tracks_deleted_ = 0;
    long long tracks_deleted_unconfirmed_ = 0;
    long long measurements_unassociated_ = 0;
    long long camera_updates_ = 0;
    long long camera_measurements_unassociated_ = 0;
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
