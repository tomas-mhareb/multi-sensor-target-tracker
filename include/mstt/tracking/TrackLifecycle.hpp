#pragma once

#include <string_view>

/// Track confirmation and deletion (V0.6, SYS-008).
///
/// **What this is for.** V0.5 initiated a track for every unassociated measurement and
/// deleted none. On a clutter-free scenario that is benign; on `F_false_alarms`, where
/// roughly four of every five measurements correspond to nothing, it is fatal -- the
/// track list grows until the configured ceiling stops the run. Something has to
/// decide which new tracks are real and when an old one has stopped being real, and
/// neither question is answerable from one scan.
///
/// **The rule.** A track begins *tentative*. It becomes *confirmed* once it has
/// accumulated M detections within its first N scans, and is *deleted* if it fails to.
/// A track of either status is deleted after K consecutive scans in which it received
/// no measurement. M, N and K are the letters SYS-008 uses and are configurable.
///
/// **A miss is a scan that arrived and the track did not claim.** This is the property
/// that most shapes what the rule can do, and it was measured rather than assumed. On
/// `E_missed_detections` -- detection probability 0.60, no false alarms -- the
/// measurement stream holds 347 scans of exactly one measurement each, with gaps of up
/// to 1.0 s between them. A scan in which the radar detected nothing is not an empty
/// scan in the file; it is an *absent* scan. So a track coasting through such a gap
/// accumulates no misses at all, and K never fires there. That is the correct
/// behaviour: the track should coast, and ADR-010's continuous-time process noise
/// makes predicting across the whole gap identical to predicting through it step by
/// step. K fires when some *other* measurement keeps a scan arriving -- clutter, as in
/// `F_false_alarms` where all 601 scans are present, or another target, as in
/// `C_multi_target` where nine other tracks keep the scans coming. See ADR-016.
///
/// **The functions here are pure.** Counters in, counters or a status out. They touch
/// no filter, no measurement and no track list, so the lifecycle can be tested by
/// stating a sequence of hits and misses rather than by constructing a scan. The
/// tracker keeps ownership of its tracks and calls these; a separate TrackManager
/// owning the same vector would split that ownership between two classes for no gain.
namespace mstt::tracking {

/// Where a track is in its life.
enum class TrackStatus {
    /// Initiated, not yet believed. Competes for measurements exactly as a confirmed
    /// track does -- see MultiTargetTracker for why withholding that would starve real
    /// targets -- but is not reported as a track anyone should act on.
    Tentative,
    /// Accumulated M detections within N scans.
    Confirmed,
    /// Removed. An absorbing state: nothing revives a deleted track, and a later
    /// measurement in the same place initiates a new one with a new identity. That is
    /// deliberate -- reviving would claim a continuity the tracker cannot justify, and
    /// SYS-012's track-continuity metric would then be measuring the revival rule
    /// rather than the tracker.
    Deleted
};

/// Lowercase name, as written to tracks.jsonl and to the log.
[[nodiscard]] std::string_view to_string(TrackStatus status);

/// M, N and K.
struct TrackLifecycleConfig {
    /// M: detections required to confirm, counting the one that initiated the track.
    ///
    /// Counting the initiating measurement is the only consistent choice: it is a
    /// detection, and it is the reason the track exists. M = 1 therefore means
    /// "confirm on initiation", which is V0.5's behaviour plus deletion, and is a
    /// legal if undefended configuration.
    int confirm_hits = 3;

    /// N: scans the track has to reach M in, counting the one it was initiated in.
    ///
    /// Three of five is the common textbook choice and is what the defaults use. On
    /// `F_false_alarms` a track started by a false alarm would need two further
    /// clutter returns inside its own gate within four scans; the clutter density
    /// there makes that extremely unlikely, which is the whole mechanism by which
    /// confirmation suppresses false tracks.
    int confirm_window_scans = 5;

    /// K: consecutive scans without a measurement after which a track is deleted.
    ///
    /// Applies to tentative and confirmed tracks alike. Four, so that a confirmed
    /// track on a 0.95-detection sensor survives an ordinary run of bad luck -- four
    /// consecutive misses there has probability 6.25e-6 per scan -- while a track
    /// whose target has left the scene does not linger.
    int delete_misses = 4;

    /// @throws std::invalid_argument naming the offending value.
    ///
    /// Rejects N < M, which deserves naming: such a configuration can never confirm
    /// anything. A track would reach at most N hits by scan N, be short of M, and be
    /// deleted -- every track, every time, leaving a run that completes successfully
    /// and reports nothing. A silent empty result is worse than a refusal.
    void validate() const;
};

/// A track's lifecycle counters. Initialized for a track just initiated: one
/// detection, in one scan.
struct TrackLifecycleCounters {
    /// Measurements associated with this track, including the initiating one.
    int hits = 1;
    /// Scans this track has existed through, including the one that initiated it.
    int scans = 1;
    /// Scans since the last measurement. Reset by a hit, not decayed.
    int consecutive_misses = 0;
};

/// What a scan did for one track.
enum class ScanOutcome {
    /// A measurement was associated with it.
    Hit,
    /// A scan arrived and this track received nothing from it. Not the same as a scan
    /// that never arrived -- see the note at the top of this file.
    Miss
};

/// Apply one scan's outcome to a track's counters.
[[nodiscard]] TrackLifecycleCounters advance(TrackLifecycleCounters counters, ScanOutcome outcome);

/// Decide a track's status from its counters.
///
/// Confirmation is tested before deletion, so a tentative track that reaches M on the
/// very last scan of its window confirms rather than being deleted for having taken
/// all of it.
///
/// @param current The status before this scan. Deleted is absorbing.
[[nodiscard]] TrackStatus next_status(TrackStatus current, const TrackLifecycleCounters& counters,
                                      const TrackLifecycleConfig& config);

} // namespace mstt::tracking
