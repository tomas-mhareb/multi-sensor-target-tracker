#include "mstt/tracking/TrackLifecycle.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

// SYS-008. The lifecycle is a state machine over three integers, so it is tested by
// stating a sequence of hits and misses rather than by building scans -- which is the
// reason these are free functions over counters and not methods on a tracker.
//
// The notation below is a string: 'H' for a scan in which this track was given a
// measurement, 'M' for a scan that arrived and gave it none. The first character is
// the scan that initiated the track and is always a hit, because the measurement that
// initiated it is a detection.

namespace {

using mstt::tracking::advance;
using mstt::tracking::next_status;
using mstt::tracking::ScanOutcome;
using mstt::tracking::to_string;
using mstt::tracking::TrackLifecycleConfig;
using mstt::tracking::TrackLifecycleCounters;
using mstt::tracking::TrackStatus;

/// What the tracker does: advance the counters, then re-decide the status, once per
/// scan. Returns the status after every scan, starting with the initiating one.
std::vector<TrackStatus> replay(const std::string& outcomes, const TrackLifecycleConfig& config) {
    EXPECT_FALSE(outcomes.empty());
    EXPECT_EQ(outcomes.front(), 'H') << "a track is initiated by a detection";

    TrackLifecycleCounters counters;
    TrackStatus status = next_status(TrackStatus::Tentative, counters, config);
    std::vector<TrackStatus> history{status};

    for (std::size_t i = 1; i < outcomes.size(); ++i) {
        counters = advance(counters, outcomes[i] == 'H' ? ScanOutcome::Hit : ScanOutcome::Miss);
        status = next_status(status, counters, config);
        history.push_back(status);
    }
    return history;
}

TrackStatus final_status(const std::string& outcomes, const TrackLifecycleConfig& config) {
    return replay(outcomes, config).back();
}

/// M = 3, N = 5, K = 4.
TrackLifecycleConfig defaults() {
    return TrackLifecycleConfig{};
}

TEST(TrackStatus, HasAStableLowercaseName) {
    // Written into tracks.jsonl and into the log, so the names are part of a schema.
    EXPECT_EQ(to_string(TrackStatus::Tentative), "tentative");
    EXPECT_EQ(to_string(TrackStatus::Confirmed), "confirmed");
    EXPECT_EQ(to_string(TrackStatus::Deleted), "deleted");
}

TEST(TrackLifecycleConfig, DefaultsAreThreeOfFiveAndFour) {
    const TrackLifecycleConfig config = defaults();
    EXPECT_EQ(config.confirm_hits, 3);
    EXPECT_EQ(config.confirm_window_scans, 5);
    EXPECT_EQ(config.delete_misses, 4);
    EXPECT_NO_THROW(config.validate());
}

TEST(TrackLifecycleConfig, RejectsNonPositiveParameters) {
    TrackLifecycleConfig config = defaults();
    config.confirm_hits = 0;
    EXPECT_THROW(config.validate(), std::invalid_argument);

    config = defaults();
    config.confirm_window_scans = 0;
    EXPECT_THROW(config.validate(), std::invalid_argument);

    config = defaults();
    config.delete_misses = 0;
    EXPECT_THROW(config.validate(), std::invalid_argument);

    config = defaults();
    config.delete_misses = -1;
    EXPECT_THROW(config.validate(), std::invalid_argument);
}

TEST(TrackLifecycleConfig, RejectsAWindowShorterThanTheHitsItDemands) {
    // The failure this prevents is a run that completes and reports nothing: with
    // N < M no track can ever confirm, because a track gathers at most one detection
    // per scan.
    TrackLifecycleConfig config = defaults();
    config.confirm_hits = 4;
    config.confirm_window_scans = 3;
    EXPECT_THROW(config.validate(), std::invalid_argument);

    config.confirm_window_scans = 4;
    EXPECT_NO_THROW(config.validate()) << "N == M is achievable: every scan a hit";
}

TEST(TrackLifecycle, ATrackBeginsTentative) {
    EXPECT_EQ(replay("H", defaults()).front(), TrackStatus::Tentative);
}

TEST(TrackLifecycle, ConfirmsOnTheMthDetection) {
    const std::vector<TrackStatus> history = replay("HHH", defaults());
    ASSERT_EQ(history.size(), 3U);
    EXPECT_EQ(history[0], TrackStatus::Tentative);
    EXPECT_EQ(history[1], TrackStatus::Tentative) << "two detections is not three";
    EXPECT_EQ(history[2], TrackStatus::Confirmed);
}

TEST(TrackLifecycle, TheInitiatingDetectionCountsTowardsM) {
    // Two further detections, not three. The measurement that created the track is a
    // detection and is the reason the track exists.
    TrackLifecycleConfig config = defaults();
    config.confirm_hits = 3;
    EXPECT_EQ(final_status("HHH", config), TrackStatus::Confirmed);
}

TEST(TrackLifecycle, ConfirmsWithMissesInsideTheWindow) {
    // M = 3 within N = 5: H M H M H reaches three detections on scan 5.
    const std::vector<TrackStatus> history = replay("HMHMH", defaults());
    ASSERT_EQ(history.size(), 5U);
    EXPECT_EQ(history[3], TrackStatus::Tentative);
    EXPECT_EQ(history[4], TrackStatus::Confirmed)
        << "reaching M on the last scan of the window must confirm, not delete";
}

TEST(TrackLifecycle, ConfirmsOnTheLastScanOfTheWindowRatherThanBeingDeletedForUsingItAll) {
    // The ordering inside next_status is what this pins down. Both conditions are true
    // on this scan: hits has reached M, and scans has reached N.
    TrackLifecycleConfig config = defaults();
    config.confirm_hits = 3;
    config.confirm_window_scans = 3;
    config.delete_misses = 4;
    EXPECT_EQ(final_status("HHH", config), TrackStatus::Confirmed);
}

TEST(TrackLifecycle, DeletesATentativeTrackThatMissesTheWindow) {
    // Two detections in five scans, with K raised out of the way so only the window
    // rule can fire.
    TrackLifecycleConfig config = defaults();
    config.delete_misses = 99;
    const std::vector<TrackStatus> history = replay("HHMMM", config);
    ASSERT_EQ(history.size(), 5U);
    EXPECT_EQ(history[3], TrackStatus::Tentative) << "still inside the window on scan 4";
    EXPECT_EQ(history[4], TrackStatus::Deleted);
}

TEST(TrackLifecycle, DeletesAfterKConsecutiveMisses) {
    // M lowered so the track confirms first, and N raised out of the way, so only the
    // consecutive-miss rule can fire.
    TrackLifecycleConfig config = defaults();
    config.confirm_hits = 2;
    config.confirm_window_scans = 99;
    config.delete_misses = 3;

    const std::vector<TrackStatus> history = replay("HHMMM", config);
    ASSERT_EQ(history.size(), 5U);
    EXPECT_EQ(history[1], TrackStatus::Confirmed);
    EXPECT_EQ(history[3], TrackStatus::Confirmed) << "two misses is not three";
    EXPECT_EQ(history[4], TrackStatus::Deleted);
}

TEST(TrackLifecycle, DeletesATentativeTrackOnKMissesToo) {
    // The deletion rule is not reserved for confirmed tracks. On F_false_alarms this
    // is the rule that clears a false-alarm track before its window even closes.
    TrackLifecycleConfig config = defaults();
    config.confirm_window_scans = 99;
    config.delete_misses = 2;
    const std::vector<TrackStatus> history = replay("HMM", config);
    ASSERT_EQ(history.size(), 3U);
    EXPECT_EQ(history[1], TrackStatus::Tentative);
    EXPECT_EQ(history[2], TrackStatus::Deleted);
}

TEST(TrackLifecycle, AHitResetsTheConsecutiveMissCount) {
    // Reset, not decayed. Three misses, a detection, three more misses is not six.
    TrackLifecycleConfig config = defaults();
    config.confirm_hits = 2;
    config.confirm_window_scans = 99;
    config.delete_misses = 4;
    EXPECT_EQ(final_status("HHMMMHMMM", config), TrackStatus::Confirmed);
    EXPECT_EQ(final_status("HHMMMM", config), TrackStatus::Deleted);
}

TEST(TrackLifecycle, AConfirmedTrackIsNeverDeletedByTheWindow) {
    // N bounds a tentative track's life, not a confirmed one's. A confirmed track
    // running for a thousand scans is the normal case.
    const TrackLifecycleConfig config = defaults();
    std::string outcomes = "HHH";
    outcomes += std::string(200, 'H');
    EXPECT_EQ(final_status(outcomes, config), TrackStatus::Confirmed);
}

TEST(TrackLifecycle, DeletionIsAbsorbing) {
    // Nothing revives a deleted track. A later measurement in the same place initiates
    // a new one with a new identity, so SYS-012's continuity metric measures the
    // tracker rather than a revival rule.
    TrackLifecycleConfig config = defaults();
    config.delete_misses = 2;
    config.confirm_window_scans = 99;
    const std::vector<TrackStatus> history = replay("HMMHHHHHH", config);
    EXPECT_EQ(history[2], TrackStatus::Deleted);
    for (std::size_t i = 2; i < history.size(); ++i) {
        EXPECT_EQ(history[i], TrackStatus::Deleted) << "revived at scan " << i + 1;
    }
}

TEST(TrackLifecycle, ConfirmsOnInitiationWhenMIsOne) {
    // A legal if undefended configuration: V0.5's behaviour plus deletion.
    TrackLifecycleConfig config = defaults();
    config.confirm_hits = 1;
    EXPECT_EQ(replay("H", config).front(), TrackStatus::Confirmed);
}

TEST(TrackLifecycle, ATrackInitiatedAndNeverSeenAgainIsDeletedUnderTheDefaults) {
    // This is the whole point of the version. Under V0.5 this track lived forever,
    // and on F_false_alarms roughly four measurements per scan each created one.
    const std::vector<TrackStatus> history = replay("HMMMM", defaults());
    ASSERT_EQ(history.size(), 5U);
    EXPECT_EQ(history[3], TrackStatus::Tentative);
    EXPECT_EQ(history[4], TrackStatus::Deleted) << "deleted on scan 5 of 5";
}

TEST(TrackLifecycleCounters, StartAtOneDetectionInOneScan) {
    const TrackLifecycleCounters counters;
    EXPECT_EQ(counters.hits, 1);
    EXPECT_EQ(counters.scans, 1);
    EXPECT_EQ(counters.consecutive_misses, 0);
}

TEST(TrackLifecycleCounters, AdvanceIsPure) {
    // The counters are passed by value and returned. A caller holding the old ones
    // still holds the old ones, which is what lets the tracker decide and then commit.
    const TrackLifecycleCounters before;
    const TrackLifecycleCounters after = advance(before, ScanOutcome::Miss);
    EXPECT_EQ(before.scans, 1);
    EXPECT_EQ(before.consecutive_misses, 0);
    EXPECT_EQ(after.scans, 2);
    EXPECT_EQ(after.consecutive_misses, 1);
    EXPECT_EQ(after.hits, 1);
}

TEST(TrackLifecycle, EveryOutcomeSequenceUpToTwelveScansObeysTheStatedRules) {
    // Exhaustive over 2^11 sequences. The replay above is one reading of the rules;
    // this asserts the rules themselves against every history, so an implementation
    // that happened to satisfy the hand-written cases above and not the rule is
    // caught.
    const TrackLifecycleConfig config = defaults();
    constexpr int kMaxExtraScans = 11;

    for (int mask_bits = 0; mask_bits <= kMaxExtraScans; ++mask_bits) {
        for (int mask = 0; mask < (1 << mask_bits); ++mask) {
            std::string outcomes = "H";
            for (int bit = 0; bit < mask_bits; ++bit) {
                outcomes += ((mask >> bit) & 1) != 0 ? 'H' : 'M';
            }

            const std::vector<TrackStatus> history = replay(outcomes, config);
            ASSERT_EQ(history.size(), outcomes.size()) << outcomes;

            int hits = 0;
            int misses = 0;
            bool should_be_deleted = false;
            bool should_be_confirmed = false;

            for (std::size_t scan = 0; scan < outcomes.size(); ++scan) {
                if (outcomes[scan] == 'H') {
                    ++hits;
                    misses = 0;
                } else {
                    ++misses;
                }
                const int scan_number = static_cast<int>(scan) + 1;

                if (!should_be_deleted) {
                    if (!should_be_confirmed && hits >= config.confirm_hits) {
                        should_be_confirmed = true;
                    }
                    // The two ways to die: K misses in a row, or the confirmation
                    // window running out first.
                    const bool missed_out = misses >= config.delete_misses;
                    const bool window_expired =
                        !should_be_confirmed && scan_number >= config.confirm_window_scans;
                    if (missed_out || window_expired) {
                        should_be_deleted = true;
                    }
                }

                TrackStatus expected = TrackStatus::Tentative;
                if (should_be_deleted) {
                    expected = TrackStatus::Deleted;
                } else if (should_be_confirmed) {
                    expected = TrackStatus::Confirmed;
                }
                ASSERT_EQ(history[scan], expected)
                    << "sequence " << outcomes << " at scan " << scan_number;
            }
        }
    }
}

} // namespace
