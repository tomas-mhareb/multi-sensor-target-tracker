#include "mstt/tracking/MultiTargetTracker.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {

using mstt::core::CartesianPoint;
using mstt::io::Measurement;
using mstt::io::TrackRecord;
using mstt::tracking::group_into_scans;
using mstt::tracking::MultiTargetTracker;
using mstt::tracking::MultiTargetTrackerConfig;

std::map<std::string, CartesianPoint> origin_sensor() {
    return {{"radar_0", CartesianPoint{0.0, 0.0}}};
}

/// A radar measurement of a target at (x, y), seen from a sensor at the origin.
Measurement radar_at(const long long meas_id, const double t_s, const double x, const double y) {
    Measurement measurement;
    measurement.meas_id = meas_id;
    measurement.t_s = t_s;
    measurement.sensor_id = "radar_0";
    measurement.sensor_type = "radar";
    measurement.frame = "polar";
    measurement.value_names = {"range_m", "bearing_rad"};
    measurement.values = {std::hypot(x, y), std::atan2(y, x)};
    Eigen::MatrixXd covariance(2, 2);
    // std::acos(-1.0) rather than M_PI, which is POSIX and not guaranteed under
    // -std=c++17 -Wpedantic. It happens to be available through libstdc++ today; the
    // first Linux build of this project failed on a compiler assumption of exactly
    // this kind, so the standard spelling is cheap insurance.
    const double bearing_sigma = std::acos(-1.0) / 180.0;
    covariance << 4.0, 0.0, 0.0, bearing_sigma * bearing_sigma;
    measurement.covariance = covariance;
    return measurement;
}

MultiTargetTracker make_tracker() {
    return MultiTargetTracker(MultiTargetTrackerConfig{}, origin_sensor());
}

} // namespace

TEST(GroupIntoScans, SplitsOnTimestamp) {
    const std::vector<Measurement> stream = {
        radar_at(0, 0.0, 100.0, 0.0), radar_at(1, 0.0, 100.0, 50.0), radar_at(2, 0.1, 101.0, 0.0)};

    const auto scans = group_into_scans(stream);

    ASSERT_EQ(scans.size(), 2U);
    EXPECT_EQ(scans[0].size(), 2U);
    EXPECT_EQ(scans[1].size(), 1U);
}

TEST(GroupIntoScans, SplitsOnSensorEvenAtTheSameInstant) {
    // Two sensors reporting the same instant is ordinary from V0.9, and each has its
    // own measurement model and its own set of returns. They are separate scans.
    std::vector<Measurement> stream = {radar_at(0, 0.0, 100.0, 0.0), radar_at(1, 0.0, 200.0, 0.0)};
    stream[1].sensor_id = "radar_1";

    const auto scans = group_into_scans(stream);

    EXPECT_EQ(scans.size(), 2U);
}

TEST(GroupIntoScans, HandlesAnEmptyStream) {
    EXPECT_TRUE(group_into_scans({}).empty());
}

TEST(MultiTargetTracker, InitiatesOneTrackPerUnassociatedMeasurement) {
    auto tracker = make_tracker();

    const auto records =
        tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0), radar_at(1, 0.0, 0.0, 300.0)});

    EXPECT_EQ(tracker.track_count(), 2U);
    EXPECT_EQ(tracker.tracks_initiated(), 2);
    ASSERT_EQ(records.size(), 2U);
    EXPECT_EQ(records[0].kind, "init");
    EXPECT_EQ(records[1].kind, "init");
}

TEST(MultiTargetTracker, KeepsTwoWellSeparatedTargetsOnTheirOwnTracks) {
    auto tracker = make_tracker();
    // Two targets 300 m apart, both moving east at 10 m/s. Nothing about this is
    // ambiguous, so a tracker that confuses them is broken rather than unlucky.
    for (int step = 0; step <= 20; ++step) {
        const double t_s = 0.1 * step;
        const double x = 300.0 + 10.0 * t_s;
        tracker.process_scan(
            {radar_at(step * 2, t_s, x, 0.0), radar_at(step * 2 + 1, t_s, x, 300.0)});
    }

    EXPECT_EQ(tracker.track_count(), 2U);
    EXPECT_EQ(tracker.tracks_initiated(), 2) << "a third track means association failed";

    // Each track should sit near one of the two truths, and not near the same one.
    const auto& tracks = tracker.tracks();
    const double y0 = tracks[0].filter.state()(mstt::core::kIdxY);
    const double y1 = tracks[1].filter.state()(mstt::core::kIdxY);
    EXPECT_GT(std::abs(y0 - y1), 250.0);
}

TEST(MultiTargetTracker, ASecondScanUpdatesRatherThanInitiates) {
    auto tracker = make_tracker();
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});

    const auto records = tracker.process_scan({radar_at(1, 0.1, 301.0, 0.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_EQ(records[0].kind, "update");
    EXPECT_EQ(tracker.track_count(), 1U);
    EXPECT_GT(records[0].nis, 0.0);
}

TEST(MultiTargetTracker, AnEmptyScanTouchesNothing) {
    // The radar detected nothing. Tracks are not predicted: there is no timestamp to
    // predict to, and the next real scan predicts across the whole elapsed interval
    // in one step. ADR-010's continuous-time Q makes those two routes identical,
    // which is the property that decision was taken for.
    auto tracker = make_tracker();
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});

    EXPECT_TRUE(tracker.process_scan({}).empty());
    EXPECT_EQ(tracker.track_count(), 1U);
}

TEST(MultiTargetTracker, RecordsComeBackOrderedByTrackId) {
    // The writer appends in the order given, and tracks.jsonl is compared byte for
    // byte across reruns (SYS-003). An order that depended on the assignment would
    // make the file depend on it too.
    auto tracker = make_tracker();
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0), radar_at(1, 0.0, 0.0, 300.0),
                          radar_at(2, 0.0, -300.0, 0.0)});

    const auto records =
        tracker.process_scan({radar_at(3, 0.1, 0.0, 301.0), radar_at(4, 0.1, 301.0, 0.0),
                              radar_at(5, 0.1, -301.0, 0.0)});

    ASSERT_EQ(records.size(), 3U);
    EXPECT_LT(records[0].track_id, records[1].track_id);
    EXPECT_LT(records[1].track_id, records[2].track_id);
}

TEST(MultiTargetTracker, AMissedDetectionLeavesTheTrackAliveAndCountsTheMiss) {
    auto tracker = make_tracker();
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});
    tracker.process_scan({radar_at(1, 0.1, 301.0, 0.0)});

    // A scan containing only a measurement far from the track: the track is missed
    // and the measurement starts its own.
    tracker.process_scan({radar_at(2, 0.2, -500.0, 0.0)});

    EXPECT_EQ(tracker.track_count(), 2U);
    EXPECT_EQ(tracker.tracks()[0].lifecycle.consecutive_misses, 1);
}

TEST(MultiTargetTracker, RejectsAScanThatMixesTimestamps) {
    auto tracker = make_tracker();

    EXPECT_THROW(static_cast<void>(tracker.process_scan(
                     {radar_at(0, 0.0, 300.0, 0.0), radar_at(1, 0.1, 300.0, 0.0)})),
                 std::invalid_argument);
}

TEST(MultiTargetTracker, RejectsAScanThatMixesSensors) {
    auto tracker = make_tracker();
    std::vector<Measurement> scan = {radar_at(0, 0.0, 300.0, 0.0), radar_at(1, 0.0, 0.0, 300.0)};
    scan[1].sensor_id = "radar_1";

    EXPECT_THROW(static_cast<void>(tracker.process_scan(scan)), std::invalid_argument);
}

TEST(MultiTargetTracker, RejectsANonRadarMeasurement) {
    auto tracker = make_tracker();
    std::vector<Measurement> scan = {radar_at(0, 0.0, 300.0, 0.0)};
    scan[0].sensor_type = "camera";

    EXPECT_THROW(static_cast<void>(tracker.process_scan(scan)), std::invalid_argument);
}

TEST(MultiTargetTracker, RejectsSwappedValueOrder) {
    // The covariance is square and near-diagonal, so a swap produces a matrix that is
    // still a valid covariance -- it simply asserts radians of range noise. The
    // filter would run and track nothing.
    auto tracker = make_tracker();
    std::vector<Measurement> scan = {radar_at(0, 0.0, 300.0, 0.0)};
    scan[0].value_names = {"bearing_rad", "range_m"};

    EXPECT_THROW(static_cast<void>(tracker.process_scan(scan)), std::invalid_argument);
}

TEST(MultiTargetTracker, RejectsAMeasurementFromAnUnknownSensor) {
    // Not defaulted to the origin: that would place every one of the sensor's
    // measurements in the wrong part of the world behind a plausible-looking track.
    auto tracker = make_tracker();
    std::vector<Measurement> scan = {radar_at(0, 0.0, 300.0, 0.0)};
    scan[0].sensor_id = "radar_unknown";

    EXPECT_THROW(static_cast<void>(tracker.process_scan(scan)), std::invalid_argument);
}

TEST(MultiTargetTracker, RefusesToExceedTheTrackCeiling) {
    // A guard, not a tuning parameter. Without deletion, cluttered input initiates a
    // track per false alarm per scan; failing with a sentence naming the cause beats
    // consuming memory until something else does.
    MultiTargetTrackerConfig config;
    config.max_tracks = 3;
    MultiTargetTracker tracker(config, origin_sensor());

    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0), radar_at(1, 0.0, 0.0, 300.0),
                          radar_at(2, 0.0, -300.0, 0.0)});
    ASSERT_EQ(tracker.track_count(), 3U);

    EXPECT_THROW(static_cast<void>(tracker.process_scan({radar_at(3, 0.1, 0.0, -300.0)})),
                 std::runtime_error);
}

TEST(MultiTargetTracker, EveryTrackIsPredictedBeforeAnyIsUpdated) {
    // If a track were predicted after its neighbour had already been updated, the two
    // would be compared with the measurements on different bases and the assignment
    // would depend on the order tracks happen to sit in. Asserted by checking that a
    // scan's records all carry the same timestamp.
    auto tracker = make_tracker();
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0), radar_at(1, 0.0, 0.0, 300.0)});

    const auto records =
        tracker.process_scan({radar_at(2, 0.5, 305.0, 0.0), radar_at(3, 0.5, 0.0, 305.0)});

    ASSERT_EQ(records.size(), 2U);
    EXPECT_DOUBLE_EQ(records[0].t_s, 0.5);
    EXPECT_DOUBLE_EQ(records[1].t_s, 0.5);
}

TEST(MultiTargetTracker, GatingQueriesDoNotAdvanceTheFilter) {
    // innovation_statistic is const for a reason: gating compares every track against
    // every measurement before any pairing is chosen, so a version that advanced the
    // filter would make a pair's cost depend on how many candidates were examined
    // first. Two measurements in a scan must not change what the first one sees.
    auto one = make_tracker();
    auto many = make_tracker();
    one.process_scan({radar_at(0, 0.0, 300.0, 0.0)});
    many.process_scan({radar_at(0, 0.0, 300.0, 0.0), radar_at(1, 0.0, -400.0, 0.0)});

    const auto from_one = one.process_scan({radar_at(2, 0.1, 301.0, 0.0)});
    const auto from_many =
        many.process_scan({radar_at(2, 0.1, 301.0, 0.0), radar_at(3, 0.1, -401.0, 0.0)});

    ASSERT_FALSE(from_one.empty());
    ASSERT_FALSE(from_many.empty());
    EXPECT_NEAR(from_one[0].nis, from_many[0].nis, 1e-12);
}

TEST(MultiTargetTracker, IsDeterministic) {
    // SYS-003 applies to the tracker as well as to the simulator.
    const auto run = []() {
        auto tracker = make_tracker();
        std::vector<double> states;
        for (int step = 0; step <= 30; ++step) {
            const double t_s = 0.1 * step;
            for (const auto& record :
                 tracker.process_scan({radar_at(step * 2, t_s, 300.0 + t_s * 8.0, 0.0),
                                       radar_at(step * 2 + 1, t_s, 0.0, 300.0 + t_s * 8.0)})) {
                states.push_back(record.state(0));
                states.push_back(record.state(1));
            }
        }
        return states;
    };

    EXPECT_EQ(run(), run());
}

// Migrated from test_measurement_io.cpp when SingleTargetTracker was removed. These
// assert the tracking cycle rather than association, so they survive the change and
// their coverage should not be lost with the class that happened to host them.
//
// One test did not survive and was deleted rather than migrated: SingleTargetTracker
// counted repeated timestamps from one sensor as the single symptom of missing
// association it could detect. Several returns at one instant from one sensor is now
// simply a scan, which is the ordinary case, so the symptom no longer indicates
// anything.

TEST(MultiTargetTracker, ReducesPositionUncertaintyOverASequence) {
    auto tracker = make_tracker();
    // A straight-line pass, generated analytically so the test needs no RNG.
    const auto position = [](const double t_s) {
        return std::make_pair(-400.0 + 8.0 * t_s, 200.0 + 4.0 * t_s);
    };

    const auto [x0, y0] = position(0.0);
    const auto first = tracker.process_scan({radar_at(0, 0.0, x0, y0)});
    ASSERT_EQ(first.size(), 1U);

    TrackRecord last = first[0];
    for (int step = 1; step < 100; ++step) {
        const double t_s = static_cast<double>(step) * 0.1;
        const auto [x, y] = position(t_s);
        const auto records = tracker.process_scan({radar_at(step, t_s, x, y)});
        ASSERT_EQ(records.size(), 1U) << "step " << step << " should not have split the track";
        last = records[0];
    }

    EXPECT_LT(last.covariance.trace(), 0.05 * first[0].covariance.trace());
    EXPECT_NEAR(last.state(mstt::core::kIdxVx), 8.0, 0.5);
    EXPECT_NEAR(last.state(mstt::core::kIdxVy), 4.0, 0.5);
    EXPECT_EQ(tracker.tracks_initiated(), 1);
}

TEST(MultiTargetTracker, SeedsVelocityFromThePriorRatherThanGuessingIt) {
    // A single measurement constrains position and says nothing about velocity.
    auto tracker = make_tracker();

    const auto records = tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_DOUBLE_EQ(records[0].state(mstt::core::kIdxVx), 0.0);
    EXPECT_NEAR(records[0].covariance(mstt::core::kIdxVx, mstt::core::kIdxVx),
                MultiTargetTrackerConfig{}.initial_velocity_sigma_mps *
                    MultiTargetTrackerConfig{}.initial_velocity_sigma_mps,
                1e-9);
}

TEST(MultiTargetTracker, AppliesTheSensorOffsetToTheInitialPosition) {
    // A measurement is relative to its own sensor. Getting this wrong puts the whole
    // track in the wrong part of the world while looking entirely plausible.
    MultiTargetTracker tracker(MultiTargetTrackerConfig{},
                               {{"radar_0", CartesianPoint{-250.0, 75.0}}});

    const auto records = tracker.process_scan({radar_at(0, 0.0, 100.0, 0.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_NEAR(records[0].state(mstt::core::kIdxX), -150.0, 1e-9);
    EXPECT_NEAR(records[0].state(mstt::core::kIdxY), 75.0, 1e-9);
}

TEST(MultiTargetTracker, RejectsAMeasurementAlreadyInACartesianFrame) {
    auto tracker = make_tracker();
    std::vector<Measurement> scan = {radar_at(0, 0.0, 300.0, 0.0)};
    scan[0].frame = "cartesian";

    EXPECT_THROW(static_cast<void>(tracker.process_scan(scan)), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// V0.6: the track lifecycle inside the tracking cycle.
//
// TrackLifecycle's own tests establish that the state machine is correct. These
// establish that the tracker drives it correctly -- which scans count, which tracks
// are advanced, what reaches the output, and when a track leaves the list.
// ---------------------------------------------------------------------------

namespace {

using mstt::logging::Logger;
using mstt::logging::Severity;
using mstt::tracking::TrackLifecycleConfig;
using mstt::tracking::TrackStatus;

/// A tracker with a named lifecycle, so each test states the M/N/K it depends on
/// rather than inheriting the defaults and breaking when they change.
MultiTargetTracker make_tracker_with(const int confirm_hits, const int confirm_window_scans,
                                     const int delete_misses, Logger* logger = nullptr) {
    MultiTargetTrackerConfig config;
    config.lifecycle.confirm_hits = confirm_hits;
    config.lifecycle.confirm_window_scans = confirm_window_scans;
    config.lifecycle.delete_misses = delete_misses;
    return MultiTargetTracker(config, origin_sensor(), logger);
}

/// Feed the same target along a straight line, one measurement per scan.
std::vector<TrackRecord> walk(MultiTargetTracker& tracker, const int scans, const double x0 = 300.0,
                              const double step = 1.0, long long first_meas_id = 0,
                              const double t0 = 0.0) {
    std::vector<TrackRecord> all;
    for (int i = 0; i < scans; ++i) {
        const auto records =
            tracker.process_scan({radar_at(first_meas_id + i, t0 + 0.1 * static_cast<double>(i),
                                           x0 + step * static_cast<double>(i), 0.0)});
        all.insert(all.end(), records.begin(), records.end());
    }
    return all;
}

/// A scan far from everything, so no existing track can claim it. Used to make a scan
/// arrive without feeding the track under test -- which is the only way to charge it a
/// miss, because an absent scan is not a miss (ADR-016).
Measurement elsewhere(const long long meas_id, const double t_s, const double x = -800.0,
                      const double y = -800.0) {
    return radar_at(meas_id, t_s, x, y);
}

} // namespace

TEST(MultiTargetTrackerLifecycle, ATrackStartsTentative) {
    auto tracker = make_tracker_with(3, 5, 4);
    const auto records = tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_EQ(records[0].kind, "init");
    EXPECT_EQ(records[0].status, "tentative");
    EXPECT_EQ(tracker.track_count(), 1U);
    EXPECT_EQ(tracker.confirmed_track_count(), 0U);
    EXPECT_EQ(tracker.tracks_confirmed(), 0);
}

TEST(MultiTargetTrackerLifecycle, ConfirmsOnTheMthDetection) {
    auto tracker = make_tracker_with(3, 5, 4);
    const auto records = walk(tracker, 3);

    ASSERT_EQ(records.size(), 3U);
    EXPECT_EQ(records[0].status, "tentative");
    EXPECT_EQ(records[1].status, "tentative");
    EXPECT_EQ(records[2].status, "confirmed");
    EXPECT_EQ(tracker.confirmed_track_count(), 1U);
    EXPECT_EQ(tracker.tracks_confirmed(), 1);
    EXPECT_EQ(tracker.tracks_deleted(), 0);
}

TEST(MultiTargetTrackerLifecycle, ConfirmsOnInitiationWhenMIsOne) {
    // The scan that initiates a track must have its status decided in that same scan,
    // not one scan later. M = 1 is where that shows.
    auto tracker = make_tracker_with(1, 5, 4);
    const auto records = tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_EQ(records[0].kind, "init");
    EXPECT_EQ(records[0].status, "confirmed");
}

TEST(MultiTargetTrackerLifecycle, ATrackInitiatedInThisScanIsNotChargedAMissForIt) {
    // A track initiated in a scan has already accounted for that scan: one detection,
    // in one scan. Advancing it again would charge it a miss for the scan that created
    // it, and with K = 1 that would delete every track the instant it was born.
    auto tracker = make_tracker_with(3, 5, 1);
    const auto records = tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_EQ(records[0].status, "tentative");
    EXPECT_EQ(tracker.track_count(), 1U);
    EXPECT_EQ(tracker.tracks_deleted(), 0);
}

TEST(MultiTargetTrackerLifecycle, DeletesATentativeTrackThatNeverConfirms) {
    auto tracker = make_tracker_with(3, 3, 99);
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});
    tracker.process_scan({elsewhere(1, 0.1)});
    const auto records = tracker.process_scan({elsewhere(2, 0.2)});

    // The first track reached one detection in three scans, short of three.
    EXPECT_EQ(tracker.tracks_deleted(), 1);
    EXPECT_EQ(tracker.tracks_deleted_unconfirmed(), 1);

    const auto deleted = std::find_if(records.begin(), records.end(),
                                      [](const TrackRecord& r) { return r.kind == "delete"; });
    ASSERT_NE(deleted, records.end()) << "a deleted track must say so in the output";
    EXPECT_EQ(deleted->track_id, 1);
    EXPECT_EQ(deleted->status, "deleted");
    EXPECT_EQ(deleted->meas_id, mstt::io::kNoMeasId);
    EXPECT_EQ(deleted->nis, 0.0);
    EXPECT_EQ(deleted->sensor_id, "radar_0") << "the scan being processed, not a measurement";
}

TEST(MultiTargetTrackerLifecycle, DeletesAConfirmedTrackAfterKConsecutiveMisses) {
    auto tracker = make_tracker_with(2, 99, 3);
    walk(tracker, 2);
    ASSERT_EQ(tracker.confirmed_track_count(), 1U);

    tracker.process_scan({elsewhere(10, 0.2)});
    tracker.process_scan({elsewhere(11, 0.3)});
    EXPECT_EQ(tracker.tracks_deleted(), 0) << "two misses is not three";

    tracker.process_scan({elsewhere(12, 0.4)});
    EXPECT_EQ(tracker.tracks_deleted(), 1);
    EXPECT_EQ(tracker.tracks_deleted_unconfirmed(), 0) << "this one had confirmed";
}

TEST(MultiTargetTrackerLifecycle, ADeletedTrackLeavesTheList) {
    auto tracker = make_tracker_with(2, 2, 99);
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});
    tracker.process_scan({elsewhere(1, 0.1)});

    // Track 1 failed its two-scan window; track 2 was initiated by the far measurement
    // and is still inside its own.
    ASSERT_EQ(tracker.track_count(), 1U);
    EXPECT_EQ(tracker.tracks()[0].track_id, 2);
    for (const auto& track : tracker.tracks()) {
        EXPECT_NE(track.status, TrackStatus::Deleted) << "a deleted track must not be held";
    }
}

TEST(MultiTargetTrackerLifecycle, ATrackUpdatedAndDeletedInOneScanEmitsBothInThatOrder) {
    // M = 3, N = 3: a track whose third scan is a detection but whose second was not
    // reaches two detections and is deleted on the very scan it was last updated. Both
    // facts belong in the output, and the update must come first -- an unstable sort
    // would be free to record the deletion before the last estimate.
    auto tracker = make_tracker_with(3, 3, 99);
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});
    tracker.process_scan({elsewhere(1, 0.1)});
    const auto records = tracker.process_scan({radar_at(2, 0.2, 300.2, 0.0), elsewhere(3, 0.2)});

    std::vector<std::string> kinds_for_track_1;
    for (const auto& record : records) {
        if (record.track_id == 1) {
            kinds_for_track_1.push_back(record.kind);
        }
    }
    ASSERT_EQ(kinds_for_track_1.size(), 2U) << "an update and a delete";
    EXPECT_EQ(kinds_for_track_1[0], "update");
    EXPECT_EQ(kinds_for_track_1[1], "delete");
}

TEST(MultiTargetTrackerLifecycle, TentativeTracksStillCompeteForMeasurements) {
    // Status governs what is reported and what is deleted, never what may be
    // associated. If a tentative track could not claim a measurement, a real target's
    // first track would starve while its own detections initiated fresh tracks beside
    // it, and it could never reach M.
    auto tracker = make_tracker_with(99, 99, 99);
    tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)});
    ASSERT_EQ(tracker.confirmed_track_count(), 0U);

    const auto records = tracker.process_scan({radar_at(1, 0.1, 300.1, 0.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_EQ(records[0].kind, "update") << "a tentative track claimed it";
    EXPECT_EQ(records[0].status, "tentative");
    EXPECT_EQ(tracker.tracks_initiated(), 1) << "no second track was started";
}

TEST(MultiTargetTrackerLifecycle, AMissNeedsAScanToArrive) {
    // ADR-016. A scan in which the sensor detected nothing is absent from the stream,
    // not present and empty, so a track coasting across a gap is charged no miss.
    auto tracker = make_tracker_with(2, 99, 1);
    walk(tracker, 2);
    ASSERT_EQ(tracker.confirmed_track_count(), 1U);

    // A ten-second gap, then the target again. With K = 1 the track would be deleted
    // by any miss at all; it is not, because no scan arrived in between.
    tracker.process_scan({radar_at(50, 10.0, 400.0, 0.0)});

    EXPECT_EQ(tracker.tracks_deleted(), 0);
    EXPECT_EQ(tracker.confirmed_track_count(), 1U);
}

TEST(MultiTargetTrackerLifecycle, AnEmptyScanChargesNoMissEither) {
    auto tracker = make_tracker_with(2, 99, 1);
    walk(tracker, 2);
    ASSERT_EQ(tracker.confirmed_track_count(), 1U);

    EXPECT_TRUE(tracker.process_scan({}).empty());
    EXPECT_EQ(tracker.tracks_deleted(), 0);
    EXPECT_EQ(tracker.confirmed_track_count(), 1U);
}

TEST(MultiTargetTrackerLifecycle, RejectsALifecycleThatCouldNeverConfirmAnything) {
    // In the constructor, so a bad M/N/K stops the run before it starts rather than
    // after it has processed every scan and reported nothing.
    MultiTargetTrackerConfig config;
    config.lifecycle.confirm_hits = 4;
    config.lifecycle.confirm_window_scans = 3;
    EXPECT_THROW(MultiTargetTracker(config, origin_sensor()), std::invalid_argument);
}

TEST(MultiTargetTrackerLifecycle, ReportsLifecycleEventsToItsLogger) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Info);
    auto tracker = make_tracker_with(2, 2, 99, &logger);

    walk(tracker, 2);
    // Distinct far positions, so neither starts a track that goes on to confirm: each
    // is initiated alone and the first runs out of its two-scan window.
    tracker.process_scan({elsewhere(10, 0.2, -800.0, -800.0)});
    tracker.process_scan({elsewhere(11, 0.3, 800.0, -800.0)});

    const std::string log = sink.str();
    EXPECT_NE(log.find("confirmed on 2 detections"), std::string::npos) << log;
    EXPECT_NE(log.find("deleted while tentative"), std::string::npos) << log;
    EXPECT_NE(log.find("\"component\":\"lifecycle\""), std::string::npos) << log;
}

TEST(MultiTargetTrackerLifecycle, RunsWithoutALoggerAtAll) {
    // A null logger is the absence of logging, not a logger that discards. Every test
    // above that passes nothing exercises this; this one states it.
    auto tracker = make_tracker_with(2, 3, 2);
    EXPECT_NO_THROW(walk(tracker, 4));
}

TEST(MultiTargetTrackerLifecycle, EveryRecordCarriesAStatus) {
    auto tracker = make_tracker_with(2, 3, 2);
    const auto records = walk(tracker, 4);

    ASSERT_FALSE(records.empty());
    for (const auto& record : records) {
        EXPECT_FALSE(record.status.empty()) << record.kind << " on track " << record.track_id;
        EXPECT_TRUE(record.status == "tentative" || record.status == "confirmed" ||
                    record.status == "deleted")
            << record.status;
    }
}

// ------------------------------- track identity through clutter (V0.7, ADR-018)

namespace {

/// One target crossing a cluttered field, as a stream of radar measurements.
///
/// A miniature F_false_alarms: a constant-velocity target at about 300 m, plus four
/// uniformly scattered false returns per scan across the radar's whole reach. The
/// range spread is the point. ADR-004's converted measurement has
/// `|R_xy| = r^2 sigma_r^2 sigma_theta^2`, so clutter at 20 m and clutter at 950 m
/// differ in `ln|R|` by nearly eight units -- which is why the tracker charges `ln|S|`
/// per pair and not per track.
/// Uniform on [low, high), drawn straight from the engine.
///
/// **Not std::uniform_real_distribution, deliberately.** The standard fixes
/// std::mt19937's output sequence exactly, but leaves every distribution's algorithm
/// to the library, and libstdc++ and libc++ differ. With the standard distributions
/// this test would build one clutter field on macOS and a different one on the GCC
/// runner, so a result verified locally would say nothing about the CI run. Drawing
/// from the engine directly makes the scenario the same everywhere.
double portable_uniform(std::mt19937& generator, const double low, const double high) {
    const double unit = (static_cast<double>(generator()) + 0.5) / 4294967296.0;
    return low + (high - low) * unit;
}

/// Zero-mean Gaussian by Box-Muller, for the same reason. std::log and std::cos may
/// differ in the last place between C libraries, which perturbs the noise by an ulp;
/// the standard distribution would replace the whole sequence.
double portable_normal(std::mt19937& generator, const double sigma) {
    const double radius = std::sqrt(-2.0 * std::log(portable_uniform(generator, 0.0, 1.0)));
    const double angle = 2.0 * std::acos(-1.0) * portable_uniform(generator, 0.0, 1.0);
    return sigma * radius * std::cos(angle);
}

std::vector<Measurement> cluttered_target_stream(const unsigned seed) {
    std::vector<Measurement> stream;
    std::mt19937 generator(seed);

    long long meas_id = 0;
    for (int scan = 0; scan < 600; ++scan) {
        const double t_s = 0.1 * scan;
        // The target: due north of the sensor at 300 m, tracking east at 10 m/s.
        const double x = 10.0 * t_s + portable_normal(generator, 2.0);
        const double y = 300.0 + portable_normal(generator, 2.0);
        stream.push_back(radar_at(meas_id++, t_s, x, y));
        for (int false_return = 0; false_return < 4; ++false_return) {
            const double clutter_x = portable_uniform(generator, -950.0, 950.0);
            const double clutter_y = portable_uniform(generator, 20.0, 950.0);
            stream.push_back(radar_at(meas_id++, t_s, clutter_x, clutter_y));
        }
    }
    return stream;
}

} // namespace

/// Longest time any single confirmed identity held, over one cluttered run.
double longest_confirmed_span_s(const unsigned seed, const double gate_probability) {
    MultiTargetTrackerConfig config;
    config.gate_probability = gate_probability;
    MultiTargetTracker tracker(config, origin_sensor());

    std::map<int, std::pair<double, double>> span;
    for (const auto& scan : group_into_scans(cluttered_target_stream(seed))) {
        for (const auto& record : tracker.process_scan(scan)) {
            if (record.status != "confirmed" || record.kind == "delete") {
                continue;
            }
            const auto found = span.find(record.track_id);
            if (found == span.end()) {
                span[record.track_id] = {record.t_s, record.t_s};
            } else {
                found->second.second = record.t_s;
            }
        }
    }
    double longest = 0.0;
    for (const auto& entry : span) {
        longest = std::max(longest, entry.second.second - entry.second.first);
    }
    return longest;
}

TEST(MultiTargetTracker, OneTargetInClutterKeepsItsIdentityAcrossFortyClutterFields) {
    // ADR-017's defect at the level it was found. A measurement rejected by a mature
    // track initiates a fresh one, and under the NIS cost the newcomer -- carrying the
    // full 20 m/s velocity prior, so wide enough to make any innovation look small --
    // takes the mature track's own detections until the mature track is deleted after
    // K misses. The target then continues under a new identity.
    //
    // **Forty fields, not one, and the reason is measured.** A single seed was tried
    // first and proved nothing: with one clutter field the handover happened under the
    // old cost, and with a second it did not happen under either, so the test passed
    // with the fix removed. Whether a handover occurs depends on where the clutter and
    // the occasional large target error happen to fall. Across seeds 1-40 at gate 0.99:
    //
    //     V0.6, cost = nis           13 of 40 fields lose the target's identity
    //     V0.7, cost = nis + ln|S|    1 of 40
    //
    // **The one that remains is a different defect, and is recorded rather than hidden.**
    // Seed 38 hands over at exactly 30.0 s under both costs. Measured: at 29.7 s the
    // target's own detection lands 13.97 in NIS from the confirmed track, outside the
    // gate, and initiates a tentative track sitting on the target. At 29.8 s the next
    // detection is noisy toward it: NIS 0.82 for the one-scan-old tentative track,
    // 3.88 for the confirmed one. After a single 0.1 s scan the newcomer's ln|S|
    // penalty is only 1.58, smaller than that 3.06 gap, so it wins by either cost --
    // and by the likelihood it is not even wrong. What neither cost prices is that a
    // track one scan old is far less likely to exist than one confirmed on hundreds of
    // detections. That is a track-existence term, not an association cost; see ADR-018.
    //
    // A field counts as lost when no single identity holds the target for 55 of its
    // 59.9 s. The allowance of three sits between the two measurements with room on
    // both sides: removing ln|S| produces thirteen, and a change elsewhere that flips
    // one or two borderline fields should not be mistaken for this defect returning.
    //
    // The gate is 0.99 deliberately. At the shipped 0.999, and at the 0.9999 used before
    // V0.8, a target's own detection is rejected so rarely that a competitor is seldom
    // created and the defect barely shows -- which is precisely why V0.5 had to widen
    // the gate in the first place.
    constexpr double kHeldThreshold_s = 55.0;
    constexpr int kAllowedLosses = 3;

    std::vector<unsigned> lost;
    for (unsigned seed = 1; seed <= 40; ++seed) {
        if (longest_confirmed_span_s(seed, 0.99) < kHeldThreshold_s) {
            lost.push_back(seed);
        }
    }

    std::string seeds;
    for (const unsigned seed : lost) {
        seeds += " " + std::to_string(seed);
    }
    EXPECT_LE(static_cast<int>(lost.size()), kAllowedLosses)
        << lost.size() << " of 40 clutter fields lost the target's identity (seeds:" << seeds
        << "). Removing ln|S| from the association cost produces 13; with it, 1.";
}
