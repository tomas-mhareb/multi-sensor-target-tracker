// The tracker's camera path (V0.9, ADR-023): what a camera scan may and may not do to
// the tracks.
//
// Geometry used throughout: a radar at the origin, and a camera at (-500, 0) looking
// due East (boresight 0) with f_x = 800 and a 1280-column image. A target at (300, y)
// is 800 m in front of the camera and projects to column 640 - y, so a column offset
// in pixels is the same number of metres north or south.

#include "mstt/sensors/CameraMeasurementModel.hpp"
#include "mstt/tracking/Association.hpp"
#include "mstt/tracking/CameraUpdate.hpp"
#include "mstt/tracking/MultiTargetTracker.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using mstt::core::CartesianPoint;
using mstt::io::Measurement;
using mstt::sensors::PinholeCamera;
using mstt::tracking::gate_threshold;
using mstt::tracking::KalmanFilter;
using mstt::tracking::MultiTargetTracker;
using mstt::tracking::MultiTargetTrackerConfig;
using mstt::tracking::Track;

constexpr double kColumnVariancePx2 = 2.25;

PinholeCamera east_camera() {
    return {CartesianPoint{-500.0, 0.0}, 0.0, 800.0, 640.0, 1280.0};
}

std::map<std::string, CartesianPoint> positions() {
    return {{"radar_0", CartesianPoint{0.0, 0.0}}, {"camera_0", CartesianPoint{-500.0, 0.0}}};
}

MultiTargetTracker make_tracker(const PinholeCamera& camera = east_camera()) {
    return MultiTargetTracker(MultiTargetTrackerConfig{}, positions(), {{"camera_0", camera}});
}

Measurement radar_at(const long long meas_id, const double t_s, const double x, const double y) {
    Measurement measurement;
    measurement.meas_id = meas_id;
    measurement.t_s = t_s;
    measurement.sensor_id = "radar_0";
    measurement.sensor_type = "radar";
    measurement.frame = "polar";
    measurement.value_names = {"range_m", "bearing_rad"};
    measurement.values = {std::hypot(x, y), std::atan2(y, x)};
    const double bearing_sigma = std::acos(-1.0) / 180.0;
    Eigen::MatrixXd covariance(2, 2);
    covariance << 4.0, 0.0, 0.0, bearing_sigma * bearing_sigma;
    measurement.covariance = covariance;
    return measurement;
}

Measurement column(const long long meas_id, const double t_s, const double u_px) {
    Measurement measurement;
    measurement.meas_id = meas_id;
    measurement.t_s = t_s;
    measurement.sensor_id = "camera_0";
    measurement.sensor_type = "camera";
    measurement.frame = "image";
    measurement.value_names = {"u_px"};
    measurement.values = {u_px};
    measurement.covariance = Eigen::MatrixXd::Constant(1, 1, kColumnVariancePx2);
    return measurement;
}

/// S for a column measurement of the tracker's first track, from first principles.
double column_innovation_variance(const Track& track, const PinholeCamera& camera) {
    const auto prediction = mstt::sensors::predict_column(track.filter.state(), camera);
    return (prediction.jacobian * track.filter.covariance() * prediction.jacobian.transpose())(0,
                                                                                               0) +
           kColumnVariancePx2;
}

void expect_same_lifecycle(const Track& before, const Track& after) {
    EXPECT_EQ(before.status, after.status);
    EXPECT_EQ(before.lifecycle.hits, after.lifecycle.hits);
    EXPECT_EQ(before.lifecycle.scans, after.lifecycle.scans);
    EXPECT_EQ(before.lifecycle.consecutive_misses, after.lifecycle.consecutive_misses);
}

} // namespace

TEST(CameraGate, HasOneDegreeOfFreedom) {
    // Python's chi_squared_quantile(p, 1), which agrees with statistics.NormalDist to
    // 1e-13. The 2-dof closed form is untouched.
    EXPECT_NEAR(gate_threshold(0.999, 1), 10.827566170662678, 1e-11);
    EXPECT_NEAR(gate_threshold(0.99, 1), 6.6348966010212, 1e-11);
    EXPECT_EQ(gate_threshold(0.999, 2), -2.0 * std::log(1.0 - 0.999));
    EXPECT_EQ(gate_threshold(0.999), gate_threshold(0.999, 2));
    EXPECT_THROW(static_cast<void>(gate_threshold(0.999, 3)), std::invalid_argument);
}

TEST(CameraFusion, AColumnUpdatesTheTrackExactlyAsTheExtendedUpdateDoes) {
    // The camera frame is 0.5 s after the radar scan, so the track must be predicted to
    // the frame before the column is compared with it -- as for a radar scan.
    MultiTargetTracker tracker = make_tracker();
    static_cast<void>(tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)}));
    KalmanFilter expected = tracker.tracks().front().filter;
    expected.predict(0.5);
    static_cast<void>(
        mstt::tracking::update_with_column(expected, 644.0, kColumnVariancePx2, east_camera()));

    const auto records = tracker.process_scan({column(1, 0.5, 644.0)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_EQ(records.front().kind, "update");
    EXPECT_EQ(records.front().meas_id, 1);
    EXPECT_EQ(records.front().sensor_id, "camera_0");
    EXPECT_EQ(records.front().status, "tentative");
    EXPECT_EQ(tracker.tracks().front().filter.state(), expected.state());
    EXPECT_EQ(tracker.tracks().front().filter.covariance(), expected.covariance());
    // 4 px right of centre is south, and the camera cannot see range.
    EXPECT_LT(tracker.tracks().front().filter.state()(1), 0.0);
    EXPECT_EQ(tracker.camera_updates(), 1);
    EXPECT_EQ(tracker.tracks().front().last_update_t_s, 0.5);
}

TEST(CameraFusion, ACameraNeverInitiatesATrack) {
    MultiTargetTracker tracker = make_tracker();

    const auto records = tracker.process_scan({column(0, 0.0, 400.0), column(1, 0.0, 900.0)});

    EXPECT_TRUE(records.empty());
    EXPECT_EQ(tracker.track_count(), 0U);
    EXPECT_EQ(tracker.tracks_initiated(), 0);
    EXPECT_EQ(tracker.camera_measurements_unassociated(), 2);
    EXPECT_EQ(tracker.measurements_unassociated(), 0);
}

TEST(CameraFusion, ACameraHitOrMissLeavesTheLifecycleAlone) {
    MultiTargetTracker tracker = make_tracker();
    static_cast<void>(tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)}));
    const Track before = tracker.tracks().front();

    static_cast<void>(tracker.process_scan({column(1, 0.1, 640.0)})); // a hit
    expect_same_lifecycle(before, tracker.tracks().front());
    static_cast<void>(tracker.process_scan({column(2, 0.2, 100.0)})); // a "miss"
    expect_same_lifecycle(before, tracker.tracks().front());
    static_cast<void>(tracker.process_scan({column(3, 0.3, 1200.0)})); // and another
    expect_same_lifecycle(before, tracker.tracks().front());
}

TEST(CameraFusion, ConfirmationStillCountsRadarScansOnly) {
    // M = 3 of N = 5. Two radar hits with camera hits between them must not confirm.
    MultiTargetTracker tracker = make_tracker();
    long long id = 0;
    for (int scan = 0; scan < 2; ++scan) {
        const double t_s = 0.1 * scan;
        static_cast<void>(tracker.process_scan({radar_at(id++, t_s, 300.0 + scan, 0.0)}));
        static_cast<void>(tracker.process_scan({column(id++, t_s + 0.05, 640.0)}));
        static_cast<void>(tracker.process_scan({column(id++, t_s + 0.07, 640.0)}));
    }
    EXPECT_EQ(tracker.confirmed_track_count(), 0U);
    static_cast<void>(tracker.process_scan({radar_at(id, 0.2, 302.0, 0.0)}));
    EXPECT_EQ(tracker.confirmed_track_count(), 1U);
}

TEST(CameraFusion, TheGateIsTheOneDegreeOfFreedomGate) {
    // NIS 12 lies between the 1-dof threshold (10.83) and the 2-dof one (13.82) at
    // p = 0.999: admitted by the wrong gate, rejected by the right one.
    for (const auto& [nis, admitted] : {std::pair{10.0, true}, std::pair{12.0, false}}) {
        MultiTargetTracker tracker = make_tracker();
        static_cast<void>(tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)}));
        const double offset_px =
            std::sqrt(nis * column_innovation_variance(tracker.tracks().front(), east_camera()));

        const auto records = tracker.process_scan({column(1, 0.0, 640.0 + offset_px)});

        EXPECT_EQ(records.size(), admitted ? 1U : 0U) << "NIS " << nis;
        EXPECT_EQ(tracker.camera_measurements_unassociated(), admitted ? 0 : 1) << "NIS " << nis;
    }
}

TEST(CameraFusion, ATrackTheCameraCannotSeeIsNotOffered) {
    // The same camera turned round to face West: the track is behind it. An invisible
    // track has no predicted column -- the prediction is left at column 0 with a zero
    // Jacobian, so S = R -- and if it were offered, a detection near column 0 would
    // match it with a NIS near zero. Both columns are tried.
    const PinholeCamera west(CartesianPoint{-500.0, 0.0}, std::acos(-1.0), 800.0, 640.0, 1280.0);
    MultiTargetTracker tracker = make_tracker(west);
    static_cast<void>(tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)}));
    const auto state = tracker.tracks().front().filter.state();

    const auto records = tracker.process_scan({column(1, 0.0, 640.0), column(2, 0.0, 1.0)});

    EXPECT_TRUE(records.empty());
    EXPECT_EQ(tracker.tracks().front().filter.state(), state);
    EXPECT_EQ(tracker.camera_updates(), 0);
    EXPECT_EQ(tracker.camera_measurements_unassociated(), 2);
}

TEST(CameraFusion, TwoTracksEachTakeTheirOwnColumn) {
    // Targets 40 m north and south of the axis project to columns 600 and 680.
    MultiTargetTracker tracker = make_tracker();
    static_cast<void>(
        tracker.process_scan({radar_at(0, 0.0, 300.0, 40.0), radar_at(1, 0.0, 300.0, -40.0)}));
    ASSERT_EQ(tracker.track_count(), 2U);

    const auto records = tracker.process_scan({column(2, 0.0, 681.0), column(3, 0.0, 601.0)});

    ASSERT_EQ(records.size(), 2U);
    for (const auto& record : records) {
        const bool north = record.state(1) > 0.0;
        EXPECT_EQ(record.meas_id, north ? 3 : 2) << "track " << record.track_id;
    }
}

TEST(CameraFusion, AFreshTrackDoesNotOutbidAMatureOneForAColumn) {
    // ADR-018 in camera space. A mature track (A, 40 m north, columns near 600) and a
    // track initiated on the last scan (B, 30 m north, column near 610) compete for one
    // column between them. B's S is many times A's, so by NIS alone B wins any column
    // a little way from A; nis + ln|S| gives it to A. The column is chosen inside that
    // window, from the tracker's own S values, so the test does not depend on
    // hand-computed numbers.
    MultiTargetTracker tracker = make_tracker();
    long long id = 0;
    for (int scan = 0; scan <= 10; ++scan) {
        const double t_s = 0.1 * scan;
        std::vector<Measurement> radar{radar_at(id++, t_s, 300.0, 40.0)};
        if (scan == 10) {
            radar.push_back(radar_at(id++, t_s, 300.0, 30.0));
        }
        static_cast<void>(tracker.process_scan(radar));
        static_cast<void>(tracker.process_scan({column(id++, t_s, 600.0)}));
    }
    ASSERT_EQ(tracker.track_count(), 2U);
    const Track& mature = tracker.tracks()[0];
    const Track& fresh = tracker.tracks()[1];
    const double s_a = column_innovation_variance(mature, east_camera());
    const double s_b = column_innovation_variance(fresh, east_camera());
    const double u_a =
        mstt::sensors::predict_column(mature.filter.state(), east_camera()).column_px;
    const double u_b = mstt::sensors::predict_column(fresh.filter.state(), east_camera()).column_px;
    ASSERT_GT(s_b, 4.0 * s_a);

    const double gate = gate_threshold(MultiTargetTrackerConfig{}.gate_probability, 1);
    double chosen = -1.0;
    const int steps = static_cast<int>(std::ceil((u_b - u_a) / 0.01));
    for (int step = 0; step <= steps; ++step) {
        const double u = u_a + 0.01 * step;
        const double nis_a = (u - u_a) * (u - u_a) / s_a;
        const double nis_b = (u - u_b) * (u - u_b) / s_b;
        const bool nis_prefers_fresh = nis_b < nis_a;
        const bool cost_prefers_mature = nis_a + std::log(s_a) < nis_b + std::log(s_b);
        if (nis_prefers_fresh && cost_prefers_mature && nis_a < gate && nis_b < gate) {
            chosen = u;
            break;
        }
    }
    ASSERT_GE(chosen, 0.0) << "no column separates the two costs; S_A " << s_a << ", S_B " << s_b;

    const auto records = tracker.process_scan({column(id, 1.0, chosen)});

    ASSERT_EQ(records.size(), 1U);
    EXPECT_EQ(records.front().track_id, mature.track_id);
}

TEST(CameraFusion, AnUnknownCameraIsRefusedBeforeAnyTrackMoves) {
    MultiTargetTracker tracker(MultiTargetTrackerConfig{}, positions());
    static_cast<void>(tracker.process_scan({radar_at(0, 0.0, 300.0, 0.0)}));
    const Track before = tracker.tracks().front();

    EXPECT_THROW(static_cast<void>(tracker.process_scan({column(1, 1.0, 640.0)})),
                 std::invalid_argument);
    EXPECT_EQ(tracker.tracks().front().filter.state(), before.filter.state());
    EXPECT_EQ(tracker.tracks().front().filter.covariance(), before.filter.covariance());
    EXPECT_EQ(tracker.tracks().front().last_update_t_s, before.last_update_t_s);
}

TEST(CameraFusion, AMalformedCameraMeasurementIsRefused) {
    MultiTargetTracker tracker = make_tracker();
    Measurement wrong_name = column(0, 0.0, 640.0);
    wrong_name.value_names = {"v_px"};
    Measurement wrong_frame = column(1, 0.0, 640.0);
    wrong_frame.frame = "polar";
    Measurement unknown_type = column(2, 0.0, 640.0);
    unknown_type.sensor_type = "lidar";

    for (const Measurement& measurement : {wrong_name, wrong_frame, unknown_type}) {
        EXPECT_THROW(static_cast<void>(tracker.process_scan({measurement})), std::invalid_argument)
            << measurement.meas_id;
    }
}
